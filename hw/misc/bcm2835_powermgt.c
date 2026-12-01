/*
 * BCM2835 Power Management emulation
 *
 * Copyright (C) 2017 Marcin Chojnacki <marcinch7@gmail.com>
 * Copyright (C) 2021 Nolan Leake <nolan@sigbus.net>
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/misc/bcm2835_powermgt.h"
#include "migration/vmstate.h"
#include "sysemu/runstate.h"
#include "sysemu/watchdog.h"

#define PASSWORD 0x5a000000
#define PASSWORD_MASK 0xff000000

#define R_RSTC 0x1c
#define V_RSTC_WRCFG_MASK 0x30
#define V_RSTC_WRCFG_FULL_RESET 0x20
#define R_RSTS 0x20
/* The boot partition, spread over bits 0, 2, 4, 6, 8 and 10 */
#define V_RSTS_PARTITION_MASK 0x555
#define V_RSTS_HADWRF 0x20 /* the watchdog caused a full reset */
#define V_RSTS_HADPOR 0x1000 /* power-on reset */
#define V_RSTS_POWEROFF 0x555 /* Linux uses partition 63 to indicate halt. */
#define R_WDOG 0x24
#define V_WDOG_TIME_MASK 0xfffff

/* The watchdog counts down in 1/65536 s ticks. */
#define WDOG_TICKS_PER_SEC 65536

static bool bcm2835_powermgt_wdog_armed(BCM2835PowerMgtState *s)
{
    return (s->rstc & V_RSTC_WRCFG_MASK) == V_RSTC_WRCFG_FULL_RESET;
}

static void bcm2835_powermgt_wdog_start(BCM2835PowerMgtState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    timer_mod(&s->watchdog, now + muldiv64(s->wdog, NANOSECONDS_PER_SECOND,
                                           WDOG_TICKS_PER_SEC));
}

/* Ticks left before the watchdog fires, rounded up while it runs. */
static uint32_t bcm2835_powermgt_wdog_left(BCM2835PowerMgtState *s)
{
    int64_t left;

    if (!timer_pending(&s->watchdog)) {
        return s->wdog;
    }
    left = timer_expire_time_ns(&s->watchdog) -
           qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    return DIV_ROUND_UP(MAX(left, 0) * WDOG_TICKS_PER_SEC,
                        NANOSECONDS_PER_SECOND);
}

static void bcm2835_powermgt_wdog_expired(void *opaque)
{
    BCM2835PowerMgtState *s = opaque;

    s->wdog = 0;
    s->rsts = (s->rsts & ~V_RSTS_HADPOR) | V_RSTS_HADWRF;
    if ((s->rsts & V_RSTS_PARTITION_MASK) == V_RSTS_POWEROFF) {
        qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
    } else {
        watchdog_perform_action();
    }
}

static uint64_t bcm2835_powermgt_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    BCM2835PowerMgtState *s = (BCM2835PowerMgtState *)opaque;
    uint32_t res = 0;

    switch (offset) {
    case R_RSTC:
        res = s->rstc;
        break;
    case R_RSTS:
        res = s->rsts;
        break;
    case R_WDOG:
        res = bcm2835_powermgt_wdog_left(s);
        break;

    default:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_powermgt_read: Unknown offset 0x%08"HWADDR_PRIx
                      "\n", offset);
        res = 0;
        break;
    }

    return res;
}

static void bcm2835_powermgt_write(void *opaque, hwaddr offset,
                                   uint64_t value, unsigned size)
{
    BCM2835PowerMgtState *s = (BCM2835PowerMgtState *)opaque;
    bool was_armed;

    if ((value & PASSWORD_MASK) != PASSWORD) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bcm2835_powermgt_write: Bad password 0x%"PRIx64
                      " at offset 0x%08"HWADDR_PRIx"\n",
                      value, offset);
        return;
    }

    value = value & ~PASSWORD_MASK;

    switch (offset) {
    case R_RSTC:
        was_armed = bcm2835_powermgt_wdog_armed(s);
        s->rstc = value;
        if ((value & V_RSTC_WRCFG_MASK) != 0 &&
            (value & V_RSTC_WRCFG_MASK) != V_RSTC_WRCFG_FULL_RESET) {
            /* Only the full reset is used by the firmware and Linux */
            qemu_log_mask(LOG_UNIMP,
                          "bcm2835_powermgt_write: RSTC WRCFG 0x%"PRIx64
                          ", only a full reset is modelled\n",
                          value & V_RSTC_WRCFG_MASK);
        }
        if (bcm2835_powermgt_wdog_armed(s) && !was_armed) {
            bcm2835_powermgt_wdog_start(s);
        } else if (!bcm2835_powermgt_wdog_armed(s) && was_armed) {
            s->wdog = bcm2835_powermgt_wdog_left(s);
            timer_del(&s->watchdog);
        }
        break;
    case R_RSTS:
        s->rsts = value;
        break;
    case R_WDOG:
        s->wdog = value & V_WDOG_TIME_MASK;
        if (bcm2835_powermgt_wdog_armed(s)) {
            bcm2835_powermgt_wdog_start(s);
        }
        break;

    default:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_powermgt_write: Unknown offset 0x%08"HWADDR_PRIx
                      "\n", offset);
        break;
    }
}

static const MemoryRegionOps bcm2835_powermgt_ops = {
    .read = bcm2835_powermgt_read,
    .write = bcm2835_powermgt_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static bool bcm2835_powermgt_watchdog_needed(void *opaque)
{
    BCM2835PowerMgtState *s = opaque;

    return timer_pending(&s->watchdog);
}

static const VMStateDescription vmstate_bcm2835_powermgt_watchdog = {
    .name = TYPE_BCM2835_POWERMGT "/watchdog",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = bcm2835_powermgt_watchdog_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(watchdog, BCM2835PowerMgtState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2835_powermgt = {
    .name = TYPE_BCM2835_POWERMGT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(rstc, BCM2835PowerMgtState),
        VMSTATE_UINT32(rsts, BCM2835PowerMgtState),
        VMSTATE_UINT32(wdog, BCM2835PowerMgtState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_bcm2835_powermgt_watchdog,
        NULL
    }
};

static void bcm2835_powermgt_init(Object *obj)
{
    BCM2835PowerMgtState *s = BCM2835_POWERMGT(obj);

    memory_region_init_io(&s->iomem, obj, &bcm2835_powermgt_ops, s,
                          TYPE_BCM2835_POWERMGT, 0x200);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    timer_init_ns(&s->watchdog, QEMU_CLOCK_VIRTUAL,
                  bcm2835_powermgt_wdog_expired, s);
}

static void bcm2835_powermgt_realize(DeviceState *dev, Error **errp)
{
    BCM2835PowerMgtState *s = BCM2835_POWERMGT(dev);

    /* https://elinux.org/BCM2835_registers#PM */
    s->rsts = V_RSTS_HADPOR;
}

static void bcm2835_powermgt_reset(DeviceState *dev)
{
    BCM2835PowerMgtState *s = BCM2835_POWERMGT(dev);

    timer_del(&s->watchdog);
    /*
     * https://elinux.org/BCM2835_registers#PM
     *
     * RSTS is what the boot code reads to learn why it was started and
     * which partition to boot, so it survives a system reset.
     */
    s->rstc = 0x00000102;
    s->wdog = 0x00000000;
}

static void bcm2835_powermgt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = bcm2835_powermgt_realize;
    dc->reset = bcm2835_powermgt_reset;
    dc->vmsd = &vmstate_bcm2835_powermgt;
}

static const TypeInfo bcm2835_powermgt_info = {
    .name          = TYPE_BCM2835_POWERMGT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2835PowerMgtState),
    .class_init    = bcm2835_powermgt_class_init,
    .instance_init = bcm2835_powermgt_init,
};

static void bcm2835_powermgt_register_types(void)
{
    type_register_static(&bcm2835_powermgt_info);
}

type_init(bcm2835_powermgt_register_types)
