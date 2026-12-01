/*
 * Minimal Raspberry Pi 5 (BCM2712) machine.
 *
 * This is NOT a complete model. It provides just enough of the BCM2712 memory
 * map to boot an OS up to a shell on the debug UART:
 *   - 4 x Cortex-A76, entered at EL2, PSCI through SMC (as the TF-A armstub)
 *   - GIC-400 at 0x10_7fff_9000
 *   - PL011 debug UART (UART10) at 0x10_7d00_1000, SPI 121
 *   - VideoCore mailbox + property channel at 0x10_7c01_3880
 *   - SDHCI (SD card slot) at 0x10_00ff_f000, SPI 273
 *   - PCIe2 root complex with the RP1 south bridge behind it (UARTs, Ethernet,
 *     USB 3, and register files for the rest), its rescal reset and the MIP
 *     that turns RP1's MSI-X writes into GIC interrupts
 * Everything else in the SoC is an "unimplemented" device: reads return 0
 * and writes are ignored (visible with -d unimp).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/boards.h"
#include "hw/arm/boot.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "hw/char/pl011.h"
#include "hw/char/serial.h"
#include "hw/char/bcm4345_bt.h"
#include "hw/intc/arm_gic.h"
#include "hw/misc/unimp.h"
#include "hw/misc/bcm2835_mbox.h"
#include "hw/misc/bcm2835_mbox_defs.h"
#include "hw/misc/bcm2835_property.h"
#include "hw/display/bcm2835_fb.h"
#include "hw/sd/sdhci.h"
#include "hw/sd/sd.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_bridge.h"
#include "hw/pci/msi.h"
#include "hw/pci-host/bcm2712_pcie.h"
#include "hw/misc/rp1.h"
#include "sysemu/sysemu.h"
#include "sysemu/reset.h"
#include "sysemu/blockdev.h"
#include "sysemu/block-backend.h"
#include "exec/address-spaces.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "target/arm/gtimer.h"

#define RASPI5_NUM_CPUS         4
#define RASPI5_NUM_SPIS         320

#define BCM2712_SOC_BASE        0x1000000000ULL     /* everything unmodelled */
#define BCM2712_SOC_SIZE        0x1000000000ULL     /* ... up to and incl. RP1 at 0x1f_0000_0000 */
#define BCM2712_SDHCI_BASE      0x1000fff000ULL
#define BCM2712_SDHCI_SPI       273
#define BCM2712_MBOX_BASE       0x107c013800ULL
#define BCM2712_MBOX_SPI        33
#define BCM2712_UART10_BASE     0x107d001000ULL
#define BCM2712_UART10_SPI      121
#define BCM2712_UARTA_BASE      0x107d50c000ULL     /* to the Bluetooth radio */
#define BCM2712_UARTA_SPI       276
#define BCM2712_UARTA_CLK_HZ    96000000
#define BCM2712_GICD_BASE       0x107fff9000ULL
#define BCM2712_GICC_BASE       0x107fffa000ULL
#define BCM2712_RESCAL_BASE     0x1000119500ULL
#define BCM2712_PCIE2_BASE      0x1000120000ULL
#define BCM2712_MIP_BASE        0x1000130000ULL
#define BCM2712_MIP_SPI_BASE    128
#define BCM2712_PCIE2_INTA_SPI  229
#define BCM2712_PCIE2_RP1_CPU   0x1f00000000ULL     /* where Linux and the firmware put RP1 */
/* Below the SoC devices, above the catch-all for unmodelled ones */
#define BCM2712_PCIE2_OUTBOUND_PRIO (-500)

/* RP1 as the firmware leaves it with pciex4_reset=0, read from a running Pi 5 */
#define FW_RP_BUS_NUMBERS       0x00010100u         /* primary 0, secondary 1, subordinate 1 */
#define FW_RP_MEM_BASE_LIMIT    0xbff08000u         /* 0x8000_0000 - 0xbfff_ffff */
#define FW_RP_COMMAND           0x0146u
#define FW_RP1_BAR0             0x80410000u
#define FW_RP1_BAR1             0x80000000u
#define FW_RP1_BAR2             0x80400000u
#define FW_RP1_COMMAND          0x0546u
#define FW_RP1_MSIX_CONTROL     0xb2
#define FW_RP1_MSIX_ENABLE      0x8000u

#define TYPE_RASPI5_MACHINE MACHINE_TYPE_NAME("raspi5")
OBJECT_DECLARE_SIMPLE_TYPE(Raspi5MachineState, RASPI5_MACHINE)

struct Raspi5MachineState {
    MachineState parent_obj;

    bool pciex4_reset;
    PCIDevice *root_port;
    PCIDevice *rp1;
};

#define RASPI5_VCRAM_SIZE       (64 * MiB)

static struct arm_boot_info raspi5_binfo;

/*
 * PCIe/SATA resistor calibration (brcm,bcm7216-pcie-sata-rescal): calibration
 * finishes as soon as it is started.
 */
#define RESCAL_START    0x0
#define RESCAL_STATUS   0x8

static uint32_t raspi5_rescal_reg[4];

static uint64_t raspi5_rescal_read(void *opaque, hwaddr addr, unsigned size)
{
    if (addr == RESCAL_STATUS) {
        return raspi5_rescal_reg[RESCAL_START / 4] & 1;
    }
    return raspi5_rescal_reg[addr / 4];
}

static void raspi5_rescal_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    raspi5_rescal_reg[addr / 4] = value;
}

static const MemoryRegionOps raspi5_rescal_ops = {
    .read = raspi5_rescal_read,
    .write = raspi5_rescal_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void raspi5_cfg_write(PCIDevice *dev, uint32_t addr, uint32_t value, int len)
{
    pci_host_config_write_common(dev, addr, pci_config_size(dev), value, len);
}

/*
 * config.txt pciex4_reset=0: the firmware does not reset the PCIe link before
 * starting the OS, and RP1 stays as the firmware set it up. QNX depends on this.
 */
static void raspi5_firmware_pcie(Raspi5MachineState *s)
{
    if (s->pciex4_reset) {
        return;
    }
    raspi5_cfg_write(s->root_port, PCI_PRIMARY_BUS, FW_RP_BUS_NUMBERS, 4);
    raspi5_cfg_write(s->root_port, PCI_MEMORY_BASE, FW_RP_MEM_BASE_LIMIT, 4);
    raspi5_cfg_write(s->root_port, PCI_COMMAND, FW_RP_COMMAND, 2);
    raspi5_cfg_write(s->rp1, PCI_BASE_ADDRESS_0, FW_RP1_BAR0, 4);
    raspi5_cfg_write(s->rp1, PCI_BASE_ADDRESS_1, FW_RP1_BAR1, 4);
    raspi5_cfg_write(s->rp1, PCI_BASE_ADDRESS_2, FW_RP1_BAR2, 4);
    raspi5_cfg_write(s->rp1, PCI_COMMAND, FW_RP1_COMMAND, 2);
    raspi5_cfg_write(s->rp1, FW_RP1_MSIX_CONTROL, FW_RP1_MSIX_ENABLE, 2);
}

static void raspi5_create_pcie2(Raspi5MachineState *s, DeviceState *gic)
{
    Object *machine = OBJECT(s);
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *rescal = g_new(MemoryRegion, 1);
    DeviceState *mip, *host;
    PCIDevice *root_port, *rp1;
    SysBusDevice *sbd;
    int n;

    memory_region_init_io(rescal, machine, &raspi5_rescal_ops, NULL,
                          "bcm2712-rescal", 0x10);
    memory_region_add_subregion(sysmem, BCM2712_RESCAL_BASE, rescal);

    mip = qdev_new(TYPE_BCM2712_MIP);
    sbd = SYS_BUS_DEVICE(mip);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_MIP_BASE);
    for (n = 0; n < BCM2712_MIP_NUM_MSIS; n++) {
        qdev_connect_gpio_out(mip, n,
                              qdev_get_gpio_in(gic, BCM2712_MIP_SPI_BASE + n));
    }

    /* The GIC-400 has no MSI support of its own; the MIP provides it */
    msi_nonbroken = true;

    host = qdev_new(TYPE_BCM2712_PCIE_HOST);
    object_property_set_link(OBJECT(host), "cpu-memory", OBJECT(sysmem),
                             &error_abort);
    object_property_set_link(OBJECT(host), "mip-memory",
                             OBJECT(sysbus_mmio_get_region(sbd, 0)), &error_abort);
    qdev_prop_set_uint64(host, "self-base", BCM2712_PCIE2_RP1_CPU);
    sbd = SYS_BUS_DEVICE(host);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_PCIE2_BASE);
    sysbus_mmio_map_overlap(sbd, 1, BCM2712_PCIE_OUTBOUND_BASE,
                            BCM2712_PCIE2_OUTBOUND_PRIO);
    for (n = 0; n < PCI_NUM_PINS; n++) {
        sysbus_connect_irq(sbd, n, qdev_get_gpio_in(gic, BCM2712_PCIE2_INTA_SPI + n));
    }

    root_port = pci_find_device(PCI_HOST_BRIDGE(host)->bus, 0, PCI_DEVFN(0, 0));
    rp1 = pci_new(PCI_DEVFN(0, 0), TYPE_RP1);
    pci_realize_and_unref(rp1, pci_bridge_get_sec_bus(PCI_BRIDGE(root_port)),
                          &error_fatal);
    s->root_port = root_port;
    s->rp1 = rp1;
}

static uint32_t raspi5_board_rev(ram_addr_t ram_size)
{
    /* new-style revision: Pi 5 (type 0x17), BCM2712, Sony UK, rev 1.0 */
    if (ram_size >= 8 * GiB) {
        return 0xd04170;
    } else if (ram_size >= 4 * GiB) {
        return 0xc04170;
    } else if (ram_size >= 2 * GiB) {
        return 0xb04170;
    }
    return 0xa04170;
}

static void raspi5_init(MachineState *machine)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *mbox_mr = g_new(MemoryRegion, 1);
    DeviceState *gic, *dev, *mbox;
    SysBusDevice *sbd;
    Object *fb, *otp;
    DriveInfo *di;
    int n;

    if (machine->ram_size < 1 * GiB) {
        error_report("raspi5: at least 1G of RAM is required");
        exit(1);
    }
    memory_region_add_subregion(sysmem, 0, machine->ram);

    /* Catch-all for the parts of the SoC and RP1 that are not modelled */
    create_unimplemented_device("bcm2712-soc", BCM2712_SOC_BASE, BCM2712_SOC_SIZE);

    /* CPUs */
    for (n = 0; n < machine->smp.cpus; n++) {
        Object *cpuobj = object_new(machine->cpu_type);

        /* The Pi 5 cores report MPIDR Aff1 = core number */
        object_property_set_int(cpuobj, "mp-affinity", n << 8, &error_abort);
        object_property_set_bool(cpuobj, "has_el3", false, NULL);
        object_property_set_bool(cpuobj, "has_el2", true, NULL);
        object_property_set_int(cpuobj, "psci-conduit", QEMU_PSCI_CONDUIT_SMC,
                                &error_abort);
        if (n > 0) {
            object_property_set_bool(cpuobj, "start-powered-off", true,
                                     &error_abort);
        }
        qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
        object_unref(cpuobj);
    }

    /* GIC-400 */
    gic = qdev_new(TYPE_ARM_GIC);
    qdev_prop_set_uint32(gic, "revision", 2);
    qdev_prop_set_uint32(gic, "num-cpu", machine->smp.cpus);
    qdev_prop_set_uint32(gic, "num-irq", RASPI5_NUM_SPIS + GIC_INTERNAL);
    qdev_prop_set_bit(gic, "has-security-extensions", false);
    sbd = SYS_BUS_DEVICE(gic);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_GICD_BASE);
    sysbus_mmio_map(sbd, 1, BCM2712_GICC_BASE);

    for (n = 0; n < machine->smp.cpus; n++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(n));
        int intidbase = RASPI5_NUM_SPIS + n * GIC_INTERNAL;

        sysbus_connect_irq(sbd, n, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, n + machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(sbd, n + 2 * machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(sbd, n + 3 * machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));

        qdev_connect_gpio_out(cpudev, GTIMER_PHYS,
                              qdev_get_gpio_in(gic, intidbase + 30));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT,
                              qdev_get_gpio_in(gic, intidbase + 27));
        qdev_connect_gpio_out(cpudev, GTIMER_HYP,
                              qdev_get_gpio_in(gic, intidbase + 26));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC,
                              qdev_get_gpio_in(gic, intidbase + 29));
    }

    /* Debug UART (UART10) */
    dev = qdev_new(TYPE_PL011);
    qdev_prop_set_chr(dev, "chardev", serial_hd(0));
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_UART10_BASE);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, BCM2712_UART10_SPI));

    /*
     * UARTA, a 16550 with 32-bit registers, and on it the radio's Bluetooth
     * controller. BT_ON is a GPIO this machine does not have, so the
     * controller is powered from the start.
     */
    dev = qdev_new(TYPE_SERIAL_MM);
    qdev_prop_set_uint8(dev, "regshift", 2);
    qdev_prop_set_uint32(dev, "baudbase", BCM2712_UARTA_CLK_HZ / 16);
    qdev_prop_set_uint8(dev, "endianness", DEVICE_LITTLE_ENDIAN);
    qdev_prop_set_uint32(dev, "fifo-size", 32);
    qdev_prop_set_chr(dev, "chardev", bcm4345_bt_new(true));
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_UARTA_BASE);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, BCM2712_UARTA_SPI));

    /* VideoCore mailbox with the property channel */
    memory_region_init(mbox_mr, OBJECT(machine), "bcm2712-mbox",
                       MBOX_CHAN_COUNT << MBOX_AS_CHAN_SHIFT);

    mbox = qdev_new(TYPE_BCM2835_MBOX);
    object_property_add_const_link(OBJECT(mbox), "mbox-mr", OBJECT(mbox_mr));
    sbd = SYS_BUS_DEVICE(mbox);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_MBOX_BASE);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, BCM2712_MBOX_SPI));

    fb = object_new(TYPE_BCM2835_FB);
    object_property_add_child(OBJECT(machine), "fb", fb);
    object_property_add_const_link(fb, "dma-mr", OBJECT(sysmem));
    object_property_set_uint(fb, "vcram-size", RASPI5_VCRAM_SIZE, &error_abort);
    object_property_set_uint(fb, "vcram-base", 1 * GiB - RASPI5_VCRAM_SIZE,
                             &error_abort);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(fb), &error_fatal);
    memory_region_add_subregion(mbox_mr, MBOX_CHAN_FB << MBOX_AS_CHAN_SHIFT,
                sysbus_mmio_get_region(SYS_BUS_DEVICE(fb), 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(fb), 0,
                       qdev_get_gpio_in(mbox, MBOX_CHAN_FB));

    otp = object_new("bcm2835-otp");
    object_property_add_child(OBJECT(machine), "otp", otp);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(otp), &error_fatal);

    dev = qdev_new(TYPE_BCM2835_PROPERTY);
    object_property_add_const_link(OBJECT(dev), "fb", fb);
    object_property_add_const_link(OBJECT(dev), "dma-mr", OBJECT(sysmem));
    object_property_add_const_link(OBJECT(dev), "otp", otp);
    qdev_prop_set_uint32(dev, "board-rev", raspi5_board_rev(machine->ram_size));
    qdev_prop_set_string(dev, "command-line",
                         machine->kernel_cmdline ? machine->kernel_cmdline : "");
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    memory_region_add_subregion(mbox_mr,
                MBOX_CHAN_PROPERTY << MBOX_AS_CHAN_SHIFT,
                sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(mbox, MBOX_CHAN_PROPERTY));

    /* SD card slot: generic SDHCI v3 with the default (ADMA2 capable) capabilities */
    dev = qdev_new(TYPE_SYSBUS_SDHCI);
    qdev_prop_set_uint8(dev, "sd-spec-version", 3);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, BCM2712_SDHCI_BASE);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, BCM2712_SDHCI_SPI));

    di = drive_get(IF_SD, 0, 0);
    if (di) {
        DeviceState *card = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                               &error_fatal);
    }

    raspi5_create_pcie2(RASPI5_MACHINE(machine), gic);

    /* Raw images are loaded at 0x80000, DTB address in x0, entry at EL2 */
    raspi5_binfo.ram_size = machine->ram_size;
    raspi5_binfo.loader_start = 0;
    raspi5_binfo.psci_conduit = QEMU_PSCI_CONDUIT_SMC;
    arm_load_kernel(ARM_CPU(first_cpu), machine, &raspi5_binfo);
}

static void raspi5_reset(MachineState *machine, ShutdownCause reason)
{
    qemu_devices_reset(reason);
    raspi5_firmware_pcie(RASPI5_MACHINE(machine));
}

static bool raspi5_get_pciex4_reset(Object *obj, Error **errp)
{
    return RASPI5_MACHINE(obj)->pciex4_reset;
}

static void raspi5_set_pciex4_reset(Object *obj, bool value, Error **errp)
{
    RASPI5_MACHINE(obj)->pciex4_reset = value;
}

static void raspi5_instance_init(Object *obj)
{
    RASPI5_MACHINE(obj)->pciex4_reset = true;
}

static void raspi5_class_init(ObjectClass *oc, void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Raspberry Pi 5 (minimal BCM2712: UART10, GIC, mailbox, SD, PCIe2 + RP1)";
    mc->init = raspi5_init;
    mc->reset = raspi5_reset;
    mc->block_default_type = IF_SD;
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    /* Linux puts RP1's peripheral BAR at PCI address 0, as on the real board */
    mc->pci_allow_0_address = true;
    mc->default_cpus = mc->min_cpus = mc->max_cpus = RASPI5_NUM_CPUS;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a76");
    mc->default_ram_size = 2 * GiB;
    mc->default_ram_id = "ram";

    object_class_property_add_bool(oc, "pciex4-reset", raspi5_get_pciex4_reset,
                                   raspi5_set_pciex4_reset);
    object_class_property_set_description(oc, "pciex4-reset",
        "Like config.txt pciex4_reset: off leaves RP1 enumerated as the "
        "firmware sets it up (needed by QNX). Default on");
}

static const TypeInfo raspi5_machine_info = {
    .name = TYPE_RASPI5_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(Raspi5MachineState),
    .instance_init = raspi5_instance_init,
    .class_init = raspi5_class_init,
};

static void raspi5_machine_register_types(void)
{
    type_register_static(&raspi5_machine_info);
}

type_init(raspi5_machine_register_types)
