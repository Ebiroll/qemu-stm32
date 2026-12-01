/*
 * Raspberry Pi emulation (c) 2012 Gregory Estrade
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/misc/bcm2835_property.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/irq.h"
#include "hw/misc/bcm2835_mbox_defs.h"
#include "hw/arm/raspberrypi-fw-defs.h"
#include "sysemu/dma.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "trace.h"
#include "hw/arm/raspi_platform.h"

#define VCHI_BUSADDR_SIZE       sizeof(uint32_t)

/* GET_FIRMWARE_VARIANT: the standard firmware, start*.elf */
#define FIRMWARE_VARIANT_START  1

/* GET_FIRMWARE_HASH: the git hash of the firmware build */
#define FIRMWARE_HASH_SIZE      20

/* https://github.com/raspberrypi/firmware/wiki/Mailbox-property-interface */

/*
 * Answer the tag at @value with @len bytes of @data, as much as its
 * @bufsize-byte buffer holds; returns the response length, @len
 */
size_t bcm2835_property_answer(BCM2835PropertyState *s, hwaddr value,
                               uint32_t bufsize, const void *data, size_t len)
{
    dma_memory_write(&s->dma_as, value + 12, data, MIN(bufsize, len),
                     MEMTXATTRS_UNSPECIFIED);
    return len;
}

size_t bcm2835_property_answer32(BCM2835PropertyState *s, hwaddr value,
                                 uint32_t bufsize, uint32_t data)
{
    uint32_t le = cpu_to_le32(data);

    return bcm2835_property_answer(s, value, bufsize, &le, sizeof(le));
}

/*
 * One word of the tag's value buffer, @offset bytes into it. A request
 * field the buffer does not hold reads as zero, and an answer it does not
 * hold is not written; the response length still says how much the whole
 * answer needs.
 */
uint32_t bcm2835_property_get32(BCM2835PropertyState *s, hwaddr value,
                                uint32_t bufsize, uint32_t offset)
{
    if (offset + 4 > bufsize) {
        return 0;
    }
    return ldl_le_phys(&s->dma_as, value + 12 + offset);
}

void bcm2835_property_put32(BCM2835PropertyState *s, hwaddr value,
                            uint32_t bufsize, uint32_t offset, uint32_t data)
{
    if (offset + 4 <= bufsize) {
        stl_le_phys(&s->dma_as, value + 12 + offset, data);
    }
}

/*
 * Answer the tag @tag, whose header is at @value and whose value buffer
 * holds @bufsize bytes; returns the response length. A change to the
 * framebuffer's configuration goes into @fbconfig, and sets
 * @fbconfig_updated.
 */
static size_t bcm2835_property_answer_tag(BCM2835PropertyState *s,
                                          uint32_t tag, hwaddr value,
                                          uint32_t bufsize,
                                          BCM2835FBConfig *fbconfig,
                                          bool *fbconfig_updated)
{
    size_t resplen = 0;

    switch (tag) {
    case RPI_FWREQ_GET_VOLTAGE:
        /* No voltage is modelled: the ID asked for, and 0x80000000 */
        bcm2835_property_put32(s, value, bufsize, 0, 0);
        bcm2835_property_put32(s, value, bufsize, 4, 0x80000000);
        resplen = 8;
        break;
    case RPI_FWREQ_GET_FIRMWARE_REVISION:
        resplen = bcm2835_property_answer32(s, value, bufsize, 346337);
        break;
    case RPI_FWREQ_GET_FIRMWARE_VARIANT:
        resplen = bcm2835_property_answer32(s, value, bufsize,
                                           FIRMWARE_VARIANT_START);
        break;
    case RPI_FWREQ_GET_FIRMWARE_HASH:
        /* No firmware build: an all-zero hash, clipped to the buffer */
        resplen = FIRMWARE_HASH_SIZE;
        address_space_set(&s->dma_as, value + 12, 0,
                          MIN(bufsize, FIRMWARE_HASH_SIZE),
                          MEMTXATTRS_UNSPECIFIED);
        break;
    case RPI_FWREQ_GET_BOARD_MODEL:
        /* As current firmware: boards are told apart by revision */
        resplen = bcm2835_property_answer32(s, value, bufsize, 0);
        break;
    case RPI_FWREQ_GET_BOARD_REVISION:
        resplen = bcm2835_property_answer32(s, value, bufsize,
                                           s->board_rev);
        break;
    case RPI_FWREQ_GET_BOARD_MAC_ADDRESS:
        resplen = bcm2835_property_answer(s, value, bufsize, s->macaddr.a,
                                          sizeof(s->macaddr.a));
        break;
    case RPI_FWREQ_GET_BOARD_SERIAL: {
        uint64_t serial = cpu_to_le64(s->board_serial);

        resplen = bcm2835_property_answer(s, value, bufsize, &serial,
                                          sizeof(serial));
        break;
    }
    case RPI_FWREQ_GET_ARM_MEMORY:
        /* base */
        bcm2835_property_put32(s, value, bufsize, 0, 0);
        /* size */
        bcm2835_property_put32(s, value, bufsize, 4, s->fbdev->vcram_base);
        resplen = 8;
        break;
    case RPI_FWREQ_GET_VC_MEMORY:
        /* base */
        bcm2835_property_put32(s, value, bufsize, 0, s->fbdev->vcram_base);
        /* size */
        bcm2835_property_put32(s, value, bufsize, 4, s->fbdev->vcram_size);
        resplen = 8;
        break;
    case RPI_FWREQ_SET_POWER_STATE:
    {
        /*
         * Assume that whatever device they asked for exists,
         * and we'll just claim we set it to the desired state.
         */
        uint32_t state = bcm2835_property_get32(s, value, bufsize, 4);
        bcm2835_property_put32(s, value, bufsize, 4, (state & 1));
        resplen = 8;
        break;
    }

    /* Clocks */

    case RPI_FWREQ_GET_CLOCK_STATE:
        bcm2835_property_put32(s, value, bufsize, 4, 0x1);
        resplen = 8;
        break;

    case RPI_FWREQ_SET_CLOCK_STATE:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_property: 0x%08x set clock state NYI\n",
                      tag);
        resplen = 8;
        break;

    case RPI_FWREQ_GET_CLOCK_RATE:
    case RPI_FWREQ_GET_MAX_CLOCK_RATE:
    case RPI_FWREQ_GET_MIN_CLOCK_RATE:
    {
        uint32_t rate;

        switch (bcm2835_property_get32(s, value, bufsize, 0)) {
        case RPI_FIRMWARE_EMMC_CLK_ID:
            rate = RPI_FIRMWARE_EMMC_CLK_RATE;
            break;
        case RPI_FIRMWARE_UART_CLK_ID:
            rate = RPI_FIRMWARE_UART_CLK_RATE;
            break;
        case RPI_FIRMWARE_CORE_CLK_ID:
            rate = RPI_FIRMWARE_CORE_CLK_RATE;
            break;
        default:
            rate = RPI_FIRMWARE_DEFAULT_CLK_RATE;
            break;
        }
        bcm2835_property_put32(s, value, bufsize, 4, rate);
        resplen = 8;
        break;
    }

    case RPI_FWREQ_GET_CLOCKS:
        /* TODO: add more clock IDs if needed */
        bcm2835_property_put32(s, value, bufsize, 0, 0);
        bcm2835_property_put32(s, value, bufsize, 4,
                               RPI_FIRMWARE_ARM_CLK_ID);
        resplen = 8;
        break;

    case RPI_FWREQ_SET_CLOCK_RATE:
    case RPI_FWREQ_SET_MAX_CLOCK_RATE:
    case RPI_FWREQ_SET_MIN_CLOCK_RATE:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_property: 0x%08x set clock rate NYI\n",
                      tag);
        resplen = 8;
        break;

    /* Temperature */

    case RPI_FWREQ_GET_TEMPERATURE:
        bcm2835_property_put32(s, value, bufsize, 4, 25000);
        resplen = 8;
        break;

    case RPI_FWREQ_GET_MAX_TEMPERATURE:
        bcm2835_property_put32(s, value, bufsize, 4, 99000);
        resplen = 8;
        break;

    /* Frame buffer */

    case RPI_FWREQ_FRAMEBUFFER_ALLOCATE:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->base);
        bcm2835_property_put32(s, value, bufsize, 4,
                               bcm2835_fb_get_size(fbconfig));
        resplen = 8;
        break;
    case RPI_FWREQ_FRAMEBUFFER_RELEASE:
        resplen = 0;
        break;
    case RPI_FWREQ_FRAMEBUFFER_BLANK:
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_TEST_PHYSICAL_WIDTH_HEIGHT:
    case RPI_FWREQ_FRAMEBUFFER_TEST_VIRTUAL_WIDTH_HEIGHT:
        resplen = 8;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_PHYSICAL_WIDTH_HEIGHT:
        fbconfig->xres = bcm2835_property_get32(s, value, bufsize, 0);
        fbconfig->yres = bcm2835_property_get32(s, value, bufsize, 4);
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
        *fbconfig_updated = true;
        /* fall through */
    case RPI_FWREQ_FRAMEBUFFER_GET_PHYSICAL_WIDTH_HEIGHT:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->xres);
        bcm2835_property_put32(s, value, bufsize, 4, fbconfig->yres);
        resplen = 8;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_VIRTUAL_WIDTH_HEIGHT:
        fbconfig->xres_virtual = bcm2835_property_get32(s, value, bufsize,
                                                       0);
        fbconfig->yres_virtual = bcm2835_property_get32(s, value, bufsize,
                                                       4);
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
        *fbconfig_updated = true;
        /* fall through */
    case RPI_FWREQ_FRAMEBUFFER_GET_VIRTUAL_WIDTH_HEIGHT:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->xres_virtual);
        bcm2835_property_put32(s, value, bufsize, 4, fbconfig->yres_virtual);
        resplen = 8;
        break;
    case RPI_FWREQ_FRAMEBUFFER_TEST_DEPTH:
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_DEPTH:
        fbconfig->bpp = bcm2835_property_get32(s, value, bufsize, 0);
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
        *fbconfig_updated = true;
        /* fall through */
    case RPI_FWREQ_FRAMEBUFFER_GET_DEPTH:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->bpp);
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_TEST_PIXEL_ORDER:
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_PIXEL_ORDER:
        fbconfig->pixo = bcm2835_property_get32(s, value, bufsize, 0);
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
        *fbconfig_updated = true;
        /* fall through */
    case RPI_FWREQ_FRAMEBUFFER_GET_PIXEL_ORDER:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->pixo);
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_TEST_ALPHA_MODE:
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_ALPHA_MODE:
        fbconfig->alpha = bcm2835_property_get32(s, value, bufsize, 0);
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
        *fbconfig_updated = true;
        /* fall through */
    case RPI_FWREQ_FRAMEBUFFER_GET_ALPHA_MODE:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->alpha);
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_GET_PITCH:
        bcm2835_property_put32(s, value, bufsize, 0,
                               bcm2835_fb_get_pitch(fbconfig));
        resplen = 4;
        break;
    case RPI_FWREQ_FRAMEBUFFER_TEST_VIRTUAL_OFFSET:
        resplen = 8;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_VIRTUAL_OFFSET:
        fbconfig->xoffset = bcm2835_property_get32(s, value, bufsize, 0);
        fbconfig->yoffset = bcm2835_property_get32(s, value, bufsize, 4);
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
        *fbconfig_updated = true;
        /* fall through */
    case RPI_FWREQ_FRAMEBUFFER_GET_VIRTUAL_OFFSET:
        bcm2835_property_put32(s, value, bufsize, 0, fbconfig->xoffset);
        bcm2835_property_put32(s, value, bufsize, 4, fbconfig->yoffset);
        resplen = 8;
        break;
    case RPI_FWREQ_FRAMEBUFFER_GET_OVERSCAN:
    case RPI_FWREQ_FRAMEBUFFER_TEST_OVERSCAN:
    case RPI_FWREQ_FRAMEBUFFER_SET_OVERSCAN:
        for (unsigned i = 0; i < 4; i++) {
            bcm2835_property_put32(s, value, bufsize, 4 * i, 0);
        }
        resplen = 16;
        break;
    case RPI_FWREQ_FRAMEBUFFER_SET_PALETTE:
    {
        uint32_t offset = bcm2835_property_get32(s, value, bufsize, 0);
        uint32_t length = bcm2835_property_get32(s, value, bufsize, 4);
        int resp;

        /* Invalid request: out of range, or entries not in the buffer */
        if (offset > 255 || length < 1 || length > 256 ||
            8 + 4 * length > bufsize) {
            resp = 1;
        } else {
            for (uint32_t e = 0; e < length; e++) {
                uint32_t color = bcm2835_property_get32(s, value, bufsize,
                                                        8 + 4 * e);
                stl_le_phys(&s->dma_as,
                            s->fbdev->vcram_base + ((offset + e) << 2), color);
            }
            resp = 0;
        }
        bcm2835_property_put32(s, value, bufsize, 0, resp);
        resplen = 4;
        break;
    }
    case RPI_FWREQ_FRAMEBUFFER_GET_NUM_DISPLAYS:
        resplen = bcm2835_property_answer32(s, value, bufsize, 1);
        break;

    case RPI_FWREQ_GET_DMA_CHANNELS:
        resplen = bcm2835_property_answer32(s, value, bufsize,
                                           s->dma_channel_mask);
        break;

    case RPI_FWREQ_GET_COMMAND_LINE:
        /*
         * We follow the firmware behaviour: no NUL terminator is
         * written to the buffer, and if the buffer is too short
         * we report the required length in the response header
         * and copy nothing to the buffer.
         */
        resplen = strlen(s->command_line);
        if (bufsize >= resplen)
            address_space_write(&s->dma_as, value + 12,
                                MEMTXATTRS_UNSPECIFIED, s->command_line,
                                resplen);
        break;

    case RPI_FWREQ_GET_THROTTLED:
        resplen = bcm2835_property_answer32(s, value, bufsize, 0);
        break;

    case RPI_FWREQ_NOTIFY_REBOOT:
        /*
         * Sent before a reset or a power-off, for the firmware to stop
         * what it drives; the model has nothing to stop
         */
        resplen = 0;
        break;

    case RPI_FWREQ_VCHIQ_INIT:
        bcm2835_property_put32(s, value, bufsize, 0, 0);
        resplen = VCHI_BUSADDR_SIZE;
        break;

    /* Customer OTP */

    case RPI_FWREQ_GET_CUSTOMER_OTP:
    {
        uint32_t start_num = bcm2835_property_get32(s, value, bufsize, 0);
        uint32_t number = bcm2835_property_get32(s, value, bufsize, 4);

        resplen = 8 + 4 * number;

        for (uint32_t n = start_num; n < start_num + number &&
             n < BCM2835_OTP_CUSTOMER_OTP_LEN; n++) {
            uint32_t otp_row = bcm2835_otp_get_row(s->otp,
                                          BCM2835_OTP_CUSTOMER_OTP + n);
            bcm2835_property_put32(s, value, bufsize,
                                   8 + 4 * (n - start_num), otp_row);
        }
        break;
    }
    case RPI_FWREQ_SET_CUSTOMER_OTP:
    {
        uint32_t start_num = bcm2835_property_get32(s, value, bufsize, 0);
        uint32_t number = bcm2835_property_get32(s, value, bufsize, 4);

        resplen = 4;

        /* Magic numbers to permanently lock customer OTP */
        if (start_num == BCM2835_OTP_LOCK_NUM1 &&
            number == BCM2835_OTP_LOCK_NUM2) {
            bcm2835_otp_set_row(s->otp,
                                BCM2835_OTP_ROW_32,
                                BCM2835_OTP_ROW_32_LOCK);
            break;
        }

        /* If row 32 has the lock bit, don't allow further writes */
        if (bcm2835_otp_get_row(s->otp, BCM2835_OTP_ROW_32) &
                                BCM2835_OTP_ROW_32_LOCK) {
            break;
        }

        /* Only the rows the request holds */
        number = MIN(number, bufsize < 8 ? 0 : (bufsize - 8) / 4);
        for (uint32_t n = start_num; n < start_num + number &&
             n < BCM2835_OTP_CUSTOMER_OTP_LEN; n++) {
            uint32_t offset = 8 + 4 * (n - start_num);
            uint32_t otp_row = bcm2835_property_get32(s, value, bufsize,
                                                      offset);
            bcm2835_otp_set_row(s->otp,
                                BCM2835_OTP_CUSTOMER_OTP + n, otp_row);
        }
        break;
    }

    /* Device-specific private key */
    case RPI_FWREQ_GET_PRIVATE_KEY:
    {
        uint32_t start_num = bcm2835_property_get32(s, value, bufsize, 0);
        uint32_t number = bcm2835_property_get32(s, value, bufsize, 4);

        resplen = 8 + 4 * number;

        for (uint32_t n = start_num; n < start_num + number &&
             n < BCM2835_OTP_PRIVATE_KEY_LEN; n++) {
            uint32_t otp_row = bcm2835_otp_get_row(s->otp,
                                          BCM2835_OTP_PRIVATE_KEY + n);
            bcm2835_property_put32(s, value, bufsize,
                                   8 + 4 * (n - start_num), otp_row);
        }
        break;
    }
    case RPI_FWREQ_SET_PRIVATE_KEY:
    {
        uint32_t start_num = bcm2835_property_get32(s, value, bufsize, 0);
        uint32_t number = bcm2835_property_get32(s, value, bufsize, 4);

        resplen = 4;

        /* If row 32 has the lock bit, don't allow further writes */
        if (bcm2835_otp_get_row(s->otp, BCM2835_OTP_ROW_32) &
                                BCM2835_OTP_ROW_32_LOCK) {
            break;
        }

        /* Only the rows the request holds */
        number = MIN(number, bufsize < 8 ? 0 : (bufsize - 8) / 4);
        for (uint32_t n = start_num; n < start_num + number &&
             n < BCM2835_OTP_PRIVATE_KEY_LEN; n++) {
            uint32_t offset = 8 + 4 * (n - start_num);
            uint32_t otp_row = bcm2835_property_get32(s, value, bufsize,
                                                      offset);
            bcm2835_otp_set_row(s->otp,
                                BCM2835_OTP_PRIVATE_KEY + n, otp_row);
        }
        break;
    }
    default:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_property: unhandled tag 0x%08x\n", tag);
        break;
    }

    return resplen;
}

/*
 * Put the framebuffer configuration the tags from @pos to @end set into
 * @fbconfig, validated together. A driver sets the size and the depth in
 * one request and reads the pitch and the allocation after them, and how
 * many lines are kept depends on all three: each tag is answered from
 * the configuration the whole request makes, not from the fields set so
 * far. The tags are walked as bcm2835_property_mbox_push() walks them,
 * and no further.
 */
static void bcm2835_property_take_fb_config(BCM2835PropertyState *s,
                                            hwaddr pos, hwaddr end,
                                            BCM2835FBConfig *fbconfig)
{
    bool set = false;

    while (pos + 12 <= end) {
        hwaddr value = pos;
        uint32_t tag = ldl_le_phys(&s->dma_as, value);
        uint32_t bufsize = ldl_le_phys(&s->dma_as, value + 4);

        if (tag == RPI_FWREQ_PROPERTY_END || value + 12 + bufsize > end) {
            break;
        }
        pos = value + 12 + bufsize;
        switch (tag) {
        case RPI_FWREQ_FRAMEBUFFER_SET_PHYSICAL_WIDTH_HEIGHT:
            fbconfig->xres = bcm2835_property_get32(s, value, bufsize, 0);
            fbconfig->yres = bcm2835_property_get32(s, value, bufsize, 4);
            break;
        case RPI_FWREQ_FRAMEBUFFER_SET_VIRTUAL_WIDTH_HEIGHT:
            fbconfig->xres_virtual = bcm2835_property_get32(s, value,
                                                            bufsize, 0);
            fbconfig->yres_virtual = bcm2835_property_get32(s, value,
                                                            bufsize, 4);
            break;
        case RPI_FWREQ_FRAMEBUFFER_SET_DEPTH:
            fbconfig->bpp = bcm2835_property_get32(s, value, bufsize, 0);
            break;
        case RPI_FWREQ_FRAMEBUFFER_SET_PIXEL_ORDER:
            fbconfig->pixo = bcm2835_property_get32(s, value, bufsize, 0);
            break;
        case RPI_FWREQ_FRAMEBUFFER_SET_ALPHA_MODE:
            fbconfig->alpha = bcm2835_property_get32(s, value, bufsize, 0);
            break;
        case RPI_FWREQ_FRAMEBUFFER_SET_VIRTUAL_OFFSET:
            fbconfig->xoffset = bcm2835_property_get32(s, value, bufsize, 0);
            fbconfig->yoffset = bcm2835_property_get32(s, value, bufsize, 4);
            break;
        default:
            continue;
        }
        set = true;
    }
    if (set) {
        bcm2835_fb_validate_config(s->fbdev, fbconfig);
    }
}

static void bcm2835_property_mbox_push(BCM2835PropertyState *s, uint32_t value)
{
    BCM2835PropertyClass *bpc = BCM2835_PROPERTY_GET_CLASS(s);
    uint32_t tot_len;
    uint32_t bufsize = 0;
    hwaddr end, pos;
    bool malformed = false;

    /*
     * Copy the current state of the framebuffer config; we will update
     * this copy as we process tags and then ask the framebuffer to use
     * it at the end. The request's own changes go in first, so that
     * every tag answers with the framebuffer it leaves.
     */
    BCM2835FBConfig fbconfig = s->fbdev->config;
    bool fbconfig_updated = false;

    value &= ~0xf;

    s->addr = value;

    tot_len = ldl_le_phys(&s->dma_as, value);
    end = (hwaddr)s->addr + tot_len;
    bcm2835_property_take_fb_config(s, (hwaddr)s->addr + 8, end, &fbconfig);

    /* @(addr + 4) : Buffer response code */
    for (pos = (hwaddr)s->addr + 8; ; pos += 12 + bufsize) {
        uint32_t tag;
        /* @(pos + 8) : Request/response indicator */
        size_t resplen;

        /*
         * Only the buffer the header sizes was checked to be readable, so
         * every tag must lie within it: the end tag's word, and for any
         * other tag its 12-byte header and the value buffer it declares.
         * A request cut short is answered with the error code instead.
         */
        if (pos + 4 > end) {
            malformed = true;
            break;
        }
        tag = ldl_le_phys(&s->dma_as, pos);
        if (tag == RPI_FWREQ_PROPERTY_END) {
            break;
        }
        if (pos + 12 > end) {
            malformed = true;
            break;
        }
        bufsize = ldl_le_phys(&s->dma_as, pos + 4);
        if (pos + 12 + bufsize > end) {
            malformed = true;
            break;
        }
        if (!bpc->answer_tag ||
            !bpc->answer_tag(s, tag, pos, bufsize, &resplen)) {
            resplen = bcm2835_property_answer_tag(s, tag, pos, bufsize,
                                                  &fbconfig,
                                                  &fbconfig_updated);
        }

        trace_bcm2835_mbox_property(tag, bufsize, resplen);
        stl_le_phys(&s->dma_as, pos + 8,
                    RPI_FIRMWARE_STATUS_SUCCESS | resplen);
    }
    if (malformed) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: request at 0x%08x cut short at 0x%" HWADDR_PRIx
                      " of its %u bytes\n", __func__, s->addr, pos, tot_len);
    }

    /* Reconfigure framebuffer if required */
    if (fbconfig_updated) {
        bcm2835_fb_reconfigure(s->fbdev, &fbconfig);
    }

    /* Buffer response code */
    stl_le_phys(&s->dma_as, s->addr + 4,
                malformed ? RPI_FIRMWARE_STATUS_ERROR
                          : RPI_FIRMWARE_STATUS_SUCCESS);
}

static uint64_t bcm2835_property_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    BCM2835PropertyState *s = opaque;
    uint32_t res = 0;

    switch (offset) {
    case MBOX_AS_DATA:
        res = MBOX_CHAN_PROPERTY | s->addr;
        s->pending = false;
        qemu_set_irq(s->mbox_irq, 0);
        break;

    case MBOX_AS_PENDING:
        res = s->pending;
        break;

    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: Bad offset %"HWADDR_PRIx"\n",
                      __func__, offset);
        return 0;
    }

    return res;
}

static void bcm2835_property_write(void *opaque, hwaddr offset,
                                   uint64_t value, unsigned size)
{
    BCM2835PropertyState *s = opaque;
    hwaddr buf;

    switch (offset) {
    case MBOX_AS_DATA:
        /* bcm2835_mbox should check our pending status before pushing */
        assert(!s->pending);
        /*
         * The firmware can only reach the buffer through the VideoCore's
         * view of memory, and never answers when any of it is not there:
         * the header, then the whole size the header gives.
         */
        buf = value & ~0xf;
        if (!address_space_access_valid(&s->dma_as, buf, 8, false,
                                        MEMTXATTRS_UNSPECIFIED) ||
            !address_space_access_valid(&s->dma_as, buf,
                                        MAX(ldl_le_phys(&s->dma_as, buf), 8),
                                        false, MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: buffer at bus address 0x%08"PRIx64
                          " is not in memory\n", __func__, buf);
            return;
        }
        s->pending = true;
        bcm2835_property_mbox_push(s, value);
        qemu_set_irq(s->mbox_irq, 1);
        break;

    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: Bad offset %"HWADDR_PRIx"\n",
                      __func__, offset);
        return;
    }
}

static const MemoryRegionOps bcm2835_property_ops = {
    .read = bcm2835_property_read,
    .write = bcm2835_property_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

const VMStateDescription vmstate_bcm2835_property = {
    .name = TYPE_BCM2835_PROPERTY,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_MACADDR(macaddr, BCM2835PropertyState),
        VMSTATE_UINT32(addr, BCM2835PropertyState),
        VMSTATE_BOOL(pending, BCM2835PropertyState),
        VMSTATE_END_OF_LIST()
    }
};

static void bcm2835_property_init(Object *obj)
{
    BCM2835PropertyState *s = BCM2835_PROPERTY(obj);

    memory_region_init_io(&s->iomem, OBJECT(s), &bcm2835_property_ops, s,
                          TYPE_BCM2835_PROPERTY, 0x10);

    /*
     * bcm2835_property_ops call into bcm2835_mbox, which in-turn reads from
     * iomem. As such, mark iomem as re-entracy safe.
     */
    s->iomem.disable_reentrancy_guard = true;

    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->mbox_irq);
}

static void bcm2835_property_reset(DeviceState *dev)
{
    BCM2835PropertyState *s = BCM2835_PROPERTY(dev);

    s->pending = false;
}

static void bcm2835_property_realize(DeviceState *dev, Error **errp)
{
    BCM2835PropertyState *s = BCM2835_PROPERTY(dev);
    Object *obj;

    obj = object_property_get_link(OBJECT(dev), "fb", &error_abort);
    s->fbdev = BCM2835_FB(obj);

    obj = object_property_get_link(OBJECT(dev), "dma-mr", &error_abort);
    s->dma_mr = MEMORY_REGION(obj);
    address_space_init(&s->dma_as, s->dma_mr, TYPE_BCM2835_PROPERTY "-memory");

    obj = object_property_get_link(OBJECT(dev), "otp", &error_abort);
    s->otp = BCM2835_OTP(obj);

    /* TODO: connect to MAC address of USB NIC device, once we emulate it */
    qemu_macaddr_default_if_unset(&s->macaddr);

    bcm2835_property_reset(dev);
}

static Property bcm2835_property_props[] = {
    DEFINE_PROP_UINT32("board-rev", BCM2835PropertyState, board_rev, 0),
    DEFINE_PROP_STRING("command-line", BCM2835PropertyState, command_line),
    DEFINE_PROP_UINT64("board-serial", BCM2835PropertyState, board_serial, 0),
    /* The DMA channels the firmware leaves to the ARM; 2-5 by default */
    DEFINE_PROP_UINT32("dma-channel-mask", BCM2835PropertyState,
                       dma_channel_mask, 0x003c),
    DEFINE_PROP_END_OF_LIST(),
};

static void bcm2835_property_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, bcm2835_property_props);
    dc->realize = bcm2835_property_realize;
    dc->vmsd = &vmstate_bcm2835_property;
}

static const TypeInfo bcm2835_property_info = {
    .name          = TYPE_BCM2835_PROPERTY,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2835PropertyState),
    .class_size    = sizeof(BCM2835PropertyClass),
    .class_init    = bcm2835_property_class_init,
    .instance_init = bcm2835_property_init,
};

static void bcm2835_property_register_types(void)
{
    type_register_static(&bcm2835_property_info);
}

type_init(bcm2835_property_register_types)
