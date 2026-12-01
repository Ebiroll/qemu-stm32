/*
 * Broadcom BCM4345C0 (CYW43455) Bluetooth controller, UART (H4) side
 *
 * The Bluetooth half of the Raspberry Pi 5's radio, as a host sees it on
 * the UART: HCI commands in, HCI events out. It is a controller with no
 * radio. Everything a host stack does to bring the chip up works, the way
 * Linux's btbcm/hci_bcm and Broadcom's own libbt-vendor do it:
 *
 *   - BT_REG_ON power control and the 115200 baud ROM default
 *   - the vendor commands: firmware download (Download Minidriver, Write
 *     RAM, Launch RAM), Update UART Baud Rate, Write BD_ADDR, sleep mode
 *     and PCM setup, and the chip identification ones
 *   - the HCI commands of controller initialisation
 *
 * Nobody else is on the air: an inquiry ends empty, a connection attempt
 * ends with a page timeout, scanning sees no advertisers.
 *
 * Bytes sent at a baud rate other than the chip's are dropped, as the chip
 * would see framing errors, so a host that gets the baud rate switch wrong
 * loses the controller here as well.
 *
 * It is a character backend, not a device: the board gives it to the UART
 * the chip is wired to.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/fifo8.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "qapi/error.h"
#include "chardev/char.h"
#include "chardev/char-serial.h"
#include "sysemu/reset.h"
#include "hw/char/bcm4345_bt.h"
#include "trace.h"

#define H4_COMMAND              0x01
#define H4_ACL                  0x02
#define H4_SCO                  0x03
#define H4_EVENT                0x04
#define H4_ISO                  0x05

#define EVT_INQUIRY_COMPLETE    0x01
#define EVT_CONN_COMPLETE       0x03
#define EVT_REMOTE_NAME         0x07
#define EVT_CMD_COMPLETE        0x0e
#define EVT_CMD_STATUS          0x0f
#define EVT_LE_META             0x3e

#define ST_OK                   0x00
#define ST_UNKNOWN_COMMAND      0x01
#define ST_NO_CONNECTION        0x02
#define ST_PAGE_TIMEOUT         0x04
#define ST_DISALLOWED           0x0c
#define ST_INVALID_PARAMS       0x12

#define OP(ogf, ocf)            (((ogf) << 10) | (ocf))

#define OP_INQUIRY              OP(1, 0x01)
#define OP_INQUIRY_CANCEL       OP(1, 0x02)
#define OP_CREATE_CONN          OP(1, 0x05)
#define OP_DISCONNECT           OP(1, 0x06)
#define OP_CREATE_CONN_CANCEL   OP(1, 0x08)
#define OP_REMOTE_NAME          OP(1, 0x19)
#define OP_REMOTE_NAME_CANCEL   OP(1, 0x1a)
#define OP_RD_DEF_LINK_POLICY   OP(2, 0x0e)
#define OP_WR_DEF_LINK_POLICY   OP(2, 0x0f)
#define OP_SET_EVENT_MASK       OP(3, 0x01)
#define OP_RESET                OP(3, 0x03)
#define OP_SET_EVENT_FILTER     OP(3, 0x05)
#define OP_RD_STORED_LINK_KEY   OP(3, 0x0d)
#define OP_DEL_STORED_LINK_KEY  OP(3, 0x12)
#define OP_WR_LOCAL_NAME        OP(3, 0x13)
#define OP_RD_LOCAL_NAME        OP(3, 0x14)
#define OP_RD_CONN_ACCEPT_TO    OP(3, 0x15)
#define OP_WR_CONN_ACCEPT_TO    OP(3, 0x16)
#define OP_RD_PAGE_TO           OP(3, 0x17)
#define OP_WR_PAGE_TO           OP(3, 0x18)
#define OP_RD_SCAN_ENABLE       OP(3, 0x19)
#define OP_WR_SCAN_ENABLE       OP(3, 0x1a)
#define OP_RD_PAGE_SCAN_ACT     OP(3, 0x1b)
#define OP_WR_PAGE_SCAN_ACT     OP(3, 0x1c)
#define OP_RD_INQ_SCAN_ACT      OP(3, 0x1d)
#define OP_WR_INQ_SCAN_ACT      OP(3, 0x1e)
#define OP_RD_AUTH_ENABLE       OP(3, 0x1f)
#define OP_WR_AUTH_ENABLE       OP(3, 0x20)
#define OP_RD_CLASS_OF_DEV      OP(3, 0x23)
#define OP_WR_CLASS_OF_DEV      OP(3, 0x24)
#define OP_RD_VOICE_SETTING     OP(3, 0x25)
#define OP_WR_VOICE_SETTING     OP(3, 0x26)
#define OP_SET_C2H_FLOW         OP(3, 0x31)
#define OP_HOST_BUFFER_SIZE     OP(3, 0x33)
#define OP_HOST_NUM_COMPLETED   OP(3, 0x35)
#define OP_RD_NUM_IAC           OP(3, 0x38)
#define OP_RD_IAC_LAP           OP(3, 0x39)
#define OP_WR_IAC_LAP           OP(3, 0x3a)
#define OP_RD_INQ_SCAN_TYPE     OP(3, 0x42)
#define OP_WR_INQ_SCAN_TYPE     OP(3, 0x43)
#define OP_RD_INQUIRY_MODE      OP(3, 0x44)
#define OP_WR_INQUIRY_MODE      OP(3, 0x45)
#define OP_RD_PAGE_SCAN_TYPE    OP(3, 0x46)
#define OP_WR_PAGE_SCAN_TYPE    OP(3, 0x47)
#define OP_RD_EIR               OP(3, 0x51)
#define OP_WR_EIR               OP(3, 0x52)
#define OP_RD_SSP_MODE          OP(3, 0x55)
#define OP_WR_SSP_MODE          OP(3, 0x56)
#define OP_RD_INQ_TX_POWER      OP(3, 0x58)
#define OP_SET_EVENT_MASK_2     OP(3, 0x63)
#define OP_RD_LE_HOST           OP(3, 0x6c)
#define OP_WR_LE_HOST           OP(3, 0x6d)
#define OP_RD_LOCAL_VERSION     OP(4, 0x01)
#define OP_RD_LOCAL_COMMANDS    OP(4, 0x02)
#define OP_RD_LOCAL_FEATURES    OP(4, 0x03)
#define OP_RD_LOCAL_EXT_FEAT    OP(4, 0x04)
#define OP_RD_BUFFER_SIZE       OP(4, 0x05)
#define OP_RD_BD_ADDR           OP(4, 0x09)
#define OP_LE_SET_EVENT_MASK    OP(8, 0x01)
#define OP_LE_RD_BUFFER_SIZE    OP(8, 0x02)
#define OP_LE_RD_LOCAL_FEAT     OP(8, 0x03)
#define OP_LE_SET_RANDOM_ADDR   OP(8, 0x05)
#define OP_LE_SET_ADV_PARAMS    OP(8, 0x06)
#define OP_LE_RD_ADV_TX_POWER   OP(8, 0x07)
#define OP_LE_SET_ADV_DATA      OP(8, 0x08)
#define OP_LE_SET_SCAN_RSP      OP(8, 0x09)
#define OP_LE_SET_ADV_ENABLE    OP(8, 0x0a)
#define OP_LE_SET_SCAN_PARAMS   OP(8, 0x0b)
#define OP_LE_SET_SCAN_ENABLE   OP(8, 0x0c)
#define OP_LE_CREATE_CONN       OP(8, 0x0d)
#define OP_LE_CREATE_CONN_CANCEL OP(8, 0x0e)
#define OP_LE_RD_WL_SIZE        OP(8, 0x0f)
#define OP_LE_CLEAR_WL          OP(8, 0x10)
#define OP_LE_ADD_WL            OP(8, 0x11)
#define OP_LE_DEL_WL            OP(8, 0x12)
#define OP_LE_RAND              OP(8, 0x18)
#define OP_LE_RD_STATES         OP(8, 0x1c)

/* Broadcom's vendor commands, named as Linux and libbt-vendor name them */
#define OP_BCM_WRITE_BD_ADDR    OP(0x3f, 0x01)
#define OP_BCM_UPDATE_BAUDRATE  OP(0x3f, 0x18)
#define OP_BCM_WR_SCO_PCM_INT   OP(0x3f, 0x1c)
#define OP_BCM_RD_SCO_PCM_INT   OP(0x3f, 0x1d)
#define OP_BCM_WR_PCM_FORMAT    OP(0x3f, 0x1e)
#define OP_BCM_SET_SLEEP_MODE   OP(0x3f, 0x27)
#define OP_BCM_DOWNLOAD_MINIDRV OP(0x3f, 0x2e)
#define OP_BCM_WR_UART_CLOCK    OP(0x3f, 0x45)
#define OP_BCM_WRITE_RAM        OP(0x3f, 0x4c)
#define OP_BCM_LAUNCH_RAM       OP(0x3f, 0x4e)
#define OP_BCM_RD_CTRL_FEATURES OP(0x3f, 0x6e)
#define OP_BCM_RD_VERBOSE_CFG   OP(0x3f, 0x79)
#define OP_BCM_WR_I2SPCM_PARAM  OP(0x3f, 0x7e)

/*
 * The commands the controller knows, with each one's place in the answer
 * to Read Local Supported Commands (Core spec Vol 4 Part E 6.27). Vendor
 * commands have no place there.
 */
#define NO_BIT 0xff
static const struct {
    uint16_t opcode;
    uint8_t octet, bit;
} bcm4345_bt_commands[] = {
    { OP_INQUIRY, 0, 0 },           { OP_INQUIRY_CANCEL, 0, 1 },
    { OP_CREATE_CONN, 0, 4 },       { OP_DISCONNECT, 0, 5 },
    { OP_CREATE_CONN_CANCEL, 0, 7 }, { OP_REMOTE_NAME, 2, 3 },
    { OP_REMOTE_NAME_CANCEL, 2, 4 },
    { OP_RD_DEF_LINK_POLICY, 5, 3 }, { OP_WR_DEF_LINK_POLICY, 5, 4 },
    { OP_SET_EVENT_MASK, 5, 6 },    { OP_RESET, 5, 7 },
    { OP_SET_EVENT_FILTER, 6, 0 },  { OP_RD_STORED_LINK_KEY, 6, 5 },
    { OP_DEL_STORED_LINK_KEY, 6, 7 },
    { OP_WR_LOCAL_NAME, 7, 0 },     { OP_RD_LOCAL_NAME, 7, 1 },
    { OP_RD_CONN_ACCEPT_TO, 7, 2 }, { OP_WR_CONN_ACCEPT_TO, 7, 3 },
    { OP_RD_PAGE_TO, 7, 4 },        { OP_WR_PAGE_TO, 7, 5 },
    { OP_RD_SCAN_ENABLE, 7, 6 },    { OP_WR_SCAN_ENABLE, 7, 7 },
    { OP_RD_PAGE_SCAN_ACT, 8, 0 },  { OP_WR_PAGE_SCAN_ACT, 8, 1 },
    { OP_RD_INQ_SCAN_ACT, 8, 2 },   { OP_WR_INQ_SCAN_ACT, 8, 3 },
    { OP_RD_AUTH_ENABLE, 8, 4 },    { OP_WR_AUTH_ENABLE, 8, 5 },
    { OP_RD_CLASS_OF_DEV, 9, 0 },   { OP_WR_CLASS_OF_DEV, 9, 1 },
    { OP_RD_VOICE_SETTING, 9, 2 },  { OP_WR_VOICE_SETTING, 9, 3 },
    { OP_SET_C2H_FLOW, 10, 5 },     { OP_HOST_BUFFER_SIZE, 10, 6 },
    { OP_HOST_NUM_COMPLETED, 10, 7 },
    { OP_RD_NUM_IAC, 11, 2 },       { OP_RD_IAC_LAP, 11, 3 },
    { OP_WR_IAC_LAP, 11, 4 },
    { OP_RD_INQ_SCAN_TYPE, 12, 4 }, { OP_WR_INQ_SCAN_TYPE, 12, 5 },
    { OP_RD_INQUIRY_MODE, 12, 6 },  { OP_WR_INQUIRY_MODE, 12, 7 },
    { OP_RD_PAGE_SCAN_TYPE, 13, 0 }, { OP_WR_PAGE_SCAN_TYPE, 13, 1 },
    { OP_RD_LOCAL_VERSION, 14, 3 }, { OP_RD_LOCAL_COMMANDS, 14, 4 },
    { OP_RD_LOCAL_FEATURES, 14, 5 }, { OP_RD_LOCAL_EXT_FEAT, 14, 6 },
    { OP_RD_BUFFER_SIZE, 14, 7 },   { OP_RD_BD_ADDR, 15, 1 },
    { OP_RD_EIR, 17, 0 },           { OP_WR_EIR, 17, 1 },
    { OP_RD_SSP_MODE, 17, 5 },      { OP_WR_SSP_MODE, 17, 6 },
    { OP_RD_INQ_TX_POWER, 18, 0 },  { OP_SET_EVENT_MASK_2, 22, 2 },
    { OP_RD_LE_HOST, 24, 5 },       { OP_WR_LE_HOST, 24, 6 },
    { OP_LE_SET_EVENT_MASK, 25, 0 }, { OP_LE_RD_BUFFER_SIZE, 25, 1 },
    { OP_LE_RD_LOCAL_FEAT, 25, 2 }, { OP_LE_SET_RANDOM_ADDR, 25, 4 },
    { OP_LE_SET_ADV_PARAMS, 25, 5 }, { OP_LE_RD_ADV_TX_POWER, 25, 6 },
    { OP_LE_SET_ADV_DATA, 25, 7 },  { OP_LE_SET_SCAN_RSP, 26, 0 },
    { OP_LE_SET_ADV_ENABLE, 26, 1 }, { OP_LE_SET_SCAN_PARAMS, 26, 2 },
    { OP_LE_SET_SCAN_ENABLE, 26, 3 }, { OP_LE_CREATE_CONN, 26, 4 },
    { OP_LE_CREATE_CONN_CANCEL, 26, 5 }, { OP_LE_RD_WL_SIZE, 26, 6 },
    { OP_LE_CLEAR_WL, 26, 7 },      { OP_LE_ADD_WL, 27, 0 },
    { OP_LE_DEL_WL, 27, 1 },        { OP_LE_RAND, 27, 7 },
    { OP_LE_RD_STATES, 28, 3 },
    { OP_BCM_WRITE_BD_ADDR, NO_BIT },   { OP_BCM_UPDATE_BAUDRATE, NO_BIT },
    { OP_BCM_WR_SCO_PCM_INT, NO_BIT },  { OP_BCM_RD_SCO_PCM_INT, NO_BIT },
    { OP_BCM_WR_PCM_FORMAT, NO_BIT },   { OP_BCM_SET_SLEEP_MODE, NO_BIT },
    { OP_BCM_DOWNLOAD_MINIDRV, NO_BIT }, { OP_BCM_WR_UART_CLOCK, NO_BIT },
    { OP_BCM_WRITE_RAM, NO_BIT },       { OP_BCM_LAUNCH_RAM, NO_BIT },
    { OP_BCM_RD_CTRL_FEATURES, NO_BIT }, { OP_BCM_RD_VERBOSE_CFG, NO_BIT },
    { OP_BCM_WR_I2SPCM_PARAM, NO_BIT },
};

/* Identity: what Linux's btbcm reports for the radio of a Pi 3B+/4/5 */
#define BCM4345_HCI_VERSION     0x09        /* Bluetooth 5.0 */
#define BCM4345_MANUFACTURER    0x000f      /* Broadcom */
#define BCM4345_LMP_SUBVERSION  0x6119      /* BCM4345C0, 003.001.025 */
#define BCM4345_PATCHED_BUILD   382         /* HCI revision once patched */
#define BCM4345_CHIP_ID         107
#define BCM4345_ROM_NAME        "BCM4345C0"
#define BCM4345_PATCHED_NAME    "BCM4345C0 37.4MHz Raspberry Pi 3+-0190"
#define BCM4345_ROM_BAUD        115200

/* The address of a BCM4345C0 that was given none (Linux: BDADDR_BCM4345C0) */
static const uint8_t bcm4345_default_bdaddr[6] = {
    0xac, 0x1f, 0x00, 0xc0, 0x45, 0x43
};

/* LMP features: BR/EDR and LE, EIR, secure simple pairing, extended features */
static const uint8_t bcm4345_lmp_features[8] = {
    0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87
};

#define BCM4345_ACL_MTU         1021
#define BCM4345_ACL_PACKETS     8
#define BCM4345_SCO_MTU         64
#define BCM4345_SCO_PACKETS     1
#define BCM4345_LE_MTU          251
#define BCM4345_LE_PACKETS      8
#define BCM4345_WHITE_LIST_SIZE 16

#define BT_NAME_LEN             248
#define BT_EIR_LEN              240
#define BT_IN_MAX               (1 + 4 + BCM4345_ACL_MTU)
#define BT_OUT_SIZE             4096
/* How long the chip takes to answer; also keeps replies out of the UART's
 * own transmit path */
#define BT_REPLY_DELAY_NS       (200 * SCALE_US)

struct Bcm4345BtChardev {
    Chardev parent;

    QEMUTimer *out_timer;
    QEMUTimer *inquiry_timer;
    Fifo8 out;

    bool power_default;         /* BT_REG_ON out of reset */
    bool powered;
    bool patched;               /* firmware was downloaded and launched */
    bool downloading;
    uint32_t ram_bytes;
    uint32_t baud;              /* the chip's */
    uint32_t uart_baud;         /* the host UART's, 0 while unknown */
    bool baud_warned;

    /* H4 receiver */
    uint8_t in[BT_IN_MAX];
    uint32_t in_len;
    uint32_t in_skip;

    /* Host visible controller state */
    uint8_t bdaddr[6];
    uint8_t name[BT_NAME_LEN];
    uint8_t eir[1 + BT_EIR_LEN];
    uint8_t class_of_dev[3];
    uint8_t pcm_int[5];
    uint8_t le_host[2];
    uint16_t voice_setting;
    uint16_t conn_accept_to;
    uint16_t page_to;
    uint16_t link_policy;
    uint8_t scan_enable;
    uint8_t auth_enable;
    uint8_t inquiry_mode;
    uint8_t inq_scan_type;
    uint8_t page_scan_type;
    uint8_t ssp_mode;
    bool inquiring;
    bool le_connecting;
};

OBJECT_DECLARE_SIMPLE_TYPE(Bcm4345BtChardev, CHARDEV_BCM4345_BT)

static void bcm4345_bt_flush(Bcm4345BtChardev *s)
{
    Chardev *chr = CHARDEV(s);

    while (!fifo8_is_empty(&s->out)) {
        uint32_t n = qemu_chr_be_can_write(chr);
        const uint8_t *buf;

        if (!n) {
            break;      /* chr_accept_input continues */
        }
        buf = fifo8_pop_buf(&s->out, MIN(n, fifo8_num_used(&s->out)), &n);
        qemu_chr_be_write(chr, buf, n);
    }
}

static void bcm4345_bt_out_timer(void *opaque)
{
    bcm4345_bt_flush(opaque);
}

static void bcm4345_bt_accept_input(Chardev *chr)
{
    bcm4345_bt_flush(CHARDEV_BCM4345_BT(chr));
}

static void bcm4345_bt_event(Bcm4345BtChardev *s, uint8_t event,
                             const uint8_t *params, unsigned len)
{
    uint8_t hdr[3] = { H4_EVENT, event, len };

    if (fifo8_num_free(&s->out) < sizeof(hdr) + len) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4345-bt: the host does not read "
                      "its UART; event 0x%02x dropped\n", event);
        return;
    }
    trace_bcm4345_bt_event(event, len);
    fifo8_push_all(&s->out, hdr, sizeof(hdr));
    fifo8_push_all(&s->out, params, len);
    if (!timer_pending(s->out_timer)) {
        timer_mod(s->out_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  BT_REPLY_DELAY_NS);
    }
}

/* Command Complete: @rp is the return parameters, status first */
static void bcm4345_bt_complete(Bcm4345BtChardev *s, uint16_t opcode,
                                const uint8_t *rp, unsigned len)
{
    uint8_t ev[3 + 255];

    ev[0] = 1;                  /* the host may send one more command */
    stw_le_p(ev + 1, opcode);
    memcpy(ev + 3, rp, len);
    bcm4345_bt_event(s, EVT_CMD_COMPLETE, ev, 3 + len);
}

static void bcm4345_bt_status(Bcm4345BtChardev *s, uint16_t opcode,
                              uint8_t status)
{
    uint8_t ev[4] = { status, 1 };

    stw_le_p(ev + 2, opcode);
    bcm4345_bt_event(s, EVT_CMD_STATUS, ev, sizeof(ev));
}

static void bcm4345_bt_default_name(Bcm4345BtChardev *s)
{
    memset(s->name, 0, sizeof(s->name));
    strcpy((char *)s->name,
           s->patched ? BCM4345_PATCHED_NAME : BCM4345_ROM_NAME);
}

/* HCI Reset: the link layer state goes, the chip's configuration stays */
static void bcm4345_bt_hci_reset(Bcm4345BtChardev *s)
{
    timer_del(s->inquiry_timer);
    s->inquiring = false;
    s->le_connecting = false;
    s->downloading = false;
    bcm4345_bt_default_name(s);
    memset(s->eir, 0, sizeof(s->eir));
    memset(s->class_of_dev, 0, sizeof(s->class_of_dev));
    memset(s->le_host, 0, sizeof(s->le_host));
    s->voice_setting = 0x0060;
    s->conn_accept_to = 0x1f40;
    s->page_to = 0x2000;
    s->link_policy = 0;
    s->scan_enable = 0;
    s->auth_enable = 0;
    s->inquiry_mode = 0;
    s->inq_scan_type = 0;
    s->page_scan_type = 0;
    s->ssp_mode = 0;
}

/* BT_REG_ON going high: the ROM boots, at its default baud rate */
static void bcm4345_bt_power_on(Bcm4345BtChardev *s)
{
    s->powered = true;
    s->patched = false;
    s->ram_bytes = 0;
    s->baud = BCM4345_ROM_BAUD;
    s->baud_warned = false;
    s->in_len = 0;
    s->in_skip = 0;
    memcpy(s->bdaddr, bcm4345_default_bdaddr, sizeof(s->bdaddr));
    memset(s->pcm_int, 0, sizeof(s->pcm_int));
    timer_del(s->out_timer);
    fifo8_reset(&s->out);
    bcm4345_bt_hci_reset(s);
}

static void bcm4345_bt_power_off(Bcm4345BtChardev *s)
{
    s->powered = false;
    timer_del(s->out_timer);
    timer_del(s->inquiry_timer);
    fifo8_reset(&s->out);
}

void bcm4345_bt_set_power(Chardev *chr, bool on)
{
    Bcm4345BtChardev *s = CHARDEV_BCM4345_BT(chr);

    trace_bcm4345_bt_power(on);
    if (on) {
        bcm4345_bt_power_on(s);
    } else {
        bcm4345_bt_power_off(s);
    }
}

static void bcm4345_bt_inquiry_done(void *opaque)
{
    Bcm4345BtChardev *s = opaque;
    uint8_t status = ST_OK;

    s->inquiring = false;
    bcm4345_bt_event(s, EVT_INQUIRY_COMPLETE, &status, 1);
}

static bool bcm4345_bt_known(uint16_t opcode)
{
    for (int i = 0; i < ARRAY_SIZE(bcm4345_bt_commands); i++) {
        if (bcm4345_bt_commands[i].opcode == opcode) {
            return true;
        }
    }
    return false;
}

static void bcm4345_bt_command(Bcm4345BtChardev *s, uint16_t opcode,
                               const uint8_t *p, unsigned len)
{
    uint8_t rp[252] = { ST_OK };    /* return parameters, status first */
    unsigned rlen = 1;

    trace_bcm4345_bt_command(opcode, len);

    if (!bcm4345_bt_known(opcode)) {
        qemu_log_mask(LOG_UNIMP, "bcm4345-bt: unknown HCI command 0x%04x "
                      "(OGF 0x%02x OCF 0x%03x), %u parameter bytes\n",
                      opcode, opcode >> 10, opcode & 0x3ff, len);
        rp[0] = ST_UNKNOWN_COMMAND;
        bcm4345_bt_complete(s, opcode, rp, 1);
        return;
    }

    /* The ROM's download mode takes nothing but the download itself */
    if (s->downloading && opcode != OP_BCM_WRITE_RAM &&
        opcode != OP_BCM_LAUNCH_RAM && opcode != OP_RESET) {
        rp[0] = ST_DISALLOWED;
        bcm4345_bt_complete(s, opcode, rp, 1);
        return;
    }

    switch (opcode) {
    /* Commands answered with Command Status, and an event later */
    case OP_INQUIRY:
        if (len < 5 || !p[3]) {
            bcm4345_bt_status(s, opcode, ST_INVALID_PARAMS);
            return;
        }
        bcm4345_bt_status(s, opcode, s->inquiring ? ST_DISALLOWED : ST_OK);
        if (!s->inquiring) {
            /* Inquiry_Length counts units of 1.28 s */
            s->inquiring = true;
            timer_mod(s->inquiry_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      p[3] * 1280 * (int64_t)SCALE_MS);
        }
        return;
    case OP_CREATE_CONN: {
        uint8_t ev[11] = { ST_PAGE_TIMEOUT };

        if (len < 6) {
            bcm4345_bt_status(s, opcode, ST_INVALID_PARAMS);
            return;
        }
        bcm4345_bt_status(s, opcode, ST_OK);
        memcpy(ev + 3, p, 6);
        ev[9] = 1;              /* ACL */
        bcm4345_bt_event(s, EVT_CONN_COMPLETE, ev, sizeof(ev));
        return;
    }
    case OP_REMOTE_NAME: {
        uint8_t ev[1 + 6 + BT_NAME_LEN] = { ST_PAGE_TIMEOUT };

        if (len < 6) {
            bcm4345_bt_status(s, opcode, ST_INVALID_PARAMS);
            return;
        }
        bcm4345_bt_status(s, opcode, ST_OK);
        memcpy(ev + 1, p, 6);
        bcm4345_bt_event(s, EVT_REMOTE_NAME, ev, sizeof(ev));
        return;
    }
    case OP_DISCONNECT:
        bcm4345_bt_status(s, opcode, ST_NO_CONNECTION);
        return;
    case OP_LE_CREATE_CONN:
        /* Stays pending until cancelled: nobody advertises */
        bcm4345_bt_status(s, opcode, s->le_connecting ? ST_DISALLOWED : ST_OK);
        s->le_connecting = true;
        return;
    case OP_HOST_NUM_COMPLETED:
        return;                 /* the one command with no event at all */

    case OP_INQUIRY_CANCEL:
        if (!s->inquiring) {
            rp[0] = ST_DISALLOWED;
        }
        s->inquiring = false;
        timer_del(s->inquiry_timer);
        break;
    case OP_CREATE_CONN_CANCEL:
    case OP_REMOTE_NAME_CANCEL:
        rp[0] = ST_NO_CONNECTION;
        if (len >= 6) {
            memcpy(rp + 1, p, 6);
        }
        rlen = 7;
        break;
    case OP_LE_CREATE_CONN_CANCEL:
        if (!s->le_connecting) {
            rp[0] = ST_DISALLOWED;
            break;
        }
        s->le_connecting = false;
        bcm4345_bt_complete(s, opcode, rp, 1);
        {
            /* LE Connection Complete, status Unknown Connection Identifier */
            uint8_t ev[19] = { 0x01, ST_NO_CONNECTION };

            bcm4345_bt_event(s, EVT_LE_META, ev, sizeof(ev));
        }
        return;

    case OP_RESET:
        bcm4345_bt_hci_reset(s);
        break;

    case OP_RD_LOCAL_VERSION:
        rp[1] = BCM4345_HCI_VERSION;
        stw_le_p(rp + 2, s->patched ? BCM4345_PATCHED_BUILD : 0);
        rp[4] = BCM4345_HCI_VERSION;        /* LMP version, the same */
        stw_le_p(rp + 5, BCM4345_MANUFACTURER);
        stw_le_p(rp + 7, BCM4345_LMP_SUBVERSION);
        rlen = 9;
        break;
    case OP_RD_LOCAL_COMMANDS:
        for (int i = 0; i < ARRAY_SIZE(bcm4345_bt_commands); i++) {
            if (bcm4345_bt_commands[i].octet != NO_BIT) {
                rp[1 + bcm4345_bt_commands[i].octet] |=
                    1 << bcm4345_bt_commands[i].bit;
            }
        }
        rlen = 1 + 64;
        break;
    case OP_RD_LOCAL_FEATURES:
        memcpy(rp + 1, bcm4345_lmp_features, 8);
        rlen = 9;
        break;
    case OP_RD_LOCAL_EXT_FEAT:
        if (len < 1) {
            rp[0] = ST_INVALID_PARAMS;
            break;
        }
        rp[1] = p[0];
        rp[2] = 1;              /* highest page */
        if (p[0] == 0) {
            memcpy(rp + 3, bcm4345_lmp_features, 8);
        } else if (p[0] == 1) {
            /* The host's features: SSP, LE, simultaneous LE and BR/EDR */
            rp[3] = (s->ssp_mode ? 0x01 : 0) | (s->le_host[0] ? 0x02 : 0) |
                    (s->le_host[1] ? 0x04 : 0);
        }
        rlen = 11;
        break;
    case OP_RD_BUFFER_SIZE:
        stw_le_p(rp + 1, BCM4345_ACL_MTU);
        rp[3] = BCM4345_SCO_MTU;
        stw_le_p(rp + 4, BCM4345_ACL_PACKETS);
        stw_le_p(rp + 6, BCM4345_SCO_PACKETS);
        rlen = 8;
        break;
    case OP_RD_BD_ADDR:
        memcpy(rp + 1, s->bdaddr, 6);
        rlen = 7;
        break;

    case OP_RD_LOCAL_NAME:
        memcpy(rp + 1, s->name, BT_NAME_LEN);
        rlen = 1 + BT_NAME_LEN;
        break;
    case OP_WR_LOCAL_NAME:
        memset(s->name, 0, sizeof(s->name));
        memcpy(s->name, p, MIN(len, BT_NAME_LEN));
        break;
    case OP_RD_EIR:
        memcpy(rp + 1, s->eir, sizeof(s->eir));
        rlen = 1 + sizeof(s->eir);
        break;
    case OP_WR_EIR:
        memset(s->eir, 0, sizeof(s->eir));
        memcpy(s->eir, p, MIN(len, sizeof(s->eir)));
        break;
    case OP_RD_CLASS_OF_DEV:
        memcpy(rp + 1, s->class_of_dev, 3);
        rlen = 4;
        break;
    case OP_WR_CLASS_OF_DEV:
        if (len >= 3) {
            memcpy(s->class_of_dev, p, 3);
        }
        break;
    case OP_RD_LE_HOST:
        memcpy(rp + 1, s->le_host, 2);
        rlen = 3;
        break;
    case OP_WR_LE_HOST:
        if (len >= 2) {
            memcpy(s->le_host, p, 2);
        }
        break;

#define RD16(op, field) \
    case op: stw_le_p(rp + 1, s->field); rlen = 3; break
#define WR16(op, field) \
    case op: if (len >= 2) { s->field = lduw_le_p(p); } break
#define RD8(op, field) \
    case op: rp[1] = s->field; rlen = 2; break
#define WR8(op, field) \
    case op: if (len >= 1) { s->field = p[0]; } break
    RD16(OP_RD_VOICE_SETTING, voice_setting);
    WR16(OP_WR_VOICE_SETTING, voice_setting);
    RD16(OP_RD_CONN_ACCEPT_TO, conn_accept_to);
    WR16(OP_WR_CONN_ACCEPT_TO, conn_accept_to);
    RD16(OP_RD_PAGE_TO, page_to);
    WR16(OP_WR_PAGE_TO, page_to);
    RD16(OP_RD_DEF_LINK_POLICY, link_policy);
    WR16(OP_WR_DEF_LINK_POLICY, link_policy);
    RD8(OP_RD_SCAN_ENABLE, scan_enable);
    WR8(OP_WR_SCAN_ENABLE, scan_enable);
    RD8(OP_RD_AUTH_ENABLE, auth_enable);
    WR8(OP_WR_AUTH_ENABLE, auth_enable);
    RD8(OP_RD_INQUIRY_MODE, inquiry_mode);
    WR8(OP_WR_INQUIRY_MODE, inquiry_mode);
    RD8(OP_RD_INQ_SCAN_TYPE, inq_scan_type);
    WR8(OP_WR_INQ_SCAN_TYPE, inq_scan_type);
    RD8(OP_RD_PAGE_SCAN_TYPE, page_scan_type);
    WR8(OP_WR_PAGE_SCAN_TYPE, page_scan_type);
    RD8(OP_RD_SSP_MODE, ssp_mode);
    WR8(OP_WR_SSP_MODE, ssp_mode);
#undef RD16
#undef WR16
#undef RD8
#undef WR8

    case OP_RD_PAGE_SCAN_ACT:
    case OP_RD_INQ_SCAN_ACT:
        stw_le_p(rp + 1, 0x0800);           /* interval 1.28 s */
        stw_le_p(rp + 3, 0x0012);           /* window 11.25 ms */
        rlen = 5;
        break;
    case OP_RD_STORED_LINK_KEY:
        rlen = 5;               /* room for no keys, none stored */
        break;
    case OP_DEL_STORED_LINK_KEY:
        rlen = 3;               /* none deleted */
        break;
    case OP_RD_NUM_IAC:
        rp[1] = 1;
        rlen = 2;
        break;
    case OP_RD_IAC_LAP:
        rp[1] = 1;
        rp[2] = 0x33;           /* the general inquiry access code */
        rp[3] = 0x8b;
        rp[4] = 0x9e;
        rlen = 5;
        break;
    case OP_RD_INQ_TX_POWER:
    case OP_LE_RD_ADV_TX_POWER:
        rp[1] = 4;              /* dBm */
        rlen = 2;
        break;

    case OP_LE_RD_BUFFER_SIZE:
        stw_le_p(rp + 1, BCM4345_LE_MTU);
        rp[3] = BCM4345_LE_PACKETS;
        rlen = 4;
        break;
    case OP_LE_RD_LOCAL_FEAT:
        rp[1] = 0x01;           /* LE encryption */
        rlen = 9;
        break;
    case OP_LE_RD_STATES:
        stq_le_p(rp + 1, 0x000003ffffffffffULL);
        rlen = 9;
        break;
    case OP_LE_RD_WL_SIZE:
        rp[1] = BCM4345_WHITE_LIST_SIZE;
        rlen = 2;
        break;
    case OP_LE_RAND:
        qemu_guest_getrandom_nofail(rp + 1, 8);
        rlen = 9;
        break;

    /* Broadcom's own */
    case OP_BCM_WRITE_BD_ADDR:
        if (len < 6) {
            rp[0] = ST_INVALID_PARAMS;
            break;
        }
        memcpy(s->bdaddr, p, 6);
        break;
    case OP_BCM_UPDATE_BAUDRATE:
        /* Two bytes that are zero, then the rate. Answered at the old one */
        if (len < 6 || !ldl_le_p(p + 2)) {
            rp[0] = ST_INVALID_PARAMS;
            break;
        }
        s->baud = ldl_le_p(p + 2);
        s->baud_warned = false;
        trace_bcm4345_bt_baud(s->baud);
        break;
    case OP_BCM_RD_SCO_PCM_INT:
        memcpy(rp + 1, s->pcm_int, 5);
        rlen = 6;
        break;
    case OP_BCM_WR_SCO_PCM_INT:
        if (len >= 5) {
            memcpy(s->pcm_int, p, 5);
        }
        break;
    case OP_BCM_DOWNLOAD_MINIDRV:
        s->downloading = true;
        s->ram_bytes = 0;
        break;
    case OP_BCM_WRITE_RAM:
        /* A 4 byte address, then the bytes for it */
        if (!s->downloading || len < 4) {
            rp[0] = ST_DISALLOWED;
            break;
        }
        s->ram_bytes += len - 4;
        break;
    case OP_BCM_LAUNCH_RAM:
        if (!s->downloading) {
            rp[0] = ST_DISALLOWED;
            break;
        }
        /* The downloaded firmware starts, back at the ROM's baud rate */
        s->downloading = false;
        s->patched = s->ram_bytes > 0;
        s->baud = BCM4345_ROM_BAUD;
        s->baud_warned = false;
        bcm4345_bt_default_name(s);
        trace_bcm4345_bt_launch(s->ram_bytes);
        break;
    case OP_BCM_RD_VERBOSE_CFG:
        rp[1] = BCM4345_CHIP_ID;
        stw_le_p(rp + 5, s->patched ? BCM4345_PATCHED_BUILD : 0);
        rlen = 7;
        break;
    case OP_BCM_RD_CTRL_FEATURES:
        rp[1] = 0x2f;
        rlen = 9;
        break;

    default:
        /* Known, and all there is to it is saying so */
        break;
    }
    bcm4345_bt_complete(s, opcode, rp, rlen);
}

/* The length of the H4 packet in @s->in once its header is there, else 0 */
static uint32_t bcm4345_bt_packet_len(Bcm4345BtChardev *s)
{
    switch (s->in[0]) {
    case H4_COMMAND:
    case H4_SCO:
        return s->in_len < 4 ? 0 : 4 + s->in[3];
    case H4_ACL:
    case H4_ISO:
        return s->in_len < 5 ? 0 : 5 + lduw_le_p(s->in + 3);
    default:
        g_assert_not_reached();
    }
}

static void bcm4345_bt_receive(Bcm4345BtChardev *s, uint8_t byte)
{
    uint32_t len;

    if (s->in_skip) {
        s->in_skip--;
        return;
    }
    if (!s->in_len && (byte < H4_COMMAND || byte > H4_ISO ||
                       byte == H4_EVENT)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4345-bt: 0x%02x does not start "
                      "an H4 packet\n", byte);
        return;
    }
    s->in[s->in_len++] = byte;
    len = bcm4345_bt_packet_len(s);
    if (!len) {
        return;
    }
    if (len > sizeof(s->in)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4345-bt: a packet of %u bytes is "
                      "more than the controller takes\n", len);
        s->in_skip = len - s->in_len;
        s->in_len = 0;
        return;
    }
    if (s->in_len < len) {
        return;
    }
    s->in_len = 0;
    if (s->in[0] == H4_COMMAND) {
        bcm4345_bt_command(s, lduw_le_p(s->in + 1), s->in + 4, len - 4);
    } else {
        /* Data for a connection: there are none */
        trace_bcm4345_bt_data(s->in[0], len);
    }
}

static bool bcm4345_bt_baud_matches(Bcm4345BtChardev *s)
{
    /* A UART copes with a few percent */
    return !s->uart_baud ||
           (uint64_t)abs((int)s->uart_baud - (int)s->baud) * 100 <=
           (uint64_t)s->baud * 4;
}

static int bcm4345_bt_write(Chardev *chr, const uint8_t *buf, int len)
{
    Bcm4345BtChardev *s = CHARDEV_BCM4345_BT(chr);

    if (!s->powered) {
        trace_bcm4345_bt_unpowered(len);
        return len;
    }
    if (!bcm4345_bt_baud_matches(s)) {
        if (!s->baud_warned) {
            qemu_log_mask(LOG_GUEST_ERROR, "bcm4345-bt: the UART sends at "
                          "%u baud, the controller listens at %u\n",
                          s->uart_baud, s->baud);
            s->baud_warned = true;
        }
        s->in_len = 0;
        return len;
    }
    for (int i = 0; i < len; i++) {
        bcm4345_bt_receive(s, buf[i]);
    }
    return len;
}

static int bcm4345_bt_ioctl(Chardev *chr, int cmd, void *arg)
{
    Bcm4345BtChardev *s = CHARDEV_BCM4345_BT(chr);

    switch (cmd) {
    case CHR_IOCTL_SERIAL_SET_PARAMS:
        s->uart_baud = ((QEMUSerialSetParams *)arg)->speed;
        s->baud_warned = false;
        return 0;
    case CHR_IOCTL_SERIAL_SET_BREAK:
    case CHR_IOCTL_SERIAL_SET_TIOCM:
        return 0;
    case CHR_IOCTL_SERIAL_GET_TIOCM:
        /* The chip is always ready to be sent to */
        *(int *)arg = CHR_TIOCM_CTS | CHR_TIOCM_DSR | CHR_TIOCM_CAR;
        return 0;
    default:
        return -ENOTSUP;
    }
}

/* A machine reset: the chip is back to what BT_REG_ON resets to */
static void bcm4345_bt_reset(void *opaque)
{
    Bcm4345BtChardev *s = opaque;

    if (s->power_default) {
        bcm4345_bt_power_on(s);
    } else {
        bcm4345_bt_power_off(s);
    }
}

Chardev *bcm4345_bt_new(bool powered)
{
    Chardev *chr = qemu_chardev_new(NULL, TYPE_CHARDEV_BCM4345_BT, NULL, NULL,
                                    &error_abort);
    Bcm4345BtChardev *s = CHARDEV_BCM4345_BT(chr);

    s->power_default = powered;
    bcm4345_bt_reset(s);
    qemu_register_reset(bcm4345_bt_reset, s);
    return chr;
}

static void bcm4345_bt_init(Object *obj)
{
    Bcm4345BtChardev *s = CHARDEV_BCM4345_BT(obj);

    fifo8_create(&s->out, BT_OUT_SIZE);
    s->out_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bcm4345_bt_out_timer, s);
    s->inquiry_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                    bcm4345_bt_inquiry_done, s);
}

static void bcm4345_bt_finalize(Object *obj)
{
    Bcm4345BtChardev *s = CHARDEV_BCM4345_BT(obj);

    qemu_unregister_reset(bcm4345_bt_reset, s);
    timer_free(s->out_timer);
    timer_free(s->inquiry_timer);
    fifo8_destroy(&s->out);
}

static void bcm4345_bt_class_init(ObjectClass *oc, void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->internal = true;
    cc->chr_write = bcm4345_bt_write;
    cc->chr_ioctl = bcm4345_bt_ioctl;
    cc->chr_accept_input = bcm4345_bt_accept_input;
}

static const TypeInfo bcm4345_bt_type_info = {
    .name = TYPE_CHARDEV_BCM4345_BT,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(Bcm4345BtChardev),
    .instance_init = bcm4345_bt_init,
    .instance_finalize = bcm4345_bt_finalize,
    .class_init = bcm4345_bt_class_init,
};

static void bcm4345_bt_register_types(void)
{
    type_register_static(&bcm4345_bt_type_info);
}

type_init(bcm4345_bt_register_types)
