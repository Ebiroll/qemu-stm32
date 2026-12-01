/*
 * Experimental CYW43455 SDIO (Wi-Fi) endpoint for the Raspberry Pi models.
 *
 * From the qemu-pi5 fork (https://github.com/kmehltretter82/qemu-pi5, branch
 * wifi-local-review-20261020, hw/sd/sd.c), moved to a file of its own and
 * adapted to this QEMU's SD card interface. It is included by sd.c, as the
 * card state it derives from is private to that file.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Experimental CYW43455 SDIO endpoint.
 *
 * This is intentionally a local development model, not an assertion that a
 * complete or hardware-faithful CYW43455 is implemented.  In addition to the
 * three-function identity, it provides a synthetic BCM4345/9 chip-discovery
 * surface on functions one and two so that brcmfmac can reach firmware
 * startup.  Function three is enumeration-only, matching the unbound WLAN
 * interface observed on a Pi 400.  A bounded synthetic
 * SDPCM control responder is provided for host-driver experiments.  Ethernet
 * frames can move in both directions through a QEMU network backend.  An
 * optional one-shot association event raises guest carrier after netdev open,
 * and bounded escan support reports one synthetic access point.  Firmware
 * execution and radio behavior remain unimplemented.
 */
#define CYW43455_SDIO_NUM_FUNCS         3
#define CYW43455_SDIO_LEGACY_REG_BANKS  3
#define CYW43455_SDIO_ADDR_SPACE_SIZE   (1U << 17)
#define CYW43455_SDIO_OCR               0x00ff8000U
#define CYW43455_SDIO_RCA               1
#define CYW43455_SDIO_VENDOR_ID         0x02d0
#define CYW43455_SDIO_DEVICE_ID         0xa9a6
#define CYW43455_SDIO_FUNC_MASK         \
    (((1U << (CYW43455_SDIO_NUM_FUNCS + 1)) - 1) & ~1U)
#define CYW43455_SDIO_INT_MASK          \
    ((1U << (CYW43455_SDIO_NUM_FUNCS + 1)) - 1)

#define SDIO_CCCR_REV                   0x00
#define SDIO_CCCR_SD_REV                0x01
#define SDIO_CCCR_IO_ENABLE             0x02
#define SDIO_CCCR_IO_READY              0x03
#define SDIO_CCCR_INT_ENABLE            0x04
#define SDIO_CCCR_INT_PENDING           0x05
#define SDIO_CCCR_ABORT                 0x06
#define SDIO_CCCR_BUS_IF                0x07
#define SDIO_CCCR_CAPS                  0x08
#define SDIO_CCCR_CIS_PTR               0x09
#define SDIO_CCCR_POWER                 0x12
#define SDIO_CCCR_SPEED                 0x13

#define SDIO_FBR_SIZE                   0x100
#define SDIO_FBR_STD_IF                 0x00
#define SDIO_FBR_CIS_PTR                0x09
#define SDIO_FBR_BLOCK_SIZE             0x10

#define SDIO_CISTPL_MANFID              0x20
#define SDIO_CISTPL_FUNCID              0x21
#define SDIO_CISTPL_FUNCE               0x22
#define SDIO_CISTPL_END                 0xff

#define SDIO_R4_READY                   BIT(31)
#define SDIO_R4_NUM_FUNCS_SHIFT         28
#define SDIO_R5_FUNCTION_NUMBER         BIT(9)
#define SDIO_R5_OUT_OF_RANGE            BIT(8)

#define SDIO_CMD52_WRITE                BIT(31)
#define SDIO_CMD52_FUNC_SHIFT           28
#define SDIO_CMD52_RAW                  BIT(27)
#define SDIO_CMD52_ADDR_SHIFT           9

#define SDIO_CMD53_WRITE                BIT(31)
#define SDIO_CMD53_FUNC_SHIFT           28
#define SDIO_CMD53_BLOCK_MODE           BIT(27)
#define SDIO_CMD53_INCREMENT            BIT(26)
#define SDIO_CMD53_ADDR_SHIFT           9

#define CYW43455_CIS_COMMON             0x1000
#define CYW43455_CIS_FUNC1              0x1100
#define CYW43455_CIS_FUNC2              0x1200
#define CYW43455_CIS_FUNC3              0x1300

#define CYW43455_CHIPCLKCSR              0x1000e
#define CYW43455_FORCE_ALP               0x01
#define CYW43455_FORCE_HT                0x02
#define CYW43455_ALP_AVAIL_REQ           0x08
#define CYW43455_HT_AVAIL_REQ            0x10
#define CYW43455_CLKCSR_CONTROL_MASK      0x3f
#define CYW43455_ALP_AVAIL               0x40
#define CYW43455_HT_AVAIL                0x80

#define CYW43455_SBADDRLOW               0x1000a
#define CYW43455_SBADDRMID               0x1000b
#define CYW43455_SBADDRHIGH              0x1000c
#define CYW43455_SB_ACCESS_START         0x08000
#define CYW43455_SB_ACCESS_END           0x10000
#define CYW43455_SB_OFFSET_MASK          0x07fff

/* Observed on a physical Pi 400; the remaining discovery data is synthetic. */
#define CYW43455_CHIP_ID                 0x15294345
#define CYW43455_ENUM_BASE               0x18000000
#define CYW43455_EROM_POINTER            0x180000fc
#define CYW43455_EROM_BASE               0x18110000

#define CYW43455_DMP_COMPONENT           0x00000001
#define CYW43455_DMP_MASTER_PORT         0x00000003
#define CYW43455_DMP_ADDRESS             0x00000005
#define CYW43455_DMP_EOT                 0x0000000f
#define CYW43455_DMP_NUM_MWRAP           (1U << 14)
#define CYW43455_DMP_MWRAP               (3U << 6)

#define CYW43455_BCMA_IOCTL              0x0408
#define CYW43455_BCMA_RESET_CTL          0x0800
#define CYW43455_ARMCR4_CAP              0x0004
#define CYW43455_ARMCR4_BANKIDX          0x0040
#define CYW43455_ARMCR4_BANKINFO         0x0044
#define CYW43455_ARMCR4_BANK_COUNT       3
#define CYW43455_ARMCR4_RAM_BASE         0x00198000
#define CYW43455_ARMCR4_RAM_SIZE         (640 * KiB)

#define CYW43455_SDIO_CORE_INDEX         4
#define CYW43455_SDIO_INTSTATUS          0x0020
#define CYW43455_SDIO_HOSTINTMASK        0x0024
#define CYW43455_SDIO_TOSBMAILBOX        0x0040
#define CYW43455_SDIO_TOHOSTMAILBOX      0x0044
#define CYW43455_SDIO_TOSBMAILBOXDATA    0x0048
#define CYW43455_SDIO_TOHOSTMAILBOXDATA  0x004c
#define CYW43455_I_HMB_FRAME_IND         BIT(6)

#define CYW43455_SDPCM_HW_HEADER_LEN     4
#define CYW43455_SDPCM_HWEXT_LEN         8
#define CYW43455_SDPCM_HWEXT_LAST        BIT(24)
#define CYW43455_SDPCM_HWEXT_LENGTH_MASK 0x00ffffff
#define CYW43455_SDPCM_HEADER_LEN        12
#define CYW43455_SDPCM_CONTROL_CHANNEL   0
#define CYW43455_SDPCM_EVENT_CHANNEL     1
#define CYW43455_SDPCM_GLOM_CHANNEL      3
#define CYW43455_RX_GLOM_MAX             8
#define CYW43455_SDPCM_DATA_CHANNEL      2
#define CYW43455_BCDC_HEADER_LEN         16
#define CYW43455_BCDC_DATA_HEADER_LEN    4
#define CYW43455_BCDC_PROTO_VER          2
#define CYW43455_BCDC_DCMD_ERROR         BIT(0)
#define CYW43455_BCDC_DCMD_SET           BIT(1)
#define CYW43455_COUNTRY_BUF_SIZE        4
#define CYW43455_COUNTRY_DATA_SIZE       (3 * CYW43455_COUNTRY_BUF_SIZE)
#define CYW43455_BCME_BADARG             (-2)
#define CYW43455_BCME_BUSY               (-16)
#define CYW43455_BCME_UNSUPPORTED        (-23)
#define CYW43455_BCME_BADLEN             (-24)
#define CYW43455_BCME_NOTASSOCIATED      (-28)
#define CYW43455_C_GET_VERSION           1
#define CYW43455_C_UP                    2
#define CYW43455_C_DOWN                  3
#define CYW43455_C_SET_PROMISC           10
#define CYW43455_C_GET_INFRA             19
#define CYW43455_C_SET_INFRA             20
#define CYW43455_C_GET_SSID              25
#define CYW43455_C_SET_SSID              26
#define CYW43455_C_GET_REGULATORY        46
#define CYW43455_C_SET_REGULATORY        47
#define CYW43455_C_DISASSOC              52
#define CYW43455_C_GET_ROAM_TRIGGER      54
#define CYW43455_C_SET_ROAM_TRIGGER      55
#define CYW43455_C_GET_ROAM_DELTA        56
#define CYW43455_C_SET_ROAM_DELTA        57
#define CYW43455_C_GET_BCNPRD            75
#define CYW43455_C_SET_BCNPRD            76
#define CYW43455_C_GET_DTIMPRD           77
#define CYW43455_C_SET_DTIMPRD           78
#define CYW43455_C_GET_PM                 85
#define CYW43455_C_SET_PM                 86
#define CYW43455_C_GET_REVINFO           98
#define CYW43455_C_GET_AP                117
#define CYW43455_C_SET_AP                118
#define CYW43455_C_GET_PHY_NOISE         135
#define CYW43455_C_GET_BSS_INFO          136
#define CYW43455_C_GET_BANDLIST          140
#define CYW43455_C_GET_ASSOCLIST         159
#define CYW43455_C_GET_VAR               262
#define CYW43455_C_SET_VAR               263
#define CYW43455_D11AC_IOTYPE            2
#define CYW43455_WLC_BAND_AUTO           0
#define CYW43455_WLC_BAND_5G             1
#define CYW43455_WLC_BAND_2G             2
#define CYW43455_WLC_BAND_ALL            3
#define CYW43455_PM_OFF                   0
#define CYW43455_PM_MAX                   1
#define CYW43455_PM_FAST                  2
#define CYW43455_OBSS_COEX_AUTO          (-1)
#define CYW43455_OBSS_COEX_OFF             0
#define CYW43455_OBSS_COEX_ON              1
#define CYW43455_QTXPOWER_OVERRIDE        BIT(31)
#define CYW43455_QTXPOWER_MAX_QDBM        127
#define CYW43455_QTXPOWER_DEFAULT_QDBM    124
#define CYW43455_MFP_NONE                   0
#define CYW43455_MFP_CAPABLE                1
#define CYW43455_MFP_REQUIRED               2
#define CYW43455_PNO_VERSION                 2
#define CYW43455_PNO_MIN_PERIOD             10
#define CYW43455_PNO_MAX_PERIOD            508
#define CYW43455_PNO_PARAM_LEN              24
#define CYW43455_PNO_CONFIG_LEN            140
#define CYW43455_PNO_NET_PARAM_LEN          56
#define CYW43455_PNO_MACADDR_LEN             8
#define CYW43455_PNO_MACADDR_VERSION         1
#define CYW43455_PNO_MAC_FLAGS_MASK          3
#define CYW43455_PNO_GSCAN_VERSION           2
#define CYW43455_PNO_GSCAN_HEADER_LEN        10
#define CYW43455_PNO_GSCAN_BUCKET_LEN         8
#define CYW43455_PNO_MAX_BUCKETS              1
#define CYW43455_PNO_MAX_CHANNELS            64
#define CYW43455_PNO_MAX_NETWORKS            16
#define CYW43455_PNO_SSID_MAX_LEN            32
#define CYW43455_PNO_HIDDEN                 BIT(2)
#define CYW43455_CHANSPEC_2G_CH1_20MHZ   0x1001
#define CYW43455_CHANSPEC_2G_CH13_40MHZ  0x190b
#define CYW43455_CHANSPEC_5G_CH36_20MHZ  0xd024
#define CYW43455_CHANSPEC_CHANNEL_MASK   0x00ff
#define CYW43455_CHANSPEC_SIDEBAND_MASK  0x0700
#define CYW43455_CHANSPEC_SIDEBAND_LOWER 0x0000
#define CYW43455_CHANSPEC_SIDEBAND_UPPER 0x0100
#define CYW43455_CHANSPEC_BANDWIDTH_MASK 0x3800
#define CYW43455_CHANSPEC_BANDWIDTH_20   0x1000
#define CYW43455_CHANSPEC_BANDWIDTH_40   0x1800
#define CYW43455_CHANSPEC_BAND_MASK      0xc000
#define CYW43455_CHANSPEC_BAND_2G        0x0000
#define CYW43455_CHANSPEC_BAND_5G        0xc000
#define CYW43455_CHANNEL_2G_MIN           1
#define CYW43455_CHANNEL_2G_MAX           13
#define CYW43455_CHANNEL_5G_PROFILE       36
#define CYW43455_CHANNEL_40_CENTER_MIN    3
#define CYW43455_CHANNEL_40_CENTER_MAX    11
#define CYW43455_BW_CAP_20MHZ             BIT(0)
#define CYW43455_BW_CAP_40MHZ             BIT(1)
#define CYW43455_BW_CAP_2G                \
    (CYW43455_BW_CAP_20MHZ | CYW43455_BW_CAP_40MHZ)
#define CYW43455_BW_CAP_5G                CYW43455_BW_CAP_20MHZ
#define CYW43455_CHANSPEC_2G_20_COUNT     13
#define CYW43455_CHANSPEC_2G_40_COUNT     18
#define CYW43455_CHANSPEC_5G_20_COUNT     1
#define CYW43455_CHANSPEC_ALL_COUNT       \
    (CYW43455_CHANSPEC_2G_20_COUNT + CYW43455_CHANSPEC_2G_40_COUNT + \
     CYW43455_CHANSPEC_5G_20_COUNT)
#define CYW43455_CHANSPEC_LIST_LEN(_count) \
    (sizeof(uint32_t) * (1 + (_count)))
#define CYW43455_F2_FRAME_MAX            (16 * KiB)
/* Pi 400 7.84.17.1: 294 observed control replies advanced by 41. */
#define CYW43455_TX_CREDIT_WINDOW_DEFAULT 41
#define CYW43455_TX_CREDIT_WINDOW_MAX    64
#define CYW43455_MULTICAST_MAX           32
#define CYW43455_ARP_HOSTIP_MAX          8
#define CYW43455_ARP_OL_AGENT            BIT(0)
#define CYW43455_ND_HOSTIP_MAX           8
#define CYW43455_ICMP6_NEXT_HEADER       58
#define CYW43455_ICMP6_NS                135
#define CYW43455_ICMP6_NA                136
#define CYW43455_ND_PAYLOAD_LEN          32
#define CYW43455_STA_INFO_VERSION        4
#define CYW43455_STA_INFO_LEN            172
#define CYW43455_STA_INFO_FLAGS_OFFSET   8
#define CYW43455_STA_INFO_IDLE_OFFSET    12
#define CYW43455_STA_INFO_EA_OFFSET      16
#define CYW43455_STA_INFO_COUNT_OFFSET   24
#define CYW43455_STA_INFO_RATES_OFFSET   28
#define CYW43455_STA_INFO_IN_OFFSET      44
#define CYW43455_STA_INFO_TX_PKTS_OFFSET 52
#define CYW43455_STA_INFO_TX_FAIL_OFFSET 56
#define CYW43455_STA_INFO_RX_UCAST_OFFSET 60
#define CYW43455_STA_INFO_RX_MCAST_OFFSET 64
#define CYW43455_STA_INFO_TX_RATE_OFFSET 68
#define CYW43455_STA_INFO_RX_RATE_OFFSET 72
#define CYW43455_STA_INFO_TX_TOTAL_OFFSET 84
#define CYW43455_STA_INFO_RX_TOTAL_OFFSET 88
#define CYW43455_STA_INFO_TX_MCAST_OFFSET 92
#define CYW43455_STA_INFO_TX_BYTES_OFFSET 96
#define CYW43455_STA_INFO_RX_BYTES_OFFSET 104
#define CYW43455_STA_INFO_TX_UCAST_BYTES_OFFSET 112
#define CYW43455_STA_INFO_TX_MCAST_BYTES_OFFSET 120
#define CYW43455_STA_INFO_RX_UCAST_BYTES_OFFSET 128
#define CYW43455_STA_INFO_RX_MCAST_BYTES_OFFSET 136
#define CYW43455_STA_INFO_RSSI_OFFSET    144
#define CYW43455_STA_INFO_NF_OFFSET      148
#define CYW43455_STA_INFO_AID_OFFSET     152
#define CYW43455_STA_INFO_RX_LAST_RSSI_OFFSET 168
#define CYW43455_STA_WME                 BIT(1)
#define CYW43455_STA_AUTHE               BIT(3)
#define CYW43455_STA_ASSOC               BIT(4)
#define CYW43455_STA_AUTHO               BIT(5)
#define CYW43455_STA_SCBSTATS            BIT(14)
#define CYW43455_STA_FLAGS               \
    (CYW43455_STA_WME | CYW43455_STA_AUTHE | CYW43455_STA_ASSOC | \
     CYW43455_STA_AUTHO | CYW43455_STA_SCBSTATS)
#define CYW43455_BSS_INFO_VERSION        109
#define CYW43455_BSS_INFO_LEN            128
#define CYW43455_BSS_INFO_PREFIX_LEN     4
#define CYW43455_BSS_INFO_BSSID_OFFSET   8
#define CYW43455_BSS_INFO_BEACON_OFFSET  14
#define CYW43455_BSS_INFO_CAP_OFFSET     16
#define CYW43455_BSS_INFO_SSID_LEN_OFFSET 18
#define CYW43455_BSS_INFO_SSID_OFFSET    19
#define CYW43455_BSS_INFO_RATE_COUNT_OFFSET 52
#define CYW43455_BSS_INFO_RATES_OFFSET  56
#define CYW43455_BSS_INFO_CHANSPEC_OFFSET 72
#define CYW43455_BSS_INFO_DTIM_OFFSET    76
#define CYW43455_BSS_INFO_RSSI_OFFSET    78
#define CYW43455_BSS_INFO_NOISE_OFFSET   80
#define CYW43455_BSS_INFO_N_CAP_OFFSET   81
#define CYW43455_BSS_INFO_CTL_CH_OFFSET  88
#define CYW43455_BSS_INFO_IE_OFFSET      116
#define CYW43455_BSS_INFO_IE_LEN_OFFSET  120
#define CYW43455_BSS_INFO_SNR_OFFSET     124
#define CYW43455_BSS_BEACON_PERIOD       100
#define CYW43455_BSS_DTIM_PERIOD         1
#define CYW43455_BSS_SSID                "qemu-cyw43455"
#define CYW43455_WLAN_CAPABILITY_ESS     BIT(0)
#define CYW43455_WLAN_CAPABILITY_SHORT_PREAMBLE BIT(5)
#define CYW43455_WLAN_CAPABILITY_SHORT_SLOT_TIME BIT(10)
#define CYW43455_BSS_CAPABILITIES_2G     \
    (CYW43455_WLAN_CAPABILITY_ESS | \
     CYW43455_WLAN_CAPABILITY_SHORT_PREAMBLE | \
     CYW43455_WLAN_CAPABILITY_SHORT_SLOT_TIME)
#define CYW43455_BSS_CAPABILITIES_5G     CYW43455_WLAN_CAPABILITY_ESS
#define CYW43455_LINK_RATE_KBPS          72200
#define CYW43455_SIGNAL_DBM              (-28)
#define CYW43455_NOISE_DBM               (-95)
#define CYW43455_WLC_VERSION_STRUCT_VERSION 1
#define CYW43455_WLC_VERSION_LEN         16
#define CYW43455_EPI_VERSION_MAJOR       7
#define CYW43455_EPI_VERSION_MINOR       84
#define CYW43455_EPI_VERSION_RC          17
#define CYW43455_EPI_VERSION_INCREMENT   1
#define CYW43455_WLC_VERSION_MAJOR       7
#define CYW43455_WLC_VERSION_MINOR       84
#define CYW43455_BRCM_EVENT_HEADER_LEN   10
#define CYW43455_EVENT_MSG_LEN           48
#define CYW43455_EVENT_ETHERTYPE         0x886c
#define CYW43455_EVENT_VENDOR_LONG       0x8001
#define CYW43455_EVENT_USER_SUBTYPE      1
#define CYW43455_EVENT_MSG_VERSION       2
#define CYW43455_EVENT_MSG_LINK          BIT(0)
#define CYW43455_EVENT_SET_SSID          0
#define CYW43455_EVENT_ASSOC_IND         8
#define CYW43455_EVENT_DISASSOC_IND      12
#define CYW43455_EVENT_LINK              16
#define CYW43455_AP_EVENT_UP             BIT(0)
#define CYW43455_AP_EVENT_ASSOC          BIT(1)
#define CYW43455_AP_EVENT_DISASSOC       BIT(2)
#define CYW43455_AP_EVENT_DOWN           BIT(3)
#define CYW43455_AP_EVENT_MASK           0x0f
#define CYW43455_AP_JOIN_LEN             52
#define CYW43455_AP_SSID_MAX             32
#define CYW43455_EVENT_ESCAN_RESULT      69
#define CYW43455_EVENT_FIFO_CREDIT_MAP   74
#define CYW43455_EVENT_BCMC_CREDIT_SUPPORT 127
#define CYW43455_FWS_EVENT_MASK_MIN      16
#define CYW43455_FWS_EVENT_MASK_MAX      32
#define CYW43455_FWS_TLV_FLAGS           0x4f
#define CYW43455_FWS_TXSTATUS            4
#define CYW43455_FWS_PKTTAG              5
#define CYW43455_FWS_INTERFACE_OPEN      9
#define CYW43455_FWS_INTERFACE_CLOSE     10
#define CYW43455_FWS_FIFO_CREDITBACK     11
#define CYW43455_FWS_PENDING_TRAFFIC     12
#define CYW43455_FWS_FILLER              255
#define CYW43455_FWS_TAG_FLAGS           0x78000000U
#define CYW43455_FWS_TAG_FROM_HOST       BIT(27)
#define CYW43455_FWS_STATUS_TOSSED       (3U << 27)
#define CYW43455_EVENT_STATUS_SUCCESS    0
#define CYW43455_EVENT_STATUS_PARTIAL    8
#define CYW43455_LINK_EVENT_LEN          \
    (CYW43455_SDPCM_HEADER_LEN + CYW43455_BCDC_DATA_HEADER_LEN + \
     ETH_HLEN + CYW43455_BRCM_EVENT_HEADER_LEN + CYW43455_EVENT_MSG_LEN)
#define CYW43455_ESCAN_REQ_VERSION_V1    1
#define CYW43455_ESCAN_REQ_VERSION_V2    2
#define CYW43455_ESCAN_RESULT_VERSION    1
#define CYW43455_ESCAN_ACTION_START      1
#define CYW43455_ESCAN_HEADER_LEN        8
#define CYW43455_SCAN_PARAMS_V1_FIXED_LEN 64
#define CYW43455_SCAN_PARAMS_V2_FIXED_LEN 72
#define CYW43455_SCAN_PARAMS_V2_VERSION_OFFSET 0
#define CYW43455_SCAN_PARAMS_V2_LENGTH_OFFSET 2
#define CYW43455_SCAN_SSID_LEN           36
#define CYW43455_SCAN_SSID_MAX_LEN       32
#define CYW43455_SCAN_SSID_LEN_OFFSET    0
#define CYW43455_SCAN_SSID_OFFSET        4
#define CYW43455_SURVEY_RESULTS_MAX      512
#define CYW43455_ESCAN_RESULT_FIXED_LEN  12
#define CYW43455_BSS_INFO_2G_IE_BYTES    24
#define CYW43455_BSS_INFO_5G_IE_BYTES    25
#define CYW43455_BSS_INFO_IE_MAX_BYTES   CYW43455_BSS_INFO_5G_IE_BYTES
#define CYW43455_ESCAN_RESULT_MAX_LEN    \
    (CYW43455_ESCAN_RESULT_FIXED_LEN + CYW43455_BSS_INFO_LEN + \
     CYW43455_BSS_INFO_IE_MAX_BYTES)
#define CYW43455_ESCAN_EVENT_DELAY_MS_DEFAULT 10

enum {
    CYW43455_ESCAN_EVENT_NONE,
    CYW43455_ESCAN_EVENT_PARTIAL,
    CYW43455_ESCAN_EVENT_COMPLETE,
};

typedef struct CYW43455CoreInfo {
    uint16_t id;
    uint8_t revision;
    uint32_t base;
    uint32_t wrapper;
} CYW43455CoreInfo;

typedef struct CYW43455ScanLayout {
    uint32_t params_fixed_len;
    uint32_t ssid_offset;
    uint32_t bssid_offset;
    uint32_t bss_type_offset;
    uint32_t channel_num_offset;
} CYW43455ScanLayout;

typedef struct CYW43455FWSStatus {
    uint32_t tag;
    int64_t due_ms;
} CYW43455FWSStatus;

/* Common BCM4345 topology; verify revisions and descriptors on a Pi 400. */
static const CYW43455CoreInfo cyw43455_sdio_cores[] = {
    { 0x800, 51, 0x18000000, 0x18100000 }, /* ChipCommon */
    { 0x812, 54, 0x18001000, 0x18101000 }, /* D11 */
    { 0x83e, 9,  0x18002000, 0x18102000 }, /* ARM CR4 */
    { 0x83c, 14, 0x18003000, 0x18103000 }, /* PCIe Gen2 */
    { 0x829, 21, 0x18004000, 0x18104000 }, /* SDIO device */
};

static const uint8_t cyw43455_sdio_default_mac[ETH_ALEN] = {
    0x02, 0, 0, 0, 0, 1,
};

static const uint8_t cyw43455_sdio_peer_mac[ETH_ALEN] = {
    0x52, 0x55, 0x0a, 0x00, 0x02, 0x02,
};

OBJECT_DECLARE_SIMPLE_TYPE(CYW43455SDIOState, CYW43455_SDIO)

struct CYW43455SDIOState {
    SDState parent_obj;

    uint32_t hardware_profile;
    NICConf conf;
    NICState *nic;
    uint8_t current_mac[ETH_ALEN];
    /* Keep the version 1 migration layout for functions zero through two. */
    uint8_t regs[CYW43455_SDIO_LEGACY_REG_BANKS]
                [CYW43455_SDIO_ADDR_SPACE_SIZE];
    uint8_t f3_regs[CYW43455_SDIO_ADDR_SPACE_SIZE];
    uint32_t transfer_addr;
    uint32_t transfer_remaining;
    uint8_t transfer_func;
    bool transfer_write;
    bool transfer_increment;
    bool selected;
    uint32_t wrapper_ioctl[ARRAY_SIZE(cyw43455_sdio_cores)];
    uint32_t wrapper_reset[ARRAY_SIZE(cyw43455_sdio_cores)];
    uint32_t armcr4_bankidx;
    uint8_t armcr4_ram[CYW43455_ARMCR4_RAM_SIZE];
    uint32_t sdio_intstatus;
    uint32_t sdio_hostintmask;
    uint32_t sdio_tosbmailbox;
    uint32_t sdio_tohostmailbox;
    uint32_t sdio_tosbmailboxdata;
    uint32_t sdio_tohostmailboxdata;
    uint8_t f2_tx_frame[CYW43455_F2_FRAME_MAX];
    uint8_t f2_rx_frame[CYW43455_F2_FRAME_MAX];
    uint8_t f2_rx_pending_frame[CYW43455_F2_FRAME_MAX];
    uint32_t f2_tx_len;
    uint32_t f2_rx_len;
    uint32_t f2_rx_pos;
    uint32_t f2_rx_pending_len;
    uint8_t f2_rx_seq;
    QEMUTimer *rx_glom_timer;
    uint32_t rx_glom_delay_ms;
    uint8_t rx_glom_max_frames;
    uint16_t rx_glom_align;
    uint8_t rx_glom_count;
    uint16_t rx_glom_lengths[CYW43455_RX_GLOM_MAX];
    uint8_t rx_glom_frame[CYW43455_F2_FRAME_MAX];
    uint32_t rx_glom_len;
    bool rx_glom_ready;
    bool rx_glom_super_pending;
    QEMUTimer *tx_credit_timer;
    uint32_t tx_credit_delay_ms;
    uint8_t tx_credit_window;
    uint8_t tx_credit_seq;
    uint8_t tx_credit_limit;
    bool tx_credit_pending;
    bool tx_credit_update_pending;
    /* Unsaved private FWS state blocks migration until a cold reset. */
    bool fws_enabled;
    uint8_t fws_credit_budget;
    uint8_t fws_status_batch_max;
    uint32_t fws_startup_delay_ms;
    uint32_t fws_status_delay_ms;
    uint32_t fws_credit_delay_ms;
    QEMUTimer *fws_timer;
    Error *fws_migration_blocker;
    bool fws_negotiated;
    bool fws_map_sent;
    bool fws_bcmc_sent;
    bool fws_if_open;
    uint8_t fws_if_pending;
    bool fws_if_reopen_pending;
    uint8_t fws_event_mask[CYW43455_FWS_EVENT_MASK_MAX];
    uint8_t fws_ac_available;
    uint8_t fws_bcmc_available;
    uint8_t fws_credit_pending[CYW43455_FWS_FIFO_COUNT];
    bool fws_hanger_active[CYW43455_FWS_HANGER_SLOTS];
    CYW43455FWSStatus fws_status[CYW43455_FWS_STATUS_MAX];
    uint8_t fws_status_head;
    uint8_t fws_status_count;
    uint8_t fws_retiring_count;
    uint32_t fws_retiring_tags[CYW43455_FWS_STATUS_BATCH_MAX];
    int64_t fws_map_due_ms;
    int64_t fws_credit_due_ms;
    bool rx_data_enabled;
    bool auto_associate;
    bool explicit_association;
    bool association_requested;
    bool link_ssid_pending;
    bool link_event_pending;
    bool link_event_sent;
    bool link_event_up;
    bool firmware_connected;
    bool backend_link_events_armed;
    /* Private open, primary-BSS HLE; this does not execute radio firmware. */
    bool explicit_role;
    bool ap_mode;
    bool ap_started;
    bool ap_peer_associated;
    bool ap_channel_configured;
    bool ap_hidden;
    bool infra;
    bool regulatory;
    uint16_t ap_beacon_period;
    uint8_t ap_dtim_period;
    uint8_t ap_ssid_len;
    uint8_t ap_ssid[CYW43455_AP_SSID_MAX];
    uint8_t ap_events;
    QEMUTimer *escan_timer;
    uint32_t escan_event_delay_ms;
    uint8_t escan_event_phase;
    bool escan_event_ready;
    uint16_t escan_sync_id;
    uint32_t ap_chanspec;
    uint32_t chanspec;
    uint32_t survey_duration_ms;
    bool survey_active;
    uint8_t multicast[CYW43455_MULTICAST_MAX][ETH_ALEN];
    uint32_t multicast_count;
    uint8_t arp_hostip[CYW43455_ARP_HOSTIP_MAX][sizeof(uint32_t)];
    uint32_t arp_hostip_count;
    uint32_t arp_mode;
    uint8_t nd_hostip[CYW43455_ND_HOSTIP_MAX][16];
    uint32_t nd_hostip_count;
    uint32_t pm2_sleep_ret;
    uint32_t power_mode;
    uint8_t country_abbrev[CYW43455_COUNTRY_BUF_SIZE];
    uint32_t country_rev;
    uint8_t country_code[CYW43455_COUNTRY_BUF_SIZE];
    int32_t obss_coex;
    uint32_t qtxpower;
    uint32_t mfp_mode;
    uint16_t pfn_channels[CYW43455_PNO_MAX_CHANNELS];
    uint8_t pfn_ssid_len[CYW43455_PNO_MAX_NETWORKS];
    uint8_t pfn_ssids[CYW43455_PNO_MAX_NETWORKS]
                     [CYW43455_PNO_SSID_MAX_LEN];
    uint32_t pfn_network_flags[CYW43455_PNO_MAX_NETWORKS];
    uint8_t pfn_scan_mac[ETH_ALEN];
    uint32_t pfn_scan_freq;
    uint32_t pfn_channel_count;
    uint32_t pfn_network_count;
    uint8_t pfn_scan_mac_flags;
    uint8_t pfn_bucket_count;
    bool pfn_enabled;
    bool tdls_enabled;
    bool roam_off;
    uint32_t bcn_timeout;
    int32_t roam_trigger;
    int32_t roam_delta;
    int32_t roam_trigger_5g;
    int32_t roam_delta_5g;
    uint64_t tx_bytes;
    uint64_t rx_bytes;
    uint64_t tx_multicast_bytes;
    uint64_t rx_multicast_bytes;
    uint32_t tx_packets;
    uint32_t rx_packets;
    uint32_t tx_multicast_packets;
    uint32_t rx_multicast_packets;
    int64_t association_time_ms;
    bool arp_offload;
    bool nd_offload;
    bool allmulti;
    bool promiscuous;
};

static void cyw43455_sdio_emit_tx_credit_frame(CYW43455SDIOState *s);
static void cyw43455_sdio_emit_rx_glom(CYW43455SDIOState *s);
static void cyw43455_sdio_advance_rx(CYW43455SDIOState *s);

/* Identification is calibrated here, not proprietary firmware execution. */
static uint16_t cyw43455_sdio_device_id(CYW43455SDIOState *s)
{
    return s->hardware_profile == CYW43455_SDIO_PROFILE_PI5 ?
           0x4345 : CYW43455_SDIO_DEVICE_ID;
}

static uint8_t cyw43455_sdio_chip_revision(CYW43455SDIOState *s)
{
    return s->hardware_profile == CYW43455_SDIO_PROFILE_PI5 ? 6 : 9;
}

static bool cyw43455_sdio_link_available(CYW43455SDIOState *s)
{
    if (s->ap_mode) {
        return s->ap_started && s->rx_data_enabled &&
               s->ap_peer_associated &&
               !qemu_get_queue(s->nic)->link_down;
    }
    return !(s->explicit_association || s->explicit_role) ||
           (s->firmware_connected &&
            !(s->link_event_pending && !s->link_event_up) &&
            !qemu_get_queue(s->nic)->link_down);
}

static SDBus *cyw43455_sdio_bus(CYW43455SDIOState *s)
{
    BusState *bus = qdev_get_parent_bus(DEVICE(s));

    return bus ? SD_BUS(bus) : NULL;
}

static uint8_t *cyw43455_sdio_func_regs(CYW43455SDIOState *s,
                                        unsigned int function)
{
    return function == 3 ? s->f3_regs : s->regs[function];
}

static bool cyw43455_sdio_card_irq_level(CYW43455SDIOState *s)
{
    uint8_t enabled = s->regs[0][SDIO_CCCR_INT_ENABLE];
    uint8_t pending = s->regs[0][SDIO_CCCR_INT_PENDING];

    return (enabled & BIT(0)) && (enabled & pending & ~BIT(0));
}

static void cyw43455_sdio_update_irq(CYW43455SDIOState *s)
{
    SDBus *bus;
    bool pending;

    pending = s->sdio_intstatus & s->sdio_hostintmask;
    s->regs[0][SDIO_CCCR_INT_PENDING] = pending ? BIT(1) : 0;

    bus = cyw43455_sdio_bus(s);
    if (bus) {
        sdbus_set_card_irq(bus, cyw43455_sdio_card_irq_level(s));
    }
}

static bool cyw43455_sdio_rx_ready(CYW43455SDIOState *s)
{
    return s->nic &&
           cyw43455_sdio_link_available(s) &&
           s->rx_data_enabled &&
           (s->regs[0][SDIO_CCCR_IO_ENABLE] & BIT(2)) &&
           !s->f2_rx_len &&
           !s->f2_rx_pending_len &&
           !s->link_event_pending &&
           !s->ap_events &&
           !s->escan_event_phase &&
           !s->rx_glom_ready && !s->rx_glom_super_pending &&
           !(s->sdio_intstatus & CYW43455_I_HMB_FRAME_IND);
}

static void cyw43455_sdio_flush_queued_packets(CYW43455SDIOState *s)
{
    if (cyw43455_sdio_rx_ready(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static bool cyw43455_sdio_chanspec_info(uint32_t chanspec,
                                        uint8_t *control_channel,
                                        uint8_t *bandwidth_mhz)
{
    uint32_t center_channel = chanspec & CYW43455_CHANSPEC_CHANNEL_MASK;
    uint32_t sideband = chanspec & CYW43455_CHANSPEC_SIDEBAND_MASK;
    uint32_t bandwidth = chanspec & CYW43455_CHANSPEC_BANDWIDTH_MASK;
    uint32_t band = chanspec & CYW43455_CHANSPEC_BAND_MASK;
    int control;

    if (chanspec & ~(CYW43455_CHANSPEC_CHANNEL_MASK |
                     CYW43455_CHANSPEC_SIDEBAND_MASK |
                     CYW43455_CHANSPEC_BANDWIDTH_MASK |
                     CYW43455_CHANSPEC_BAND_MASK)) {
        return false;
    }
    if (band == CYW43455_CHANSPEC_BAND_5G) {
        if (bandwidth != CYW43455_CHANSPEC_BANDWIDTH_20 ||
            sideband != CYW43455_CHANSPEC_SIDEBAND_LOWER ||
            center_channel != CYW43455_CHANNEL_5G_PROFILE) {
            return false;
        }
        *control_channel = center_channel;
        *bandwidth_mhz = 20;
        return true;
    }
    if (band != CYW43455_CHANSPEC_BAND_2G) {
        return false;
    }

    switch (bandwidth) {
    case CYW43455_CHANSPEC_BANDWIDTH_20:
        if (sideband != CYW43455_CHANSPEC_SIDEBAND_LOWER ||
            center_channel < CYW43455_CHANNEL_2G_MIN ||
            center_channel > CYW43455_CHANNEL_2G_MAX) {
            return false;
        }
        control = center_channel;
        *bandwidth_mhz = 20;
        break;
    case CYW43455_CHANSPEC_BANDWIDTH_40:
        if (center_channel < CYW43455_CHANNEL_40_CENTER_MIN ||
            center_channel > CYW43455_CHANNEL_40_CENTER_MAX ||
            (sideband != CYW43455_CHANSPEC_SIDEBAND_LOWER &&
             sideband != CYW43455_CHANSPEC_SIDEBAND_UPPER)) {
            return false;
        }
        control = center_channel +
                  (sideband == CYW43455_CHANSPEC_SIDEBAND_UPPER ? 2 : -2);
        *bandwidth_mhz = 40;
        break;
    default:
        return false;
    }

    if (control < CYW43455_CHANNEL_2G_MIN ||
        control > CYW43455_CHANNEL_2G_MAX) {
        return false;
    }
    *control_channel = control;
    return true;
}

static bool cyw43455_sdio_chanspec_is_5g(uint32_t chanspec)
{
    return (chanspec & CYW43455_CHANSPEC_BAND_MASK) ==
           CYW43455_CHANSPEC_BAND_5G;
}

static bool cyw43455_sdio_channel_supported(uint16_t channel)
{
    uint8_t bandwidth_mhz;
    uint8_t control_channel;

    return (channel >= CYW43455_CHANNEL_2G_MIN &&
            channel <= CYW43455_CHANNEL_2G_MAX) ||
           channel == CYW43455_CHANNEL_5G_PROFILE ||
           cyw43455_sdio_chanspec_info(channel, &control_channel,
                                       &bandwidth_mhz);
}

static uint32_t cyw43455_sdio_bss_ie_len(CYW43455SDIOState *s)
{
    return cyw43455_sdio_chanspec_is_5g(s->ap_chanspec) ?
           CYW43455_BSS_INFO_5G_IE_BYTES :
           CYW43455_BSS_INFO_2G_IE_BYTES;
}

static uint32_t cyw43455_sdio_bss_info_len(CYW43455SDIOState *s,
                                            bool include_ies)
{
    return CYW43455_BSS_INFO_LEN +
           (include_ies ? cyw43455_sdio_bss_ie_len(s) : 0);
}

static uint32_t cyw43455_sdio_ap_ies(CYW43455SDIOState *s, uint8_t *output,
                                     bool ds_parameter)
{
    uint8_t *ie = output;

    *ie++ = 0; /* SSID, including embedded zero bytes by its explicit length. */
    *ie++ = s->ap_ssid_len;
    memcpy(ie, s->ap_ssid, s->ap_ssid_len);
    ie += s->ap_ssid_len;
    *ie++ = 1; /* Basic OFDM 6, 12 and 24 Mbit/s; no synthetic HT rate IE. */
    *ie++ = 3;
    memcpy(ie, "\x8c\x98\xb0", 3);
    ie += 3;
    if (ds_parameter) {
        *ie++ = 3;
        *ie++ = 1;
        *ie++ = s->chanspec & CYW43455_CHANSPEC_CHANNEL_MASK;
    }
    return ie - output;
}

static uint32_t cyw43455_sdio_ap_ie_len(CYW43455SDIOState *s)
{
    return s->ap_ssid_len + 7 +
           (cyw43455_sdio_chanspec_is_5g(s->chanspec) ? 0 : 3);
}

static void cyw43455_sdio_fill_bss_info(CYW43455SDIOState *s,
                                        uint8_t *bss, uint32_t length,
                                        bool include_ies, bool local_ap)
{
    static const uint8_t rates_2g[] = { 0x82, 0x84, 0x8b, 0x96 };
    static const uint8_t rates_5g[] = {
        0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c,
    };
    static const uint8_t rates_ap[] = { 0x8c, 0x98, 0xb0 };
    const size_t ssid_len = local_ap ? s->ap_ssid_len :
                                      strlen(CYW43455_BSS_SSID);
    const uint8_t *ssid = local_ap ? s->ap_ssid :
                                    (const uint8_t *)CYW43455_BSS_SSID;
    uint32_t chanspec = local_ap ? s->chanspec : s->ap_chanspec;
    const uint8_t *rates;
    size_t rate_count;
    uint16_t capabilities;
    uint8_t bandwidth_mhz;
    uint8_t control_channel;
    bool is_5g = cyw43455_sdio_chanspec_is_5g(chanspec);
    uint32_t ie_len = local_ap ? cyw43455_sdio_ap_ie_len(s) :
                                cyw43455_sdio_bss_ie_len(s);

    assert(length >= CYW43455_BSS_INFO_LEN);
    assert(!include_ies || length >= CYW43455_BSS_INFO_LEN + ie_len);
    assert(cyw43455_sdio_chanspec_info(chanspec, &control_channel,
                                      &bandwidth_mhz));
    if (local_ap) {
        rates = rates_ap;
        rate_count = ARRAY_SIZE(rates_ap);
        capabilities = is_5g ? CYW43455_BSS_CAPABILITIES_5G :
                               CYW43455_BSS_CAPABILITIES_2G;
    } else if (is_5g) {
        rates = rates_5g;
        rate_count = ARRAY_SIZE(rates_5g);
        capabilities = CYW43455_BSS_CAPABILITIES_5G;
    } else {
        rates = rates_2g;
        rate_count = ARRAY_SIZE(rates_2g);
        capabilities = CYW43455_BSS_CAPABILITIES_2G;
    }
    memset(bss, 0, length);
    stl_le_p(bss, CYW43455_BSS_INFO_VERSION);
    stl_le_p(bss + 4, length);
    memcpy(bss + CYW43455_BSS_INFO_BSSID_OFFSET,
           local_ap ? s->current_mac : cyw43455_sdio_peer_mac, ETH_ALEN);
    stw_le_p(bss + CYW43455_BSS_INFO_BEACON_OFFSET,
             local_ap ? s->ap_beacon_period : CYW43455_BSS_BEACON_PERIOD);
    stw_le_p(bss + CYW43455_BSS_INFO_CAP_OFFSET,
             capabilities);
    bss[CYW43455_BSS_INFO_SSID_LEN_OFFSET] = ssid_len;
    memcpy(bss + CYW43455_BSS_INFO_SSID_OFFSET,
           ssid, ssid_len);
    stl_le_p(bss + CYW43455_BSS_INFO_RATE_COUNT_OFFSET, rate_count);
    memcpy(bss + CYW43455_BSS_INFO_RATES_OFFSET, rates, rate_count);
    stw_le_p(bss + CYW43455_BSS_INFO_CHANSPEC_OFFSET,
             chanspec);
    bss[CYW43455_BSS_INFO_DTIM_OFFSET] = local_ap ? s->ap_dtim_period :
                                                 CYW43455_BSS_DTIM_PERIOD;
    stw_le_p(bss + CYW43455_BSS_INFO_RSSI_OFFSET,
             (uint16_t)CYW43455_SIGNAL_DBM);
    bss[CYW43455_BSS_INFO_NOISE_OFFSET] = CYW43455_NOISE_DBM;
    bss[CYW43455_BSS_INFO_N_CAP_OFFSET] = !local_ap;
    bss[CYW43455_BSS_INFO_CTL_CH_OFFSET] = control_channel;
    stw_le_p(bss + CYW43455_BSS_INFO_IE_OFFSET,
             CYW43455_BSS_INFO_LEN);
    stl_le_p(bss + CYW43455_BSS_INFO_IE_LEN_OFFSET,
             include_ies ? ie_len : 0);
    stw_le_p(bss + CYW43455_BSS_INFO_SNR_OFFSET,
             CYW43455_SIGNAL_DBM - CYW43455_NOISE_DBM);

    if (include_ies) {
        uint8_t *ie = bss + CYW43455_BSS_INFO_LEN;

        if (local_ap) {
            cyw43455_sdio_ap_ies(s, ie,
                                !(chanspec & CYW43455_CHANSPEC_BAND_MASK));
            return;
        }
        *ie++ = 0; /* SSID */
        *ie++ = ssid_len;
        memcpy(ie, CYW43455_BSS_SSID, ssid_len);
        ie += ssid_len;
        *ie++ = 1; /* supported rates */
        *ie++ = rate_count;
        memcpy(ie, rates, rate_count);
        ie += rate_count;
        if (!is_5g) {
            *ie++ = 3; /* DS parameter set */
            *ie++ = 1;
            *ie++ = control_channel;
        }
        assert(ie == bss + length);
    }
}

static void cyw43455_sdio_emit_event_addr(CYW43455SDIOState *s,
                                     uint32_t event_type, uint32_t status,
                                     uint16_t flags, const uint8_t *data,
                                     uint32_t data_len, const uint8_t *address)
{
    uint8_t *frame = s->f2_rx_frame;
    uint8_t *bcdc = frame + CYW43455_SDPCM_HEADER_LEN;
    uint8_t *ethernet = bcdc + CYW43455_BCDC_DATA_HEADER_LEN;
    uint8_t *brcm = ethernet + ETH_HLEN;
    uint8_t *event = brcm + CYW43455_BRCM_EVENT_HEADER_LEN;
    size_t frame_len = CYW43455_LINK_EVENT_LEN + data_len;
    size_t stored_len = QEMU_ALIGN_UP(frame_len, sizeof(uint32_t));

    assert(frame_len <= sizeof(s->f2_rx_frame));
    assert(!s->f2_rx_len);
    assert(!(s->sdio_intstatus & CYW43455_I_HMB_FRAME_IND));

    memset(frame, 0, stored_len);
    stw_le_p(frame, frame_len);
    stw_le_p(frame + 2, (uint16_t)~frame_len);
    frame[4] = s->f2_rx_seq++;
    frame[5] = CYW43455_SDPCM_EVENT_CHANNEL;
    frame[7] = CYW43455_SDPCM_HEADER_LEN;
    frame[9] = s->tx_credit_limit;
    s->tx_credit_update_pending = false;

    bcdc[0] = CYW43455_BCDC_PROTO_VER << 4;
    memcpy(ethernet, s->current_mac, ETH_ALEN);
    memcpy(ethernet + ETH_ALEN, cyw43455_sdio_peer_mac, ETH_ALEN);
    stw_be_p(ethernet + 2 * ETH_ALEN, CYW43455_EVENT_ETHERTYPE);

    stw_be_p(brcm, CYW43455_EVENT_VENDOR_LONG);
    stw_be_p(brcm + 2, CYW43455_EVENT_MSG_LEN + data_len);
    memcpy(brcm + 5, "\x00\x10\x18", 3);
    stw_be_p(brcm + 8, CYW43455_EVENT_USER_SUBTYPE);

    stw_be_p(event, CYW43455_EVENT_MSG_VERSION);
    stw_be_p(event + 2, flags);
    stl_be_p(event + 4, event_type);
    stl_be_p(event + 8, status);
    stl_be_p(event + 20, data_len);
    memcpy(event + 24, address, ETH_ALEN);
    memcpy(event + 30, "wlan0", sizeof("wlan0"));
    if (data_len) {
        memcpy(event + CYW43455_EVENT_MSG_LEN, data, data_len);
    }

    s->f2_rx_len = stored_len;
    s->f2_rx_pos = 0;
    s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
    cyw43455_sdio_update_irq(s);
}

static void cyw43455_sdio_emit_event(CYW43455SDIOState *s,
                                     uint32_t event_type, uint32_t status,
                                     uint16_t flags, const uint8_t *data,
                                     uint32_t data_len)
{
    cyw43455_sdio_emit_event_addr(s, event_type, status, flags, data, data_len,
                                 cyw43455_sdio_peer_mac);
}

static bool cyw43455_sdio_fws_event_enabled(CYW43455SDIOState *s,
                                            unsigned int event)
{
    return s->fws_event_mask[event / 8] & BIT(event % 8);
}

static bool cyw43455_sdio_fws_events_enabled(CYW43455SDIOState *s)
{
    return cyw43455_sdio_fws_event_enabled(s,
               CYW43455_EVENT_FIFO_CREDIT_MAP) &&
           cyw43455_sdio_fws_event_enabled(s,
               CYW43455_EVENT_BCMC_CREDIT_SUPPORT);
}

static bool cyw43455_sdio_fws_credits_pending(CYW43455SDIOState *s)
{
    unsigned int i;

    for (i = 0; i < CYW43455_FWS_FIFO_COUNT; i++) {
        if (s->fws_credit_pending[i]) {
            return true;
        }
    }
    return false;
}

static bool cyw43455_sdio_fws_block_migration(CYW43455SDIOState *s)
{
    Error *local_err = NULL;

    if (s->fws_migration_blocker) {
        return true;
    }
    error_setg(&s->fws_migration_blocker,
               "Private CYW43455 FWS state is not migratable");
    if (migrate_add_blocker(&s->fws_migration_blocker, &local_err) < 0) {
        error_free(local_err);
        return false;
    }
    return true;
}

static void cyw43455_sdio_fws_schedule(CYW43455SDIOState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    int64_t due = INT64_MAX;

    timer_del(s->fws_timer);
    if (!s->fws_negotiated) {
        return;
    }
    if (!s->fws_map_sent && cyw43455_sdio_fws_events_enabled(s)) {
        due = s->fws_map_due_ms;
    }
    if (s->fws_status_count) {
        CYW43455FWSStatus *status = &s->fws_status[s->fws_status_head];
        unsigned int fifo = extract32(status->tag, 24, 3);

        if (s->fws_credit_pending[fifo] < CYW43455_FWS_CREDIT_MAX) {
            due = MIN(due, status->due_ms);
        }
    }
    if (cyw43455_sdio_fws_credits_pending(s)) {
        due = MIN(due, s->fws_credit_due_ms);
    }
    /* A due notification blocked by RX ownership waits for advance_rx. */
    if (due != INT64_MAX && due > now) {
        timer_mod(s->fws_timer, due);
    }
}

static void cyw43455_sdio_fws_timeout(void *opaque)
{
    CYW43455SDIOState *s = opaque;

    cyw43455_sdio_advance_rx(s);
    cyw43455_sdio_fws_schedule(s);
}

static void cyw43455_sdio_fws_signal_block(CYW43455SDIOState *s,
                                          const uint8_t *tlvs,
                                          unsigned int length)
{
    uint8_t *frame = s->f2_rx_frame;
    uint8_t *bcdc = frame + CYW43455_SDPCM_HEADER_LEN;
    uint8_t *signal = bcdc + CYW43455_BCDC_DATA_HEADER_LEN;
    unsigned int signal_len = QEMU_ALIGN_UP(length, 4);
    unsigned int frame_len = CYW43455_SDPCM_HEADER_LEN +
                             CYW43455_BCDC_DATA_HEADER_LEN + signal_len;

    assert(length && length <= 6 * CYW43455_FWS_STATUS_BATCH_MAX);
    assert(!s->f2_rx_len);
    assert(!(s->sdio_intstatus & CYW43455_I_HMB_FRAME_IND));
    memset(frame, 0, frame_len);
    stw_le_p(frame, frame_len);
    stw_le_p(frame + 2, (uint16_t)~frame_len);
    frame[4] = s->f2_rx_seq++;
    frame[5] = CYW43455_SDPCM_DATA_CHANNEL;
    frame[7] = CYW43455_SDPCM_HEADER_LEN;
    frame[9] = s->tx_credit_limit;
    s->tx_credit_update_pending = false;
    bcdc[0] = CYW43455_BCDC_PROTO_VER << 4;
    bcdc[3] = signal_len / 4;
    memset(signal, CYW43455_FWS_FILLER, signal_len);
    memcpy(signal, tlvs, length);
    s->f2_rx_len = frame_len;
    s->f2_rx_pos = 0;
    s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
    cyw43455_sdio_update_irq(s);
}

static void cyw43455_sdio_fws_signal(CYW43455SDIOState *s, uint8_t type,
                                    const uint8_t *data, uint8_t length)
{
    uint8_t tlv[2 + CYW43455_FWS_FIFO_COUNT];

    assert(length <= CYW43455_FWS_FIFO_COUNT);
    tlv[0] = type;
    tlv[1] = length;
    memcpy(tlv + 2, data, length);
    cyw43455_sdio_fws_signal_block(s, tlv, length + 2);
}

static void cyw43455_sdio_fws_status_read(CYW43455SDIOState *s)
{
    unsigned int count = s->fws_retiring_count;

    if (!count) {
        return;
    }
    /* The caller invokes this only after the ENTIRE FIFO frame was read. */
    if (!cyw43455_sdio_fws_credits_pending(s)) {
        s->fws_credit_due_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                               s->fws_credit_delay_ms;
    }
    for (unsigned int i = 0; i < count; i++) {
        uint32_t tag = s->fws_retiring_tags[i];
        unsigned int fifo = extract32(tag, 24, 3);
        unsigned int hslot = extract32(tag, 8, 16);
        uint8_t *available = fifo == 4 ? &s->fws_bcmc_available :
                                       &s->fws_ac_available;

        /* All selected tags and per-FIFO credit slots were reserved at emit. */
        assert(s->fws_hanger_active[hslot]);
        assert(*available < s->fws_credit_budget * (fifo == 4 ? 1 : 4));
        assert(s->fws_credit_pending[fifo] < CYW43455_FWS_CREDIT_MAX);
        s->fws_hanger_active[hslot] = false;
        (*available)++;
        s->fws_credit_pending[fifo]++;
        s->fws_retiring_tags[i] = 0;
        s->fws_retiring_count--;
        trace_cyw43455_sdio_fws_status(tag, s->fws_status_count +
                                          s->fws_retiring_count);
    }
    cyw43455_sdio_fws_schedule(s);
}

/* Called only after current RX, committed glom, and control reply ownership. */
static bool cyw43455_sdio_fws_emit(CYW43455SDIOState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    unsigned int i;

    if (!s->fws_negotiated) {
        return false;
    }
    if (!s->fws_map_sent) {
        uint8_t credits[CYW43455_FWS_FIFO_COUNT];

        if (!cyw43455_sdio_fws_events_enabled(s) ||
            now < s->fws_map_due_ms) {
            return false;
        }
        /*
         * This bounded slice requires both subscriptions. Linux activates
         * flow control on the map, but bypasses BCMC credits until event 127.
         * Publish support first, before the map can schedule tagged traffic.
         * This is our explicit HLE contract, not a measured RF ordering.
         */
        if (!s->fws_bcmc_sent) {
            s->fws_bcmc_sent = true;
            cyw43455_sdio_emit_event(s, CYW43455_EVENT_BCMC_CREDIT_SUPPORT,
                                     0, 0, NULL, 0);
            return true;
        }
        for (i = 0; i < CYW43455_FWS_FIFO_COUNT; i++) {
            credits[i] = i < 5 ? s->fws_credit_budget : 0;
        }
        s->fws_ac_available = 4 * s->fws_credit_budget;
        s->fws_bcmc_available = s->fws_credit_budget;
        s->fws_map_sent = true;
        cyw43455_sdio_emit_event(s, CYW43455_EVENT_FIFO_CREDIT_MAP, 0, 0,
                                 credits, CYW43455_FWS_FIFO_COUNT);
        trace_cyw43455_sdio_fws_map(s->fws_credit_budget);
        cyw43455_sdio_fws_schedule(s);
        return true;
    }
    if (s->fws_status_count) {
        uint8_t tlvs[6 * CYW43455_FWS_STATUS_BATCH_MAX];
        uint8_t reserved[CYW43455_FWS_FIFO_COUNT] = { };

        assert(!s->fws_retiring_count);
        /* No extra wait: take only the oldest already-due prefix. */
        while (s->fws_status_count &&
               s->fws_retiring_count < s->fws_status_batch_max) {
            CYW43455FWSStatus *status = &s->fws_status[s->fws_status_head];
            unsigned int fifo = extract32(status->tag, 24, 3);
            unsigned int offset = 6 * s->fws_retiring_count;

            /* Reserve ALL eventual returns, not merely the first TLV's. */
            if (now < status->due_ms ||
                s->fws_credit_pending[fifo] + reserved[fifo] >=
                CYW43455_FWS_CREDIT_MAX) {
                break;
            }
            tlvs[offset] = CYW43455_FWS_TXSTATUS;
            tlvs[offset + 1] = 4;
            stl_le_p(tlvs + offset + 2, status->tag);
            s->fws_retiring_tags[s->fws_retiring_count++] = status->tag;
            reserved[fifo]++;
            s->fws_status_head = (s->fws_status_head + 1) %
                                 CYW43455_FWS_STATUS_MAX;
            s->fws_status_count--;
        }
        if (s->fws_retiring_count) {
            cyw43455_sdio_fws_signal_block(s, tlvs,
                                           6 * s->fws_retiring_count);
            cyw43455_sdio_fws_schedule(s);
            return true;
        }
    }
    if (cyw43455_sdio_fws_credits_pending(s) &&
        now >= s->fws_credit_due_ms) {
        cyw43455_sdio_fws_signal(s, CYW43455_FWS_FIFO_CREDITBACK,
                                 s->fws_credit_pending,
                                 CYW43455_FWS_FIFO_COUNT);
        memset(s->fws_credit_pending, 0, sizeof(s->fws_credit_pending));
        s->fws_credit_due_ms = -1;
        trace_cyw43455_sdio_fws_creditback();
        cyw43455_sdio_fws_schedule(s);
        return true;
    }
    if (s->fws_if_pending) {
        uint8_t ifidx = 0;
        uint8_t transition = s->fws_if_pending;
        bool reopen = s->fws_if_reopen_pending;

        assert(!reopen || transition == CYW43455_FWS_INTERFACE_CLOSE);
        s->fws_if_open = transition == CYW43455_FWS_INTERFACE_OPEN;
        cyw43455_sdio_fws_signal(s, transition, &ifidx, 1);
        trace_cyw43455_sdio_fws_interface(s->fws_if_open);
        s->fws_if_pending = reopen ? CYW43455_FWS_INTERFACE_OPEN : 0;
        s->fws_if_reopen_pending = false;
        return true;
    }
    return false;
}

static void cyw43455_sdio_emit_ap_event(CYW43455SDIOState *s)
{
    uint8_t ies[CYW43455_AP_SSID_MAX + 7];
    const uint8_t *address = s->current_mac;
    const uint8_t *data = NULL;
    uint32_t length = 0;
    uint32_t type = CYW43455_EVENT_LINK;
    uint16_t flags = 0;
    uint8_t bit;

    if (s->ap_events & CYW43455_AP_EVENT_UP) {
        bit = CYW43455_AP_EVENT_UP;
        flags = CYW43455_EVENT_MSG_LINK;
    } else if (s->ap_events & CYW43455_AP_EVENT_DISASSOC) {
        bit = CYW43455_AP_EVENT_DISASSOC;
        type = CYW43455_EVENT_DISASSOC_IND;
        address = cyw43455_sdio_peer_mac;
    } else if (s->ap_events & CYW43455_AP_EVENT_ASSOC) {
        bit = CYW43455_AP_EVENT_ASSOC;
        type = CYW43455_EVENT_ASSOC_IND;
        address = cyw43455_sdio_peer_mac;
        data = ies;
        length = cyw43455_sdio_ap_ies(s, ies, false);
        s->ap_peer_associated = true;
        s->association_time_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    } else {
        assert(s->ap_events & CYW43455_AP_EVENT_DOWN);
        bit = CYW43455_AP_EVENT_DOWN;
    }
    s->ap_events &= ~bit;
    cyw43455_sdio_emit_event_addr(s, type, CYW43455_EVENT_STATUS_SUCCESS,
                                 flags, data, length, address);
    trace_cyw43455_sdio_ap_event(type, flags, length,
                                 s->ap_peer_associated, s->ap_events);
}

static void cyw43455_sdio_emit_link_event(CYW43455SDIOState *s)
{
    uint8_t sequence = s->f2_rx_seq;
    bool ssid = s->link_event_up &&
                (!(s->explicit_association || s->explicit_role) ||
                 s->link_ssid_pending);

    assert(s->link_event_pending);
    cyw43455_sdio_emit_event(s,
                             ssid ? CYW43455_EVENT_SET_SSID :
                                    CYW43455_EVENT_LINK,
                             CYW43455_EVENT_STATUS_SUCCESS,
                             s->link_event_up ? CYW43455_EVENT_MSG_LINK : 0,
                             NULL, 0);
    s->link_ssid_pending = (s->explicit_association || s->explicit_role) &&
                           s->link_event_up && !ssid;
    s->link_event_pending = s->link_ssid_pending;
    s->link_event_sent = s->link_event_up;
    if (s->link_event_up && !s->firmware_connected) {
        s->association_time_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    } else if (!s->link_event_up) {
        s->association_time_ms = -1;
    }
    s->firmware_connected = s->link_event_up;
    s->backend_link_events_armed |= s->link_event_up;
    trace_cyw43455_sdio_link_event(s->link_event_up, sequence,
                                   s->f2_rx_frame[9]);
}


static void cyw43455_sdio_schedule_escan_event(CYW43455SDIOState *s)
{
    bool partial = s->escan_event_phase == CYW43455_ESCAN_EVENT_PARTIAL;

    assert(s->escan_event_phase != CYW43455_ESCAN_EVENT_NONE);
    s->escan_event_ready = !s->escan_event_delay_ms;
    trace_cyw43455_sdio_escan_scheduled(s->escan_sync_id, partial,
                                        s->escan_event_delay_ms);
    if (!s->escan_event_ready) {
        timer_mod(s->escan_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  s->escan_event_delay_ms);
    }
}

static void cyw43455_sdio_escan_timeout(void *opaque)
{
    CYW43455SDIOState *s = opaque;

    if (s->escan_event_phase) {
        s->escan_event_ready = true;
        cyw43455_sdio_advance_rx(s);
    }
}

static void cyw43455_sdio_emit_escan_event(CYW43455SDIOState *s)
{
    uint8_t result[CYW43455_ESCAN_RESULT_MAX_LEN] = { };
    bool partial = s->escan_event_phase == CYW43455_ESCAN_EVENT_PARTIAL;
    uint32_t data_len = 0;
    uint32_t status = CYW43455_EVENT_STATUS_SUCCESS;

    assert(s->escan_event_phase != CYW43455_ESCAN_EVENT_NONE);
    assert(s->escan_event_ready);
    timer_del(s->escan_timer);
    s->escan_event_ready = false;
    if (partial) {
        uint32_t bss_len = cyw43455_sdio_bss_info_len(s, true);

        data_len = CYW43455_ESCAN_RESULT_FIXED_LEN + bss_len;
        status = CYW43455_EVENT_STATUS_PARTIAL;
        stl_le_p(result, data_len);
        stl_le_p(result + 4, CYW43455_ESCAN_RESULT_VERSION);
        stw_le_p(result + 8, s->escan_sync_id);
        stw_le_p(result + 10, 1);
        cyw43455_sdio_fill_bss_info(
            s, result + CYW43455_ESCAN_RESULT_FIXED_LEN,
            bss_len, true, false);
    }

    cyw43455_sdio_emit_event(s, CYW43455_EVENT_ESCAN_RESULT, status, 0,
                             result, data_len);
    trace_cyw43455_sdio_escan_event(s->escan_sync_id, status,
                                    partial, s->f2_rx_len);
    s->escan_event_phase = partial ? CYW43455_ESCAN_EVENT_COMPLETE :
                                     CYW43455_ESCAN_EVENT_NONE;
}

static void cyw43455_sdio_advance_rx(CYW43455SDIOState *s)
{
    if (s->f2_rx_len) {
        return;
    }

    /* A descriptor commits the following FIFO read to its superframe. */
    if (s->rx_glom_super_pending) {
        s->f2_rx_len = QEMU_ALIGN_UP(s->rx_glom_len, 512);
        memcpy(s->f2_rx_frame, s->rx_glom_frame, s->f2_rx_len);
        s->f2_rx_pos = 0;
        trace_cyw43455_sdio_rx_glom(s->rx_glom_count, s->rx_glom_len, false);
        s->rx_glom_super_pending = false;
        s->rx_glom_count = 0;
        s->rx_glom_len = 0;
        s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
        cyw43455_sdio_update_irq(s);
        return;
    }

    if (s->sdio_intstatus & CYW43455_I_HMB_FRAME_IND) {
        return;
    }

    if (s->f2_rx_pending_len) {
        memcpy(s->f2_rx_frame, s->f2_rx_pending_frame,
               s->f2_rx_pending_len);
        s->f2_rx_len = s->f2_rx_pending_len;
        s->f2_rx_pos = 0;
        s->f2_rx_pending_len = 0;
        s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
        trace_cyw43455_sdio_rx_promoted(s->f2_rx_len);
        cyw43455_sdio_update_irq(s);
        return;
    }

    if (cyw43455_sdio_fws_emit(s)) {
        return;
    }

    if (s->ap_events) {
        cyw43455_sdio_emit_ap_event(s);
        return;
    }

    if (s->link_event_pending) {
        cyw43455_sdio_emit_link_event(s);
        return;
    }

    if (s->escan_event_phase) {
        if (!s->escan_event_ready && !timer_pending(s->escan_timer)) {
            cyw43455_sdio_schedule_escan_event(s);
        }
        if (s->escan_event_ready) {
            cyw43455_sdio_emit_escan_event(s);
        }
        return;
    }

    if (s->tx_credit_update_pending) {
        cyw43455_sdio_emit_tx_credit_frame(s);
        return;
    }

    if (s->rx_glom_ready) {
        cyw43455_sdio_emit_rx_glom(s);
        return;
    }

    cyw43455_sdio_flush_queued_packets(s);
}

static void cyw43455_sdio_clear_intstatus(CYW43455SDIOState *s,
                                           uint32_t value)
{
    bool frame_cleared = value & s->sdio_intstatus &
                         CYW43455_I_HMB_FRAME_IND;

    if (frame_cleared) {
        trace_cyw43455_sdio_rx_ack(s->f2_rx_len, s->f2_rx_pos);
    }
    s->sdio_intstatus &= ~value;
    cyw43455_sdio_update_irq(s);
    if (frame_cleared) {
        cyw43455_sdio_advance_rx(s);
    }
}

static bool cyw43455_sdio_iovar_name(const uint8_t *payload,
                                     uint32_t payload_len,
                                     char *name, size_t name_size)
{
    const uint8_t *terminator;
    size_t name_len;

    terminator = memchr(payload, '\0', payload_len);
    if (!terminator) {
        return false;
    }

    name_len = terminator - payload;
    if (!name_len || name_len >= name_size) {
        return false;
    }

    memcpy(name, payload, name_len);
    name[name_len] = '\0';
    return true;
}

static void cyw43455_sdio_store_u32(uint8_t *output, uint32_t output_len,
                                    uint32_t offset, uint32_t value)
{
    if (offset <= output_len && output_len - offset >= sizeof(value)) {
        stl_le_p(output + offset, value);
    }
}

static void cyw43455_sdio_store_string(uint8_t *output, uint32_t output_len,
                                       const char *value)
{
    size_t length = MIN(strlen(value) + 1, output_len);

    memcpy(output, value, length);
}

static int32_t cyw43455_sdio_wlc_version(CYW43455SDIOState *s, uint8_t *output,
                                          uint32_t output_len)
{
    if (output_len < CYW43455_WLC_VERSION_LEN) {
        return CYW43455_BCME_BADLEN;
    }

    /* Synthetic API version, selected from each board's captured FW family. */
    stw_le_p(output, CYW43455_WLC_VERSION_STRUCT_VERSION);
    stw_le_p(output + 2, CYW43455_WLC_VERSION_LEN);
    stw_le_p(output + 4, CYW43455_EPI_VERSION_MAJOR);
    stw_le_p(output + 6, s->hardware_profile == CYW43455_SDIO_PROFILE_PI5 ?
              45 : CYW43455_EPI_VERSION_MINOR);
    stw_le_p(output + 8, s->hardware_profile == CYW43455_SDIO_PROFILE_PI5 ?
              265 : CYW43455_EPI_VERSION_RC);
    stw_le_p(output + 10, s->hardware_profile == CYW43455_SDIO_PROFILE_PI5 ?
              0 : CYW43455_EPI_VERSION_INCREMENT);
    stw_le_p(output + 12, CYW43455_WLC_VERSION_MAJOR);
    stw_le_p(output + 14, s->hardware_profile == CYW43455_SDIO_PROFILE_PI5 ?
              45 : CYW43455_WLC_VERSION_MINOR);
    return 0;
}

static int32_t cyw43455_sdio_get_bw_cap(const uint8_t *data,
                                         uint32_t data_len,
                                         uint8_t *output,
                                         uint32_t output_len)
{
    uint32_t band;
    uint32_t capability;
    int32_t status = 0;

    if (data_len != sizeof(band) || output_len < sizeof(capability)) {
        return CYW43455_BCME_BADLEN;
    }
    band = ldl_le_p(data);
    switch (band) {
    case CYW43455_WLC_BAND_2G:
        capability = CYW43455_BW_CAP_2G;
        break;
    case CYW43455_WLC_BAND_5G:
        capability = CYW43455_BW_CAP_5G;
        break;
    default:
        capability = 0;
        status = CYW43455_BCME_BADARG;
        break;
    }
    if (status == 0) {
        stl_le_p(output, capability);
    }
    trace_cyw43455_sdio_bw_cap(false, band, capability, status);
    return status;
}

static int32_t cyw43455_sdio_set_bw_cap(const uint8_t *data,
                                         uint32_t data_len)
{
    uint32_t band;
    uint32_t capability;
    int32_t status;

    if (data_len != 2 * sizeof(uint32_t)) {
        return CYW43455_BCME_BADLEN;
    }
    band = ldl_le_p(data);
    capability = ldl_le_p(data + sizeof(uint32_t));
    if ((band == CYW43455_WLC_BAND_2G &&
         capability == CYW43455_BW_CAP_2G) ||
        (band == CYW43455_WLC_BAND_5G &&
         capability == CYW43455_BW_CAP_5G)) {
        status = 0;
    } else {
        status = CYW43455_BCME_BADARG;
    }
    trace_cyw43455_sdio_bw_cap(true, band, capability, status);
    return status;
}

static int32_t cyw43455_sdio_get_chanspecs(const uint8_t *data,
                                            uint32_t data_len,
                                            uint8_t *output,
                                            uint32_t output_len)
{
    uint32_t band;
    uint32_t bandwidth;
    uint32_t count;
    uint32_t filter;
    unsigned int index = 0;
    unsigned int channel;

    if (data_len < sizeof(uint16_t)) {
        trace_cyw43455_sdio_chanspecs(0, 0, CYW43455_BCME_BADLEN);
        return CYW43455_BCME_BADLEN;
    }
    filter = lduw_le_p(data);
    if (filter & (CYW43455_CHANSPEC_CHANNEL_MASK |
                  CYW43455_CHANSPEC_SIDEBAND_MASK)) {
        trace_cyw43455_sdio_chanspecs(filter, 0, CYW43455_BCME_BADARG);
        return CYW43455_BCME_BADARG;
    }
    band = filter & CYW43455_CHANSPEC_BAND_MASK;
    bandwidth = filter & CYW43455_CHANSPEC_BANDWIDTH_MASK;
    if (filter == 0) {
        count = CYW43455_CHANSPEC_ALL_COUNT;
    } else if (band == CYW43455_CHANSPEC_BAND_2G &&
               bandwidth == CYW43455_CHANSPEC_BANDWIDTH_20) {
        count = CYW43455_CHANSPEC_2G_20_COUNT;
    } else if (band == CYW43455_CHANSPEC_BAND_2G &&
               bandwidth == CYW43455_CHANSPEC_BANDWIDTH_40) {
        count = CYW43455_CHANSPEC_2G_40_COUNT;
    } else if (band == CYW43455_CHANSPEC_BAND_5G &&
               (bandwidth == 0 ||
                bandwidth == CYW43455_CHANSPEC_BANDWIDTH_20)) {
        count = CYW43455_CHANSPEC_5G_20_COUNT;
    } else {
        trace_cyw43455_sdio_chanspecs(filter, 0, CYW43455_BCME_BADARG);
        return CYW43455_BCME_BADARG;
    }
    if (output_len < CYW43455_CHANSPEC_LIST_LEN(count)) {
        trace_cyw43455_sdio_chanspecs(filter, count,
                                      CYW43455_BCME_BADLEN);
        return CYW43455_BCME_BADLEN;
    }

    stl_le_p(output, count);
    if (filter == 0 ||
        (band == CYW43455_CHANSPEC_BAND_2G &&
         bandwidth == CYW43455_CHANSPEC_BANDWIDTH_20)) {
        for (channel = CYW43455_CHANNEL_2G_MIN;
             channel <= CYW43455_CHANNEL_2G_MAX; channel++) {
            stl_le_p(output + sizeof(uint32_t) * ++index,
                     CYW43455_CHANSPEC_BANDWIDTH_20 | channel);
        }
    }
    if (filter == 0 ||
        (band == CYW43455_CHANSPEC_BAND_2G &&
         bandwidth == CYW43455_CHANSPEC_BANDWIDTH_40)) {
        for (channel = CYW43455_CHANNEL_40_CENTER_MIN;
             channel <= CYW43455_CHANNEL_40_CENTER_MAX; channel++) {
            stl_le_p(output + sizeof(uint32_t) * ++index,
                     CYW43455_CHANSPEC_BANDWIDTH_40 |
                     CYW43455_CHANSPEC_SIDEBAND_UPPER | channel);
        }
        for (channel = CYW43455_CHANNEL_40_CENTER_MIN;
             channel <= CYW43455_CHANNEL_40_CENTER_MAX; channel++) {
            stl_le_p(output + sizeof(uint32_t) * ++index,
                     CYW43455_CHANSPEC_BANDWIDTH_40 |
                     CYW43455_CHANSPEC_SIDEBAND_LOWER | channel);
        }
    }
    if (filter == 0 || band == CYW43455_CHANSPEC_BAND_5G) {
        stl_le_p(output + sizeof(uint32_t) * ++index,
                 CYW43455_CHANSPEC_5G_CH36_20MHZ);
    }
    assert(index == count);
    trace_cyw43455_sdio_chanspecs(filter, count, 0);
    return 0;
}

static int32_t cyw43455_sdio_dump_obss(CYW43455SDIOState *s,
                                        const uint8_t *data,
                                        uint32_t data_len,
                                        uint8_t *output,
                                        uint32_t output_len)
{
    char results[CYW43455_SURVEY_RESULTS_MAX];
    uint32_t query;
    uint32_t duration;
    uint32_t obss;
    uint32_t ibss;
    uint32_t no_ctg;
    uint32_t no_pckt;
    uint32_t tx;
    uint32_t idle;
    int length;

    /* The four-byte integer query is brcmfmac's feature probe. */
    if (data_len == sizeof(uint32_t)) {
        cyw43455_sdio_store_u32(output, output_len, 0, 0);
        return 0;
    }
    if (data_len < 2 * sizeof(uint32_t) ||
        output_len < 2 * sizeof(uint32_t)) {
        return CYW43455_BCME_BADLEN;
    }

    query = ldl_le_p(data);
    duration = ldl_le_p(data + sizeof(uint32_t));
    if (query == 0) {
        if (!duration || duration > 60000) {
            return CYW43455_BCME_BADARG;
        }
        if (s->survey_active) {
            return CYW43455_BCME_BUSY;
        }
        s->survey_duration_ms = duration;
        s->survey_active = true;
        stl_le_p(output, duration);
        stl_le_p(output + sizeof(uint32_t), 0);
        trace_cyw43455_sdio_survey(query, s->chanspec, duration,
                                   s->survey_active);
        return 0;
    }
    if (query != 1 || !s->survey_active ||
        duration != s->survey_duration_ms) {
        return CYW43455_BCME_BADARG;
    }

    obss = duration * 3 / 20;
    ibss = duration * 3 / 80;
    no_ctg = duration / 20;
    no_pckt = duration / 40;
    tx = duration / 16;
    idle = duration * 5 / 8;
    length = g_snprintf(
        results, sizeof(results),
        "OBSS 0 0 0 0 0 0 0 0 0 0 0 0 0 0 %u\n"
        "IBSS 0 0 0 0 0 0 0 0 0 0 0 0 0 0 %u\n"
        "TXDur 0 0 0 0 0 0 0 0 0 0 0 0 0 %u\n"
        "Category 0 0 0 0 0 0 0 0 0 0 0 0 %u\n"
        "Packet 0 0 0 0 0 0 0 0 0 0 0 0 0 0 %u\n"
        "Opp(time): 0 0 0 0 0 0 0 0 0 0 0 %u\n",
        obss, ibss, tx, no_ctg, no_pckt, idle);
    if (length < 0 || length >= sizeof(results) ||
        (uint32_t)length + 2 * sizeof(uint32_t) + 1 > output_len) {
        return CYW43455_BCME_BADLEN;
    }

    stl_le_p(output, duration);
    stl_le_p(output + sizeof(uint32_t), 1);
    memcpy(output + 2 * sizeof(uint32_t), results, length + 1);
    s->survey_active = false;
    trace_cyw43455_sdio_survey(query, s->chanspec, duration,
                               s->survey_active);
    return 0;
}

static int32_t cyw43455_sdio_station_info(CYW43455SDIOState *s,
                                          const uint8_t *data,
                                          uint32_t data_len,
                                          uint8_t *output,
                                          uint32_t output_len)
{
    uint64_t tx_unicast_bytes = s->tx_bytes - s->tx_multicast_bytes;
    uint64_t rx_unicast_bytes = s->rx_bytes - s->rx_multicast_bytes;
    uint32_t tx_unicast = s->tx_packets - s->tx_multicast_packets;
    uint32_t rx_unicast = s->rx_packets - s->rx_multicast_packets;
    uint32_t connected_seconds = 0;
    int64_t now_ms;

    if (s->ap_mode ? !(s->ap_started && s->ap_peer_associated) :
                     !s->firmware_connected) {
        return CYW43455_BCME_NOTASSOCIATED;
    }
    if (data_len < ETH_ALEN ||
        memcmp(data, cyw43455_sdio_peer_mac, ETH_ALEN)) {
        return CYW43455_BCME_BADARG;
    }
    if (output_len < CYW43455_STA_INFO_LEN) {
        return CYW43455_BCME_BADLEN;
    }

    now_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    if (s->association_time_ms >= 0 && now_ms > s->association_time_ms) {
        connected_seconds = MIN((uint64_t)(now_ms -
                                            s->association_time_ms) / 1000,
                                (uint64_t)UINT32_MAX);
    }

    stw_le_p(output, CYW43455_STA_INFO_VERSION);
    stw_le_p(output + 2, CYW43455_STA_INFO_LEN);
    stw_le_p(output + 4, BIT(10)); /* short-slot-time capability */
    stl_le_p(output + CYW43455_STA_INFO_FLAGS_OFFSET,
             s->ap_mode ? CYW43455_STA_FLAGS & ~CYW43455_STA_WME :
                          CYW43455_STA_FLAGS);
    stl_le_p(output + CYW43455_STA_INFO_IDLE_OFFSET, 0);
    memcpy(output + CYW43455_STA_INFO_EA_OFFSET,
           cyw43455_sdio_peer_mac, ETH_ALEN);
    stl_le_p(output + CYW43455_STA_INFO_COUNT_OFFSET, s->ap_mode ? 3 : 1);
    if (s->ap_mode) {
        memcpy(output + CYW43455_STA_INFO_RATES_OFFSET, "\x8c\x98\xb0", 3);
    } else {
        output[CYW43455_STA_INFO_RATES_OFFSET] = 144; /* Historical STA HLE. */
    }
    stl_le_p(output + CYW43455_STA_INFO_IN_OFFSET, connected_seconds);
    stl_le_p(output + CYW43455_STA_INFO_TX_PKTS_OFFSET, tx_unicast);
    stl_le_p(output + CYW43455_STA_INFO_TX_FAIL_OFFSET, 0);
    stl_le_p(output + CYW43455_STA_INFO_RX_UCAST_OFFSET, rx_unicast);
    stl_le_p(output + CYW43455_STA_INFO_RX_MCAST_OFFSET,
             s->rx_multicast_packets);
    stl_le_p(output + CYW43455_STA_INFO_TX_RATE_OFFSET,
             s->ap_mode ? 24000 : CYW43455_LINK_RATE_KBPS);
    stl_le_p(output + CYW43455_STA_INFO_RX_RATE_OFFSET,
             s->ap_mode ? 24000 : CYW43455_LINK_RATE_KBPS);
    stl_le_p(output + CYW43455_STA_INFO_TX_TOTAL_OFFSET, s->tx_packets);
    stl_le_p(output + CYW43455_STA_INFO_RX_TOTAL_OFFSET, s->rx_packets);
    stl_le_p(output + CYW43455_STA_INFO_TX_MCAST_OFFSET,
             s->tx_multicast_packets);
    stq_le_p(output + CYW43455_STA_INFO_TX_BYTES_OFFSET, s->tx_bytes);
    stq_le_p(output + CYW43455_STA_INFO_RX_BYTES_OFFSET, s->rx_bytes);
    stq_le_p(output + CYW43455_STA_INFO_TX_UCAST_BYTES_OFFSET,
             tx_unicast_bytes);
    stq_le_p(output + CYW43455_STA_INFO_TX_MCAST_BYTES_OFFSET,
             s->tx_multicast_bytes);
    stq_le_p(output + CYW43455_STA_INFO_RX_UCAST_BYTES_OFFSET,
             rx_unicast_bytes);
    stq_le_p(output + CYW43455_STA_INFO_RX_MCAST_BYTES_OFFSET,
             s->rx_multicast_bytes);
    output[CYW43455_STA_INFO_RSSI_OFFSET] = CYW43455_SIGNAL_DBM;
    output[CYW43455_STA_INFO_NF_OFFSET] = CYW43455_NOISE_DBM;
    stw_le_p(output + CYW43455_STA_INFO_AID_OFFSET, 1);
    output[CYW43455_STA_INFO_RX_LAST_RSSI_OFFSET] = CYW43455_SIGNAL_DBM;

    trace_cyw43455_sdio_station(s->tx_packets, s->rx_packets,
                                s->tx_bytes, s->rx_bytes,
                                CYW43455_SIGNAL_DBM);
    return 0;
}

static int32_t cyw43455_sdio_bss_info(CYW43455SDIOState *s,
                                      const uint8_t *input,
                                      uint32_t input_len,
                                      uint8_t *output,
                                      uint32_t output_len)
{
    uint8_t *bss;
    uint32_t requested_len;
    bool include_ies = s->ap_mode || s->explicit_association ||
                       s->explicit_role;
    uint32_t bss_len = s->ap_mode ? CYW43455_BSS_INFO_LEN +
                                   cyw43455_sdio_ap_ie_len(s) :
                       cyw43455_sdio_bss_info_len(s, include_ies);

    if (s->ap_mode ? !s->ap_started : !s->firmware_connected) {
        return CYW43455_BCME_NOTASSOCIATED;
    }
    if (input_len < CYW43455_BSS_INFO_PREFIX_LEN) {
        return CYW43455_BCME_BADLEN;
    }

    requested_len = ldl_le_p(input);
    if (requested_len < CYW43455_BSS_INFO_PREFIX_LEN +
                        bss_len ||
        requested_len > output_len) {
        return CYW43455_BCME_BADLEN;
    }

    bss = output + CYW43455_BSS_INFO_PREFIX_LEN;
    stl_le_p(output, requested_len);
    cyw43455_sdio_fill_bss_info(s, bss, bss_len, include_ies, s->ap_mode);

    trace_cyw43455_sdio_bss(CYW43455_BSS_BEACON_PERIOD,
                            CYW43455_BSS_DTIM_PERIOD,
                            CYW43455_SIGNAL_DBM,
                            CYW43455_NOISE_DBM);
    return 0;
}

static bool cyw43455_sdio_scan_ssid_match(const uint8_t *ssid)
{
    uint32_t length = ldl_le_p(ssid + CYW43455_SCAN_SSID_LEN_OFFSET);

    return length == 0 ||
           (length == strlen(CYW43455_BSS_SSID) &&
            !memcmp(ssid + CYW43455_SCAN_SSID_OFFSET,
                    CYW43455_BSS_SSID, length));
}

static int32_t cyw43455_sdio_start_escan(CYW43455SDIOState *s,
                                         const uint8_t *data,
                                         uint32_t data_len)
{
    static const uint8_t broadcast[ETH_ALEN] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    };
    CYW43455ScanLayout layout;
    const uint8_t *params = data + CYW43455_ESCAN_HEADER_LEN;
    const uint8_t *channels;
    const uint8_t *ssids;
    uint32_t version;
    uint32_t counts;
    uint32_t channel_count;
    uint32_t ssid_count;
    uint32_t ap_band;
    uint8_t ap_bandwidth_mhz;
    uint8_t ap_control_channel;
    size_t escan_fixed_len;
    size_t scan_end;
    size_t channel_bytes;
    size_t ssid_offset;
    bool channel_match;
    bool ssid_match = false;
    bool bssid_match;
    bool bss_type_match;
    unsigned int i;

    if (s->escan_event_phase) {
        return CYW43455_BCME_BUSY;
    }
    if (data_len < CYW43455_ESCAN_HEADER_LEN) {
        return CYW43455_BCME_BADLEN;
    }
    if (lduw_le_p(data + 4) != CYW43455_ESCAN_ACTION_START) {
        return CYW43455_BCME_BADARG;
    }

    version = ldl_le_p(data);
    switch (version) {
    case CYW43455_ESCAN_REQ_VERSION_V1:
        layout = (CYW43455ScanLayout) {
            .params_fixed_len = CYW43455_SCAN_PARAMS_V1_FIXED_LEN,
            .ssid_offset = 0,
            .bssid_offset = 36,
            .bss_type_offset = 42,
            .channel_num_offset = 60,
        };
        scan_end = data_len;
        break;
    case CYW43455_ESCAN_REQ_VERSION_V2:
        layout = (CYW43455ScanLayout) {
            .params_fixed_len = CYW43455_SCAN_PARAMS_V2_FIXED_LEN,
            .ssid_offset = 4,
            .bssid_offset = 40,
            .bss_type_offset = 46,
            .channel_num_offset = 68,
        };
        if (data_len < CYW43455_ESCAN_HEADER_LEN +
                       layout.params_fixed_len) {
            return CYW43455_BCME_BADLEN;
        }
        if (lduw_le_p(params + CYW43455_SCAN_PARAMS_V2_VERSION_OFFSET) !=
            CYW43455_ESCAN_REQ_VERSION_V2) {
            return CYW43455_BCME_BADARG;
        }
        scan_end = lduw_le_p(params +
                             CYW43455_SCAN_PARAMS_V2_LENGTH_OFFSET);
        if (scan_end < layout.params_fixed_len ||
            scan_end > data_len - CYW43455_ESCAN_HEADER_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        scan_end += CYW43455_ESCAN_HEADER_LEN;
        break;
    default:
        return CYW43455_BCME_BADARG;
    }

    escan_fixed_len = CYW43455_ESCAN_HEADER_LEN +
                      layout.params_fixed_len;
    if (data_len < escan_fixed_len) {
        return CYW43455_BCME_BADLEN;
    }

    counts = ldl_le_p(params + layout.channel_num_offset);
    channel_count = extract32(counts, 0, 16);
    ssid_count = extract32(counts, 16, 16);
    if (channel_count >
        (scan_end - escan_fixed_len) / sizeof(uint16_t)) {
        return CYW43455_BCME_BADLEN;
    }
    channel_bytes = channel_count * sizeof(uint16_t);
    ssid_offset = QEMU_ALIGN_UP(escan_fixed_len + channel_bytes,
                                sizeof(uint32_t));
    if (ssid_offset > scan_end ||
        ssid_count > (scan_end - ssid_offset) / CYW43455_SCAN_SSID_LEN) {
        return CYW43455_BCME_BADLEN;
    }

    channels = data + escan_fixed_len;
    ssids = data + ssid_offset;
    assert(cyw43455_sdio_chanspec_info(s->ap_chanspec,
                                      &ap_control_channel,
                                      &ap_bandwidth_mhz));
    ap_band = cyw43455_sdio_chanspec_is_5g(s->ap_chanspec) ?
              CYW43455_WLC_BAND_5G : CYW43455_WLC_BAND_2G;
    channel_match = channel_count == 0;
    for (i = 0; i < channel_count; i++) {
        uint32_t requested = lduw_le_p(channels + i * sizeof(uint16_t));
        uint32_t requested_band;
        uint8_t requested_bandwidth_mhz;
        uint8_t requested_control_channel;

        if (!cyw43455_sdio_chanspec_info(requested,
                                         &requested_control_channel,
                                         &requested_bandwidth_mhz)) {
            requested_control_channel = requested &
                                        CYW43455_CHANSPEC_CHANNEL_MASK;
            if (requested & (CYW43455_CHANSPEC_SIDEBAND_MASK |
                             CYW43455_CHANSPEC_BANDWIDTH_MASK |
                             CYW43455_CHANSPEC_BAND_MASK)) {
                switch (requested & CYW43455_CHANSPEC_BAND_MASK) {
                case CYW43455_CHANSPEC_BAND_2G:
                    requested_band = CYW43455_WLC_BAND_2G;
                    break;
                case CYW43455_CHANSPEC_BAND_5G:
                    requested_band = CYW43455_WLC_BAND_5G;
                    break;
                default:
                    requested_band = CYW43455_WLC_BAND_AUTO;
                    break;
                }
            } else {
                requested_band = requested_control_channel >
                                 CYW43455_CHANNEL_2G_MAX ?
                                 CYW43455_WLC_BAND_5G :
                                 CYW43455_WLC_BAND_2G;
            }
        } else {
            requested_band = cyw43455_sdio_chanspec_is_5g(requested) ?
                             CYW43455_WLC_BAND_5G :
                             CYW43455_WLC_BAND_2G;
        }
        if (requested_band == ap_band &&
            requested_control_channel == ap_control_channel) {
            channel_match = true;
        }
    }

    if (ssid_count == 0) {
        const uint8_t *ssid = params + layout.ssid_offset;
        uint32_t length = ldl_le_p(ssid +
                                   CYW43455_SCAN_SSID_LEN_OFFSET);

        if (length > CYW43455_SCAN_SSID_MAX_LEN) {
            return CYW43455_BCME_BADARG;
        }
        ssid_match = cyw43455_sdio_scan_ssid_match(ssid);
    } else {
        for (i = 0; i < ssid_count; i++) {
            const uint8_t *ssid = ssids + i * CYW43455_SCAN_SSID_LEN;
            uint32_t length = ldl_le_p(
                ssid + CYW43455_SCAN_SSID_LEN_OFFSET);

            if (length > CYW43455_SCAN_SSID_MAX_LEN) {
                return CYW43455_BCME_BADARG;
            }
            ssid_match |= cyw43455_sdio_scan_ssid_match(ssid);
        }
    }

    bssid_match = !memcmp(params + layout.bssid_offset,
                           broadcast, ETH_ALEN) ||
                   !memcmp(params + layout.bssid_offset,
                           cyw43455_sdio_peer_mac, ETH_ALEN);
    if (params[layout.bss_type_offset] > 2) {
        return CYW43455_BCME_BADARG;
    }
    bss_type_match = params[layout.bss_type_offset] != 1;

    s->escan_sync_id = lduw_le_p(data + 6);
    s->escan_event_phase = channel_match && ssid_match && bssid_match &&
                           bss_type_match ? CYW43455_ESCAN_EVENT_PARTIAL :
                                            CYW43455_ESCAN_EVENT_COMPLETE;
    trace_cyw43455_sdio_escan_request(s->escan_sync_id, version,
                                      channel_count, ssid_count,
                                      s->escan_event_phase ==
                                      CYW43455_ESCAN_EVENT_PARTIAL);
    return 0;
}

static bool cyw43455_sdio_supported_set_iovar(const char *name)
{
    static const char *const supported[] = {
        "bus:txglomalign",
        "bus:rxglom",
        "clmload",
        "mpc",
        "join_pref",
        "event_msgs",
        "event_msgs_ext",
    };
    unsigned int i;

    for (i = 0; i < ARRAY_SIZE(supported); i++) {
        if (!strcmp(name, supported[i])) {
            return true;
        }
    }

    return false;
}

static void cyw43455_sdio_reset_country(CYW43455SDIOState *s)
{
    memset(s->country_abbrev, 0, sizeof(s->country_abbrev));
    memcpy(s->country_abbrev, "00", 2);
    s->country_rev = 0;
    memset(s->country_code, 0, sizeof(s->country_code));
    memcpy(s->country_code, "00", 2);
}

static bool cyw43455_sdio_country_valid(const uint8_t *abbrev,
                                        const uint8_t *code)
{
    unsigned int i;

    if (!abbrev[0] || !abbrev[1] || abbrev[2] || abbrev[3] ||
        !code[0] || !code[1] || code[3]) {
        return false;
    }
    for (i = 0; i < 2; i++) {
        if (!g_ascii_isupper(abbrev[i]) && !g_ascii_isdigit(abbrev[i])) {
            return false;
        }
    }
    for (i = 0; i < 3 && code[i]; i++) {
        if (!g_ascii_isupper(code[i]) && !g_ascii_isdigit(code[i])) {
            return false;
        }
    }
    return true;
}

static void cyw43455_sdio_pfn_clear(CYW43455SDIOState *s)
{
    memset(s->pfn_channels, 0, sizeof(s->pfn_channels));
    memset(s->pfn_ssid_len, 0, sizeof(s->pfn_ssid_len));
    memset(s->pfn_ssids, 0, sizeof(s->pfn_ssids));
    memset(s->pfn_network_flags, 0, sizeof(s->pfn_network_flags));
    s->pfn_scan_freq = 0;
    s->pfn_channel_count = 0;
    s->pfn_network_count = 0;
    s->pfn_bucket_count = 0;
}

static int32_t cyw43455_sdio_set_pfn(CYW43455SDIOState *s,
                                      const char *name,
                                      const uint8_t *data,
                                      uint32_t data_len)
{
    uint32_t value;
    unsigned int i;

    if (!strcmp(name, "pfn")) {
        int32_t status = 0;

        if (data_len != sizeof(value)) {
            status = CYW43455_BCME_BADLEN;
        } else {
            value = ldl_le_p(data);
            if (value > 1 ||
                (value && (!s->pfn_scan_freq ||
                           !s->pfn_channel_count ||
                           !s->pfn_network_count ||
                           !s->pfn_bucket_count))) {
                status = CYW43455_BCME_BADARG;
            } else {
                s->pfn_enabled = value;
            }
        }
        trace_cyw43455_sdio_pno(true, s->pfn_enabled,
                                s->pfn_scan_freq, s->pfn_channel_count,
                                s->pfn_network_count, status);
        return status;
    }
    if (!strcmp(name, "pfnclear")) {
        if (data_len) {
            return CYW43455_BCME_BADLEN;
        }
        if (s->pfn_enabled) {
            return CYW43455_BCME_BUSY;
        }
        cyw43455_sdio_pfn_clear(s);
        return 0;
    }
    if (!strcmp(name, "pfn_set")) {
        uint32_t scan_freq;

        if (data_len != CYW43455_PNO_PARAM_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        scan_freq = ldl_le_p(data + 4);
        if (ldl_le_p(data) != CYW43455_PNO_VERSION ||
            scan_freq < CYW43455_PNO_MIN_PERIOD ||
            scan_freq > CYW43455_PNO_MAX_PERIOD ||
            ldl_le_p(data + 8) || lduw_le_p(data + 12) != 0x48 ||
            lduw_le_p(data + 14) || data[16] || data[17] ||
            data[18] != 4 || data[19] != 3 || ldl_le_p(data + 20)) {
            return CYW43455_BCME_BADARG;
        }
        s->pfn_scan_freq = scan_freq;
        return 0;
    }
    if (!strcmp(name, "pfn_cfg")) {
        uint32_t count;

        if (data_len != CYW43455_PNO_CONFIG_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        count = ldl_le_p(data + 4);
        if (ldl_le_p(data) || ldl_le_p(data + 136) || !count ||
            count > CYW43455_PNO_MAX_CHANNELS) {
            return CYW43455_BCME_BADARG;
        }
        for (i = 0; i < count; i++) {
            uint16_t channel = lduw_le_p(data + 8 + i * sizeof(channel));

            if (!cyw43455_sdio_channel_supported(channel)) {
                return CYW43455_BCME_BADARG;
            }
            s->pfn_channels[i] = channel;
        }
        memset(s->pfn_channels + count, 0,
               sizeof(s->pfn_channels) - count * sizeof(s->pfn_channels[0]));
        s->pfn_channel_count = count;
        return 0;
    }
    if (!strcmp(name, "pfn_gscan_cfg")) {
        uint8_t count;

        if (data_len < CYW43455_PNO_GSCAN_HEADER_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        count = data[6];
        if (data_len != CYW43455_PNO_GSCAN_HEADER_LEN +
                        count * CYW43455_PNO_GSCAN_BUCKET_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        if (lduw_le_p(data) != CYW43455_PNO_GSCAN_VERSION ||
            !count || count > CYW43455_PNO_MAX_BUCKETS ||
            (data[2] & ~BIT(3)) ||
            data[CYW43455_PNO_GSCAN_HEADER_LEN] >=
                s->pfn_channel_count) {
            return CYW43455_BCME_BADARG;
        }
        s->pfn_bucket_count = count;
        return 0;
    }
    if (!strcmp(name, "pfn_macaddr")) {
        static const uint8_t zero_mac[ETH_ALEN];

        if (data_len != CYW43455_PNO_MACADDR_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        if (data[0] != CYW43455_PNO_MACADDR_VERSION ||
            (data[1] & ~CYW43455_PNO_MAC_FLAGS_MASK) ||
            (data[2] & 1) || !memcmp(data + 2, zero_mac, ETH_ALEN)) {
            return CYW43455_BCME_BADARG;
        }
        s->pfn_scan_mac_flags = data[1];
        memcpy(s->pfn_scan_mac, data + 2, ETH_ALEN);
        return 0;
    }
    if (!strcmp(name, "pfn_add")) {
        uint32_t ssid_len;
        uint32_t flags;

        if (data_len != CYW43455_PNO_NET_PARAM_LEN) {
            return CYW43455_BCME_BADLEN;
        }
        ssid_len = ldl_le_p(data);
        flags = ldl_le_p(data + 36);
        if (!ssid_len || ssid_len > CYW43455_PNO_SSID_MAX_LEN ||
            (flags & ~CYW43455_PNO_HIDDEN) ||
            ldl_le_p(data + 40) != 1 || ldl_le_p(data + 44) ||
            ldl_le_p(data + 48) != UINT32_MAX || ldl_le_p(data + 52) ||
            s->pfn_network_count == CYW43455_PNO_MAX_NETWORKS) {
            return CYW43455_BCME_BADARG;
        }
        i = s->pfn_network_count++;
        s->pfn_ssid_len[i] = ssid_len;
        memcpy(s->pfn_ssids[i], data + 4, ssid_len);
        s->pfn_network_flags[i] = flags;
        return 0;
    }
    return CYW43455_BCME_UNSUPPORTED;
}

static int32_t cyw43455_sdio_set_iovar(CYW43455SDIOState *s,
                                       const char *name,
                                       const uint8_t *data,
                                       uint32_t data_len)
{
    uint32_t count;

    if (s->fws_enabled && !strcmp(name, "event_msgs")) {
        bool was_enabled = cyw43455_sdio_fws_events_enabled(s);

        if (data_len < CYW43455_FWS_EVENT_MASK_MIN ||
            data_len > sizeof(s->fws_event_mask)) {
            return CYW43455_BCME_BADLEN;
        }
        if (!cyw43455_sdio_fws_block_migration(s)) {
            return CYW43455_BCME_BUSY;
        }
        memset(s->fws_event_mask, 0, sizeof(s->fws_event_mask));
        memcpy(s->fws_event_mask, data, data_len);
        if (!was_enabled && !s->fws_map_sent &&
            cyw43455_sdio_fws_events_enabled(s)) {
            s->fws_map_due_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                                s->fws_startup_delay_ms;
        }
        cyw43455_sdio_fws_schedule(s);
        return 0;
    }
    if (s->fws_enabled && !strcmp(name, "event_msgs_ext")) {
        /* Do not ACK an extended mask that this first slice cannot retain. */
        return CYW43455_BCME_UNSUPPORTED;
    }
    if (s->fws_enabled && !strcmp(name, "wlfc_mode")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        /* No sequence reuse, suppression, or compressed status capability. */
        return ldl_le_p(data) == 0 ? 0 : CYW43455_BCME_UNSUPPORTED;
    }
    if (s->fws_enabled && !strcmp(name, "tlv")) {
        uint32_t value;

        if (data_len != sizeof(value)) {
            return CYW43455_BCME_BADLEN;
        }
        value = ldl_le_p(data);
        if (value != 0 && value != CYW43455_FWS_TLV_FLAGS) {
            return CYW43455_BCME_UNSUPPORTED;
        }
        if (!value) {
            if (s->fws_status_count || s->fws_retiring_count ||
                cyw43455_sdio_fws_credits_pending(s) || s->fws_if_pending ||
                s->f2_rx_len || s->f2_rx_pending_len ||
                (s->sdio_intstatus & CYW43455_I_HMB_FRAME_IND)) {
                return CYW43455_BCME_BUSY;
            }
            s->fws_negotiated = false;
            s->fws_map_sent = false;
            s->fws_bcmc_sent = false;
            s->fws_if_open = true;
            s->fws_status_head = 0;
            memset(s->fws_hanger_active, 0, sizeof(s->fws_hanger_active));
            memset(s->fws_status, 0, sizeof(s->fws_status));
            timer_del(s->fws_timer);
            /* Only a cold reset retires the unsaved negotiation history. */
            return 0;
        }
        if (s->fws_negotiated) {
            return 0;
        }
        if (!cyw43455_sdio_fws_block_migration(s)) {
            return CYW43455_BCME_BUSY;
        }
        s->fws_negotiated = true;
        s->fws_if_open = true;
        s->fws_map_due_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                            s->fws_startup_delay_ms;
        trace_cyw43455_sdio_fws_negotiate(value);
        cyw43455_sdio_fws_schedule(s);
        return 0;
    }

    if (!strcmp(name, "apsta") || !strcmp(name, "closednet")) {
        uint32_t value;

        if (data_len != sizeof(value)) {
            return CYW43455_BCME_BADLEN;
        }
        value = ldl_le_p(data);
        if (!strcmp(name, "apsta")) {
            return value == 0 ? 0 : CYW43455_BCME_UNSUPPORTED;
        }
        if (value > 1) {
            return CYW43455_BCME_BADARG;
        }
        s->ap_hidden = value;
        return 0;
    }
    /* No RX reordering, additional BSS, P2P or key-management simulation. */
    if (!strcmp(name, "tlv") || !strcmp(name, "wlfc_mode") ||
        !strcmp(name, "ampdu_hostreorder") || !strcmp(name, "mbss") ||
        !strcmp(name, "bss") || !strncmp(name, "bsscfg:", 7) ||
        !strncmp(name, "p2p", 3)) {
        return CYW43455_BCME_UNSUPPORTED;
    }
    if (!strcmp(name, "bus:txglomalign")) {
        uint32_t alignment;

        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        alignment = ldl_le_p(data);
        if (alignment < 4 || alignment > 128 ||
            (alignment & (alignment - 1))) {
            return CYW43455_BCME_BADARG;
        }
        if (s->rx_glom_count) {
            return CYW43455_BCME_BUSY;
        }
        s->rx_glom_align = alignment;
        return 0;
    }

    if (!strcmp(name, "wpa_auth") || !strcmp(name, "wsec") ||
        !strcmp(name, "auth") ||
        !strcmp(name, "sup_wpa")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        /* The reference traffic profile connects to an open synthetic BSS. */
        return ldl_le_p(data) == 0 ? 0 : CYW43455_BCME_UNSUPPORTED;
    }
    if (!strcmp(name, "wpaie")) {
        return data_len == 0 ? 0 : CYW43455_BCME_UNSUPPORTED;
    }
    if (!strcmp(name, "country")) {
        if (data_len != CYW43455_COUNTRY_DATA_SIZE) {
            return CYW43455_BCME_BADLEN;
        }
        if (!cyw43455_sdio_country_valid(
                data, data + 2 * CYW43455_COUNTRY_BUF_SIZE)) {
            return CYW43455_BCME_BADARG;
        }
        memcpy(s->country_abbrev, data, sizeof(s->country_abbrev));
        s->country_rev = ldl_le_p(data + CYW43455_COUNTRY_BUF_SIZE);
        memcpy(s->country_code,
               data + 2 * CYW43455_COUNTRY_BUF_SIZE,
               sizeof(s->country_code));
        return 0;
    }

    if (!strcmp(name, "pfn") || !strcmp(name, "pfnclear") ||
        !strcmp(name, "pfn_set") || !strcmp(name, "pfn_cfg") ||
        !strcmp(name, "pfn_gscan_cfg") ||
        !strcmp(name, "pfn_macaddr") || !strcmp(name, "pfn_add")) {
        return cyw43455_sdio_set_pfn(s, name, data, data_len);
    }

    if (!strcmp(name, "cur_etheraddr")) {
        static const uint8_t zero_mac[ETH_ALEN];

        if (data_len != ETH_ALEN) {
            return CYW43455_BCME_BADLEN;
        }
        if ((data[0] & 1) || !memcmp(data, zero_mac, ETH_ALEN)) {
            return CYW43455_BCME_BADARG;
        }
        if (s->ap_started) {
            return CYW43455_BCME_BUSY;
        }
        memcpy(s->current_mac, data, ETH_ALEN);
        qemu_format_nic_info_str(qemu_get_queue(s->nic), s->current_mac);
        trace_cyw43455_sdio_mac(s->current_mac[0], s->current_mac[1],
                                s->current_mac[2], s->current_mac[3],
                                s->current_mac[4], s->current_mac[5]);
        return 0;
    }
    if (!strcmp(name, "escan")) {
        if (s->ap_mode) {
            return CYW43455_BCME_UNSUPPORTED;
        }
        return cyw43455_sdio_start_escan(s, data, data_len);
    }
    if (!strcmp(name, "bw_cap")) {
        return cyw43455_sdio_set_bw_cap(data, data_len);
    }
    if (!strcmp(name, "chanspec")) {
        uint32_t chanspec;
        uint8_t bandwidth_mhz;
        uint8_t control_channel;

        if (data_len != sizeof(chanspec)) {
            return CYW43455_BCME_BADLEN;
        }
        chanspec = ldl_le_p(data);
        if (!cyw43455_sdio_chanspec_info(chanspec, &control_channel,
                                         &bandwidth_mhz)) {
            return CYW43455_BCME_BADARG;
        }
        if (s->ap_mode && bandwidth_mhz != 20) {
            return CYW43455_BCME_UNSUPPORTED;
        }
        if (s->ap_started && chanspec != s->chanspec) {
            return CYW43455_BCME_BUSY;
        }
        s->chanspec = chanspec;
        if (s->ap_mode) {
            s->ap_channel_configured = true;
        }
        return 0;
    }
    if (!strcmp(name, "mcast_list")) {
        if (data_len < sizeof(count)) {
            return CYW43455_BCME_BADLEN;
        }
        count = ldl_le_p(data);
        if (count > CYW43455_MULTICAST_MAX) {
            return CYW43455_BCME_BADARG;
        }
        if (data_len != sizeof(count) + count * ETH_ALEN) {
            return CYW43455_BCME_BADLEN;
        }
        memset(s->multicast, 0, sizeof(s->multicast));
        memcpy(s->multicast, data + sizeof(count), count * ETH_ALEN);
        s->multicast_count = count;
        trace_cyw43455_sdio_filter(s->multicast_count, s->allmulti,
                                   s->promiscuous);
        return 0;
    }
    if (!strcmp(name, "allmulti")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        s->allmulti = ldl_le_p(data) != 0;
        trace_cyw43455_sdio_filter(s->multicast_count, s->allmulti,
                                   s->promiscuous);
        return 0;
    }
    if (!strcmp(name, "arp_ol")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        s->arp_mode = ldl_le_p(data);
        return 0;
    }
    if (!strcmp(name, "arpoe")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        s->arp_offload = ldl_le_p(data) != 0;
        return 0;
    }
    if (!strcmp(name, "arp_hostip_clear")) {
        if (data_len) {
            return CYW43455_BCME_BADLEN;
        }
        memset(s->arp_hostip, 0, sizeof(s->arp_hostip));
        s->arp_hostip_count = 0;
        return 0;
    }
    if (!strcmp(name, "arp_hostip")) {
        static const uint8_t zero_ip[sizeof(uint32_t)];
        unsigned int i;

        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        if (!memcmp(data, zero_ip, sizeof(zero_ip))) {
            return CYW43455_BCME_BADARG;
        }
        for (i = 0; i < s->arp_hostip_count; i++) {
            if (!memcmp(data, s->arp_hostip[i], sizeof(uint32_t))) {
                return 0;
            }
        }
        if (s->arp_hostip_count == CYW43455_ARP_HOSTIP_MAX) {
            return CYW43455_BCME_BADARG;
        }
        memcpy(s->arp_hostip[s->arp_hostip_count++], data,
               sizeof(uint32_t));
        return 0;
    }
    if (!strcmp(name, "ndoe")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        s->nd_offload = ldl_le_p(data) != 0;
        return 0;
    }
    if (!strcmp(name, "nd_hostip_clear")) {
        if (data_len) {
            return CYW43455_BCME_BADLEN;
        }
        memset(s->nd_hostip, 0, sizeof(s->nd_hostip));
        s->nd_hostip_count = 0;
        return 0;
    }
    if (!strcmp(name, "nd_hostip")) {
        static const uint8_t zero_ip[16];
        unsigned int i;

        if (data_len != sizeof(s->nd_hostip[0])) {
            return CYW43455_BCME_BADLEN;
        }
        if (!memcmp(data, zero_ip, sizeof(zero_ip))) {
            return CYW43455_BCME_BADARG;
        }
        for (i = 0; i < s->nd_hostip_count; i++) {
            if (!memcmp(data, s->nd_hostip[i], sizeof(s->nd_hostip[0]))) {
                return 0;
            }
        }
        if (s->nd_hostip_count == CYW43455_ND_HOSTIP_MAX) {
            return CYW43455_BCME_BADARG;
        }
        memcpy(s->nd_hostip[s->nd_hostip_count++], data,
               sizeof(s->nd_hostip[0]));
        return 0;
    }
    if (!strcmp(name, "pm2_sleep_ret")) {
        if (data_len != sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        s->pm2_sleep_ret = ldl_le_p(data);
        return 0;
    }
    if (!strcmp(name, "obss_coex")) {
        int32_t mode;

        if (data_len != sizeof(mode)) {
            trace_cyw43455_sdio_obss_coex(0, CYW43455_BCME_BADLEN);
            return CYW43455_BCME_BADLEN;
        }
        mode = ldl_le_p(data);
        if (mode < CYW43455_OBSS_COEX_AUTO ||
            mode > CYW43455_OBSS_COEX_ON) {
            trace_cyw43455_sdio_obss_coex(mode, CYW43455_BCME_BADARG);
            return CYW43455_BCME_BADARG;
        }
        s->obss_coex = mode;
        trace_cyw43455_sdio_obss_coex(mode, 0);
        return 0;
    }
    if (!strcmp(name, "qtxpower")) {
        uint32_t qtxpower = 0;
        int32_t status = 0;

        if (data_len != sizeof(qtxpower)) {
            status = CYW43455_BCME_BADLEN;
        } else {
            qtxpower = ldl_le_p(data);
            if (qtxpower & ~(CYW43455_QTXPOWER_OVERRIDE |
                             CYW43455_QTXPOWER_MAX_QDBM)) {
                status = CYW43455_BCME_BADARG;
            } else {
                s->qtxpower = qtxpower;
            }
        }
        trace_cyw43455_sdio_tx_power(true,
                                     qtxpower & ~CYW43455_QTXPOWER_OVERRIDE,
                                     qtxpower & CYW43455_QTXPOWER_OVERRIDE,
                                     status);
        return status;
    }
    if (!strcmp(name, "mfp")) {
        uint32_t mode = 0;
        int32_t status = 0;

        if (data_len != sizeof(mode)) {
            status = CYW43455_BCME_BADLEN;
        } else {
            mode = ldl_le_p(data);
            if (s->ap_mode && mode != CYW43455_MFP_NONE) {
                status = CYW43455_BCME_UNSUPPORTED;
            } else if (mode > CYW43455_MFP_REQUIRED) {
                status = CYW43455_BCME_BADARG;
            } else {
                s->mfp_mode = mode;
            }
        }
        trace_cyw43455_sdio_mfp(true, mode, status);
        return status;
    }
    if (!strcmp(name, "tdls_enable")) {
        uint32_t enabled = 0;
        int32_t status = 0;

        if (data_len != sizeof(enabled)) {
            status = CYW43455_BCME_BADLEN;
        } else {
            enabled = ldl_le_p(data);
            if (enabled > 1) {
                status = CYW43455_BCME_BADARG;
            } else {
                s->tdls_enabled = enabled;
            }
        }
        trace_cyw43455_sdio_tdls(true, s->tdls_enabled, status);
        return status;
    }
    if (!strcmp(name, "roam_off")) {
        uint32_t disabled = 0;
        int32_t status = 0;

        if (data_len != sizeof(disabled)) {
            status = CYW43455_BCME_BADLEN;
        } else {
            disabled = ldl_le_p(data);
            if (disabled > 1) {
                status = CYW43455_BCME_BADARG;
            } else {
                s->roam_off = disabled;
            }
        }
        trace_cyw43455_sdio_roam_off(true, s->roam_off, status);
        return status;
    }
    if (!strcmp(name, "bcn_timeout")) {
        uint32_t timeout = 0;
        int32_t status = 0;

        if (data_len != sizeof(timeout)) {
            status = CYW43455_BCME_BADLEN;
        } else {
            timeout = ldl_le_p(data);
            s->bcn_timeout = timeout;
        }
        trace_cyw43455_sdio_bcn_timeout(true, s->bcn_timeout, status);
        return status;
    }
    return cyw43455_sdio_supported_set_iovar(name) ?
           0 : CYW43455_BCME_UNSUPPORTED;
}

static int32_t cyw43455_sdio_roam_parameter(CYW43455SDIOState *s,
                                             bool set, bool trigger,
                                             const uint8_t *input,
                                             uint32_t input_len,
                                             uint8_t *output,
                                             uint32_t output_len)
{
    int32_t *parameter_2g = trigger ? &s->roam_trigger : &s->roam_delta;
    int32_t *parameter_5g = trigger ? &s->roam_trigger_5g :
                                      &s->roam_delta_5g;
    int32_t *parameter = NULL;
    int32_t value = 0;
    uint32_t band = CYW43455_WLC_BAND_AUTO;
    int32_t status = 0;

    if (input_len != 2 * sizeof(uint32_t) ||
        (!set && output_len < 2 * sizeof(uint32_t))) {
        status = CYW43455_BCME_BADLEN;
    } else {
        value = ldl_le_p(input);
        band = ldl_le_p(input + sizeof(uint32_t));
        switch (band) {
        case CYW43455_WLC_BAND_2G:
            parameter = parameter_2g;
            break;
        case CYW43455_WLC_BAND_5G:
            parameter = parameter_5g;
            break;
        case CYW43455_WLC_BAND_ALL:
            parameter = parameter_2g;
            if (set) {
                *parameter_5g = value;
            }
            break;
        default:
            status = CYW43455_BCME_BADARG;
            break;
        }
        if (status == 0 && set) {
            *parameter = value;
        } else if (status == 0) {
            value = *parameter;
            stl_le_p(output, value);
            stl_le_p(output + sizeof(uint32_t), band);
        }
    }
    trace_cyw43455_sdio_roam_parameter(set, trigger, value, band, status);
    return status;
}

/* Preserve already serialized frames and a descriptor-committed superframe. */
static void cyw43455_sdio_discard_uncommitted_rx(CYW43455SDIOState *s)
{
    if (!s->rx_glom_super_pending) {
        timer_del(s->rx_glom_timer);
        s->rx_glom_count = 0;
        s->rx_glom_len = 0;
        s->rx_glom_ready = false;
    }
    qemu_purge_queued_packets(qemu_get_queue(s->nic));
}

static void cyw43455_sdio_stop_ap(CYW43455SDIOState *s)
{
    bool started = s->ap_started;
    bool associated = s->ap_peer_associated;

    s->ap_events &= CYW43455_AP_EVENT_DISASSOC | CYW43455_AP_EVENT_DOWN;
    if (associated) {
        s->ap_events |= CYW43455_AP_EVENT_DISASSOC;
    }
    if (started) {
        s->ap_events |= CYW43455_AP_EVENT_DOWN;
    }
    s->ap_started = false;
    s->ap_peer_associated = false;
    s->ap_ssid_len = 0;
    memset(s->ap_ssid, 0, sizeof(s->ap_ssid));
    s->association_time_ms = -1;
    s->firmware_connected = false;
    s->association_requested = false;
    s->backend_link_events_armed = false;
    s->link_event_pending = false;
    s->link_ssid_pending = false;
    cyw43455_sdio_discard_uncommitted_rx(s);
    trace_cyw43455_sdio_ap_state(s->ap_mode, s->ap_started,
                                 s->ap_peer_associated, s->chanspec, 0);
}

static int32_t cyw43455_sdio_ap_ssid(CYW43455SDIOState *s,
                                    const uint8_t *input, uint32_t input_len)
{
    static const uint8_t zero_assoc[16];
    uint32_t length;
    uint8_t channel;
    uint8_t bandwidth;

    if (input_len != CYW43455_AP_JOIN_LEN) {
        return CYW43455_BCME_BADLEN;
    }
    length = ldl_le_p(input);
    if (length > CYW43455_AP_SSID_MAX ||
        memcmp(input + 36, zero_assoc, sizeof(zero_assoc))) {
        return CYW43455_BCME_BADARG;
    }
    if (!length) {
        cyw43455_sdio_stop_ap(s);
        return 0;
    }
    if (!s->infra || !s->rx_data_enabled || !s->ap_channel_configured) {
        return CYW43455_BCME_BADARG;
    }
    if (!cyw43455_sdio_chanspec_info(s->chanspec, &channel, &bandwidth) ||
        bandwidth != 20) {
        return CYW43455_BCME_BADARG;
    }
    if (s->ap_started || s->ap_events) {
        return CYW43455_BCME_BUSY;
    }
    s->ap_ssid_len = length;
    memset(s->ap_ssid, 0, sizeof(s->ap_ssid));
    memcpy(s->ap_ssid, input + 4, length);
    s->ap_started = true;
    s->ap_peer_associated = false;
    s->ap_events = CYW43455_AP_EVENT_UP;
    if (!qemu_get_queue(s->nic)->link_down) {
        s->ap_events |= CYW43455_AP_EVENT_ASSOC;
    }
    trace_cyw43455_sdio_ap_state(s->ap_mode, true, false,
                                 s->chanspec, length);
    return 0;
}

static int32_t cyw43455_sdio_control_reply(CYW43455SDIOState *s,
                                           uint32_t command, bool set,
                                           const uint8_t *input,
                                           uint32_t input_len,
                                           uint8_t *output,
                                           uint32_t output_len,
                                           char *iovar,
                                           size_t iovar_size)
{
    const uint8_t *iovar_data = NULL;
    uint32_t iovar_data_len = 0;

    if (command == CYW43455_C_GET_VAR || command == CYW43455_C_SET_VAR) {
        if (!cyw43455_sdio_iovar_name(input, input_len,
                                      iovar, iovar_size)) {
            return CYW43455_BCME_UNSUPPORTED;
        }
        iovar_data_len = strlen(iovar) + 1;
        iovar_data = input + iovar_data_len;
        iovar_data_len = input_len - iovar_data_len;
    }

    if (set) {
        if (command == CYW43455_C_GET_AP ||
            command == CYW43455_C_GET_INFRA ||
            command == CYW43455_C_GET_SSID ||
            command == CYW43455_C_GET_REGULATORY ||
            command == CYW43455_C_GET_BCNPRD ||
            command == CYW43455_C_GET_DTIMPRD ||
            command == CYW43455_C_GET_ASSOCLIST) {
            return CYW43455_BCME_UNSUPPORTED;
        }
        if (command == CYW43455_C_SET_AP ||
            command == CYW43455_C_SET_INFRA ||
            command == CYW43455_C_SET_REGULATORY ||
            command == CYW43455_C_SET_BCNPRD ||
            command == CYW43455_C_SET_DTIMPRD) {
            uint32_t value;

            if (input_len != sizeof(value)) {
                return CYW43455_BCME_BADLEN;
            }
            value = ldl_le_p(input);
            switch (command) {
            case CYW43455_C_SET_AP:
                if (value > 1) {
                    return CYW43455_BCME_BADARG;
                }
                if (value && (s->rx_data_enabled || !s->infra)) {
                    return CYW43455_BCME_BUSY;
                }
                cyw43455_sdio_stop_ap(s);
                s->explicit_role = true;
                s->ap_mode = value;
                if (value) {
                    s->mfp_mode = CYW43455_MFP_NONE;
                }
                s->ap_channel_configured = false;
                s->link_event_sent = false;
                return 0;
            case CYW43455_C_SET_INFRA:
                if (value != 1) {
                    return CYW43455_BCME_UNSUPPORTED;
                }
                if (s->rx_data_enabled && s->ap_mode) {
                    return CYW43455_BCME_BUSY;
                }
                s->infra = true;
                return 0;
            case CYW43455_C_SET_REGULATORY:
                if (value > 1) {
                    return CYW43455_BCME_BADARG;
                }
                s->regulatory = value;
                return 0;
            case CYW43455_C_SET_BCNPRD:
                if (!value || value > UINT16_MAX) {
                    return CYW43455_BCME_BADARG;
                }
                if (s->ap_started) {
                    return CYW43455_BCME_BUSY;
                }
                s->ap_beacon_period = value;
                return 0;
            case CYW43455_C_SET_DTIMPRD:
                if (!value || value > UINT8_MAX) {
                    return CYW43455_BCME_BADARG;
                }
                if (s->ap_started) {
                    return CYW43455_BCME_BUSY;
                }
                s->ap_dtim_period = value;
                return 0;
            }
        }
        if (command == CYW43455_C_UP || command == CYW43455_C_DOWN) {
            bool reopen_after_close =
                command == CYW43455_C_UP && s->fws_map_sent &&
                s->fws_if_open &&
                s->fws_if_pending == CYW43455_FWS_INTERFACE_CLOSE;

            if (input_len != 0 && input_len != sizeof(uint32_t)) {
                return CYW43455_BCME_BADLEN;
            }
            if (command == CYW43455_C_UP && s->ap_mode &&
                !s->ap_channel_configured) {
                return CYW43455_BCME_BADARG;
            }
            if (s->fws_map_sent &&
                ((!reopen_after_close && s->fws_if_pending) ||
                 s->fws_status_count ||
                 s->fws_retiring_count ||
                 cyw43455_sdio_fws_credits_pending(s))) {
                /* Do not ACK teardown before held host hangers are retired. */
                return CYW43455_BCME_BUSY;
            }
            if (reopen_after_close) {
                /*
                 * brcmfmac brings the primary interface back up immediately
                 * while stopping an AP.  Preserve both ordered notifications
                 * even when the close has not reached the host yet.
                 */
                s->fws_if_reopen_pending = true;
            } else if (s->fws_map_sent &&
                       s->fws_if_open != (command == CYW43455_C_UP)) {
                s->fws_if_pending = command == CYW43455_C_UP ?
                    CYW43455_FWS_INTERFACE_OPEN :
                    CYW43455_FWS_INTERFACE_CLOSE;
            }
            s->rx_data_enabled = command == CYW43455_C_UP;
            if (command == CYW43455_C_UP) {
                return 0;
            }
        }
        if (command == CYW43455_C_DISASSOC ||
            command == CYW43455_C_DOWN) {
            if (command == CYW43455_C_DISASSOC &&
                input_len != 0 && input_len != 12) {
                return CYW43455_BCME_BADLEN;
            }
            if (s->ap_mode) {
                cyw43455_sdio_stop_ap(s);
                return 0;
            }
            s->association_requested = false;
            if (!s->rx_glom_super_pending) {
                timer_del(s->rx_glom_timer);
                s->rx_glom_count = 0;
                s->rx_glom_len = 0;
                s->rx_glom_ready = false;
            }
            s->link_ssid_pending = false;
            s->link_event_up = false;
            s->link_event_pending = s->firmware_connected;
            s->link_event_sent = false;
            return 0;
        }
        if (command == CYW43455_C_SET_SSID ||
            (command == CYW43455_C_SET_VAR && !strcmp(iovar, "join"))) {
            const uint8_t *ssid = command == CYW43455_C_SET_SSID ?
                                  input : iovar_data;
            uint32_t length = command == CYW43455_C_SET_SSID ?
                              input_len : iovar_data_len;

            if (s->ap_mode) {
                return command == CYW43455_C_SET_SSID ?
                       cyw43455_sdio_ap_ssid(s, ssid, length) :
                       CYW43455_BCME_UNSUPPORTED;
            }
            if (s->ap_events) {
                return CYW43455_BCME_BUSY;
            }
            /* Both join layouts begin with a 32-byte, length-prefixed SSID. */
            if (length < 36) {
                return CYW43455_BCME_BADLEN;
            }
            if (ldl_le_p(ssid) != strlen(CYW43455_BSS_SSID) ||
                !cyw43455_sdio_scan_ssid_match(ssid)) {
                return CYW43455_BCME_BADARG;
            }
            if (s->explicit_role) {
                s->chanspec = s->ap_chanspec;
            }
            s->association_requested = true;
            if (s->auto_associate && s->rx_data_enabled &&
                !qemu_get_queue(s->nic)->link_down) {
                s->link_event_up = true;
                s->link_ssid_pending = false;
                s->link_event_pending = true;
            }
            return 0;
        }
        if (command == CYW43455_C_SET_PM) {
            uint32_t power_mode = UINT32_MAX;
            int32_t status = 0;

            if (input_len != sizeof(power_mode)) {
                status = CYW43455_BCME_BADLEN;
            } else {
                power_mode = ldl_le_p(input);
                if (power_mode > CYW43455_PM_FAST) {
                    status = CYW43455_BCME_BADARG;
                } else {
                    s->power_mode = power_mode;
                }
            }
            trace_cyw43455_sdio_power_mode(true, power_mode, status);
            return status;
        }
        if (command == CYW43455_C_SET_PROMISC) {
            if (input_len != sizeof(uint32_t)) {
                return CYW43455_BCME_BADLEN;
            }
            s->promiscuous = ldl_le_p(input) != 0;
            trace_cyw43455_sdio_filter(s->multicast_count, s->allmulti,
                                       s->promiscuous);
            return 0;
        }
        if (command == CYW43455_C_SET_ROAM_TRIGGER ||
            command == CYW43455_C_SET_ROAM_DELTA) {
            return cyw43455_sdio_roam_parameter(
                s, true, command == CYW43455_C_SET_ROAM_TRIGGER,
                input, input_len, output, output_len);
        }
        if (command != CYW43455_C_SET_VAR) {
            return s->explicit_role ? CYW43455_BCME_UNSUPPORTED : 0;
        }
        return cyw43455_sdio_set_iovar(s, iovar, iovar_data,
                                       iovar_data_len);
    }

    switch (command) {
    case CYW43455_C_GET_AP:
    case CYW43455_C_GET_INFRA:
    case CYW43455_C_GET_REGULATORY:
    case CYW43455_C_GET_BCNPRD:
    case CYW43455_C_GET_DTIMPRD:
        if (output_len < sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        stl_le_p(output,
                 command == CYW43455_C_GET_AP ? s->ap_mode :
                 command == CYW43455_C_GET_INFRA ? s->infra :
                 command == CYW43455_C_GET_REGULATORY ? s->regulatory :
                 command == CYW43455_C_GET_BCNPRD ? s->ap_beacon_period :
                                                   s->ap_dtim_period);
        return 0;
    case CYW43455_C_GET_SSID:
        if (output_len < 36) {
            return CYW43455_BCME_BADLEN;
        }
        if (s->ap_mode) {
            stl_le_p(output, s->ap_ssid_len);
            memcpy(output + 4, s->ap_ssid, s->ap_ssid_len);
        } else if (s->firmware_connected) {
            stl_le_p(output, strlen(CYW43455_BSS_SSID));
            memcpy(output + 4, CYW43455_BSS_SSID, strlen(CYW43455_BSS_SSID));
        }
        return 0;
    case CYW43455_C_GET_ASSOCLIST: {
        bool associated = s->ap_mode ? s->ap_peer_associated :
                                       s->firmware_connected;

        if (input_len < sizeof(uint32_t) ||
            output_len < sizeof(uint32_t) ||
            (associated && (ldl_le_p(input) < 1 ||
                            output_len < sizeof(uint32_t) + ETH_ALEN))) {
            return CYW43455_BCME_BADLEN;
        }
        stl_le_p(output, associated ? 1 : 0);
        if (associated) {
            memcpy(output + sizeof(uint32_t), cyw43455_sdio_peer_mac,
                   ETH_ALEN);
        }
        return 0;
    }
    case CYW43455_C_GET_ROAM_TRIGGER:
    case CYW43455_C_GET_ROAM_DELTA:
        return cyw43455_sdio_roam_parameter(
            s, false, command == CYW43455_C_GET_ROAM_TRIGGER,
            input, input_len, output, output_len);
    case CYW43455_C_GET_PM:
        if (output_len < sizeof(s->power_mode)) {
            trace_cyw43455_sdio_power_mode(false, s->power_mode,
                                           CYW43455_BCME_BADLEN);
            return CYW43455_BCME_BADLEN;
        }
        cyw43455_sdio_store_u32(output, output_len, 0, s->power_mode);
        trace_cyw43455_sdio_power_mode(false, s->power_mode, 0);
        return 0;
    case CYW43455_C_GET_VERSION:
        cyw43455_sdio_store_u32(output, output_len, 0,
                                CYW43455_D11AC_IOTYPE);
        return 0;
    case CYW43455_C_GET_REVINFO:
        /* Layout matches the 17 little-endian words in brcmf_rev_info_le. */
        cyw43455_sdio_store_u32(output, output_len, 0, 0x14e4);
        cyw43455_sdio_store_u32(output, output_len, 4,
                                cyw43455_sdio_device_id(s));
        cyw43455_sdio_store_u32(output, output_len, 12,
                                cyw43455_sdio_chip_revision(s));
        cyw43455_sdio_store_u32(output, output_len, 44, 4345);
        return 0;
    case CYW43455_C_GET_PHY_NOISE:
        cyw43455_sdio_store_u32(output, output_len, 0,
                                (uint32_t)(int32_t)CYW43455_NOISE_DBM);
        return 0;
    case CYW43455_C_GET_BSS_INFO:
        return cyw43455_sdio_bss_info(s, input, input_len,
                                      output, output_len);
    case CYW43455_C_GET_BANDLIST:
        if (output_len < 3 * sizeof(uint32_t)) {
            return CYW43455_BCME_BADLEN;
        }
        cyw43455_sdio_store_u32(output, output_len, 0, 2);
        cyw43455_sdio_store_u32(output, output_len, 4,
                                CYW43455_WLC_BAND_2G);
        cyw43455_sdio_store_u32(output, output_len, 8,
                                CYW43455_WLC_BAND_5G);
        return 0;
    case CYW43455_C_GET_VAR:
        if (s->fws_enabled && !strcmp(iovar, "event_msgs")) {
            if (output_len < CYW43455_FWS_EVENT_MASK_MIN) {
                return CYW43455_BCME_BADLEN;
            }
            memcpy(output, s->fws_event_mask,
                   MIN(output_len, sizeof(s->fws_event_mask)));
        } else if (s->fws_enabled && (!strcmp(iovar, "wlfc_mode") ||
                                     !strcmp(iovar, "tlv"))) {
            if (output_len < sizeof(uint32_t)) {
                return CYW43455_BCME_BADLEN;
            }
            stl_le_p(output, !strcmp(iovar, "tlv") && s->fws_negotiated ?
                             CYW43455_FWS_TLV_FLAGS : 0);
        } else if (!strcmp(iovar, "apsta") || !strcmp(iovar, "closednet")) {
            if (output_len < sizeof(uint32_t)) {
                return CYW43455_BCME_BADLEN;
            }
            stl_le_p(output, !strcmp(iovar, "closednet") ? s->ap_hidden : 0);
        } else if (!strcmp(iovar, "assoc_info")) {
            if (output_len < 2 * sizeof(uint32_t)) {
                return CYW43455_BCME_BADLEN;
            }
            /* No separate association request/response IEs in this profile. */
            memset(output, 0, output_len);
        } else if (!strcmp(iovar, "wpa_auth") || !strcmp(iovar, "wsec") ||
            !strcmp(iovar, "auth") ||
            !strcmp(iovar, "sup_wpa")) {
            cyw43455_sdio_store_u32(output, output_len, 0, 0);
        } else if (!strcmp(iovar, "cur_etheraddr")) {
            memcpy(output, s->current_mac,
                   MIN(sizeof(s->current_mac), output_len));
        } else if (!strcmp(iovar, "country")) {
            if (output_len < CYW43455_COUNTRY_DATA_SIZE) {
                return CYW43455_BCME_BADLEN;
            }
            memcpy(output, s->country_abbrev, sizeof(s->country_abbrev));
            stl_le_p(output + CYW43455_COUNTRY_BUF_SIZE, s->country_rev);
            memcpy(output + 2 * CYW43455_COUNTRY_BUF_SIZE,
                   s->country_code, sizeof(s->country_code));
        } else if (!strcmp(iovar, "ver")) {
            cyw43455_sdio_store_string(output, output_len,
                                       "QEMU CYW43455 synthetic 1.0\n");
        } else if (!strcmp(iovar, "clmver")) {
            cyw43455_sdio_store_string(output, output_len,
                                       "QEMU synthetic CLM 1.0\n");
        } else if (!strcmp(iovar, "pfn")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->pfn_enabled);
            trace_cyw43455_sdio_pno(false, s->pfn_enabled,
                                    s->pfn_scan_freq,
                                    s->pfn_channel_count,
                                    s->pfn_network_count, 0);
        } else if (!strcmp(iovar, "pfn_macaddr")) {
            if (output_len < CYW43455_PNO_MACADDR_LEN) {
                return CYW43455_BCME_BADLEN;
            }
            output[0] = CYW43455_PNO_MACADDR_VERSION;
            output[1] = s->pfn_scan_mac_flags;
            memcpy(output + 2, s->pfn_scan_mac, ETH_ALEN);
        } else if (!strcmp(iovar, "cap") ||
                   !strcmp(iovar, "event_msgs") ||
                   !strcmp(iovar, "clmload_status") ||
                   !strcmp(iovar, "per_chan_info") ||
                   !strcmp(iovar, "toe_ol")) {
            /* The zero-filled response is the intentionally empty value. */
        } else if (!strcmp(iovar, "dump_obss")) {
            return cyw43455_sdio_dump_obss(s, iovar_data,
                                           iovar_data_len, output,
                                           output_len);
        } else if (!strcmp(iovar, "scan_ver")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    CYW43455_ESCAN_REQ_VERSION_V2);
        } else if (!strcmp(iovar, "wlc_ver")) {
            return cyw43455_sdio_wlc_version(s, output, output_len);
        } else if (!strcmp(iovar, "bw_cap")) {
            return cyw43455_sdio_get_bw_cap(iovar_data, iovar_data_len,
                                            output, output_len);
        } else if (!strcmp(iovar, "nmode")) {
            /*
             * brcmfmac decodes our 20 MHz chanspec as HT20.  Advertise the
             * matching firmware capability so cfg80211 can keep an active
             * station chandef after regulatory enforcement.
             */
            cyw43455_sdio_store_u32(output, output_len, 0, 1);
        } else if (!strcmp(iovar, "vhtmode") ||
                   !strcmp(iovar, "mimo_bw_cap")) {
            cyw43455_sdio_store_u32(output, output_len, 0, 0);
        } else if (!strcmp(iovar, "rxchain")) {
            cyw43455_sdio_store_u32(output, output_len, 0, 1);
        } else if (!strcmp(iovar, "chanspec")) {
            cyw43455_sdio_store_u32(output, output_len, 0, s->chanspec);
        } else if (!strcmp(iovar, "chanspecs")) {
            return cyw43455_sdio_get_chanspecs(iovar_data, iovar_data_len,
                                               output, output_len);
        } else if (!strcmp(iovar, "allmulti")) {
            cyw43455_sdio_store_u32(output, output_len, 0, s->allmulti);
        } else if (!strcmp(iovar, "arp_ol")) {
            cyw43455_sdio_store_u32(output, output_len, 0, s->arp_mode);
        } else if (!strcmp(iovar, "arpoe")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->arp_offload);
        } else if (!strcmp(iovar, "arp_version")) {
            cyw43455_sdio_store_u32(output, output_len, 0, 1);
        } else if (!strcmp(iovar, "arp_hostip")) {
            memcpy(output, s->arp_hostip,
                   MIN(output_len, s->arp_hostip_count *
                                   sizeof(s->arp_hostip[0])));
        } else if (!strcmp(iovar, "ndoe")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->nd_offload);
        } else if (!strcmp(iovar, "nd_hostip")) {
            memcpy(output, s->nd_hostip,
                   MIN(output_len, s->nd_hostip_count *
                                   sizeof(s->nd_hostip[0])));
        } else if (!strcmp(iovar, "sta_info")) {
            return cyw43455_sdio_station_info(s, iovar_data,
                                              iovar_data_len, output,
                                              output_len);
        } else if (!strcmp(iovar, "pm2_sleep_ret")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->pm2_sleep_ret);
        } else if (!strcmp(iovar, "obss_coex")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->obss_coex);
        } else if (!strcmp(iovar, "qtxpower")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->qtxpower);
            trace_cyw43455_sdio_tx_power(
                false, s->qtxpower & ~CYW43455_QTXPOWER_OVERRIDE,
                s->qtxpower & CYW43455_QTXPOWER_OVERRIDE, 0);
        } else if (!strcmp(iovar, "mfp")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->mfp_mode);
            trace_cyw43455_sdio_mfp(false, s->mfp_mode, 0);
        } else if (!strcmp(iovar, "tdls_enable")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->tdls_enabled);
            trace_cyw43455_sdio_tdls(false, s->tdls_enabled, 0);
        } else if (!strcmp(iovar, "roam_off")) {
            cyw43455_sdio_store_u32(output, output_len, 0, s->roam_off);
            trace_cyw43455_sdio_roam_off(false, s->roam_off, 0);
        } else if (!strcmp(iovar, "bcn_timeout")) {
            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->bcn_timeout);
            trace_cyw43455_sdio_bcn_timeout(false, s->bcn_timeout, 0);
        } else if (!strcmp(iovar, "mcast_list")) {
            uint32_t list_len = output_len > sizeof(uint32_t) ?
                MIN(output_len - sizeof(uint32_t),
                    s->multicast_count * ETH_ALEN) : 0;

            cyw43455_sdio_store_u32(output, output_len, 0,
                                    s->multicast_count);
            if (output_len > sizeof(uint32_t)) {
                memcpy(output + sizeof(uint32_t), s->multicast, list_len);
            }
        } else {
            return CYW43455_BCME_UNSUPPORTED;
        }
        return 0;
    default:
        return CYW43455_BCME_UNSUPPORTED;
    }
}

static bool cyw43455_sdio_fws_parse(const uint8_t *signal,
                                    unsigned int length, uint32_t *tag,
                                    bool *tim)
{
    bool have_tag = false;
    bool have_pending = false;
    unsigned int offset = 0;

    while (offset < length) {
        uint8_t type = signal[offset++];
        uint8_t len;

        if (type == CYW43455_FWS_FILLER) {
            continue;
        }
        if (offset == length) {
            return false;
        }
        len = signal[offset++];
        if (len > length - offset) {
            return false;
        }
        if (type == CYW43455_FWS_PKTTAG && len == 4 && !have_tag) {
            *tag = ldl_le_p(signal + offset);
            have_tag = true;
        } else if (type == CYW43455_FWS_PENDING_TRAFFIC && len == 2 &&
                   !have_pending && !signal[offset] &&
                   !(signal[offset + 1] & ~0x1f)) {
            have_pending = true;
        } else {
            /* Includes sequence reuse, duplicate tag, and unknown TLVs. */
            return false;
        }
        offset += len;
    }
    *tim = have_tag && !*tag && have_pending;
    /* Linux can piggyback the primary pending bitmap on an ordinary tag. */
    return have_tag;
}

static bool cyw43455_sdio_fws_accept(CYW43455SDIOState *s, uint32_t tag,
                                     bool tossed)
{
    unsigned int fifo = extract32(tag, 24, 3);
    unsigned int hslot = extract32(tag, 8, 16);
    unsigned int tail;
    uint8_t *available = fifo == 4 ? &s->fws_bcmc_available :
                                   &s->fws_ac_available;

    /* Host AC borrowing is not on the wire; reserve the shared AC pool. */
    if ((tag & CYW43455_FWS_TAG_FLAGS) != CYW43455_FWS_TAG_FROM_HOST ||
        fifo >= 5 || hslot >= CYW43455_FWS_HANGER_SLOTS ||
        s->fws_hanger_active[hslot] ||
        !*available ||
        s->fws_status_count + s->fws_retiring_count >=
        CYW43455_FWS_STATUS_MAX) {
        trace_cyw43455_sdio_fws_drop(tag, 2);
        return false;
    }
    tail = (s->fws_status_head + s->fws_status_count) %
           CYW43455_FWS_STATUS_MAX;
    s->fws_status[tail].tag = (tag & ~CYW43455_FWS_TAG_FLAGS) |
                             (tossed ? CYW43455_FWS_STATUS_TOSSED : 0);
    s->fws_status[tail].due_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                                s->fws_status_delay_ms;
    s->fws_status_count++;
    s->fws_hanger_active[hslot] = true;
    (*available)--;
    trace_cyw43455_sdio_fws_accept(tag, s->fws_status_count +
                                   s->fws_retiring_count, *available);
    cyw43455_sdio_fws_schedule(s);
    return true;
}

static void cyw43455_sdio_forward_data(CYW43455SDIOState *s,
                                       const uint8_t *request,
                                       uint32_t request_len,
                                       uint8_t software_offset,
                                       uint8_t data_offset)
{
    const struct eth_header *eth;
    const struct ip_header *ip;
    const struct udp_header *udp;
    const uint8_t *packet;
    uint32_t ethernet_offset;
    uint32_t ethernet_len;
    uint32_t frame_len = request_len;
    uint32_t ip_header_len;
    uint32_t signal_len;
    uint16_t ethertype;
    uint16_t source_port = 0;
    uint16_t destination_port = 0;
    uint8_t ip_protocol = 0;
    uint32_t fws_tag = 0;
    bool fws_active = s->fws_negotiated && s->fws_map_sent;
    bool tim = false;
    bool drop;

    if (software_offset > 4) {
        /* The extension length excludes only the four-byte frame tag. */
        frame_len = lduw_le_p(request + 4) + 4;
        if (frame_len > request_len || frame_len < software_offset + 8) {
            return;
        }
    }
    if (data_offset < software_offset + 8 || data_offset > frame_len ||
        frame_len - data_offset < CYW43455_BCDC_DATA_HEADER_LEN) {
        return;
    }

    signal_len = request[data_offset + 3] * sizeof(uint32_t);
    if (s->ap_mode && ((!fws_active && signal_len) ||
                       (request[data_offset + 2] & 0x0f))) {
        /* SDPCM credits are not proprietary FWS TLV/status support. */
        trace_cyw43455_sdio_ap_drop(true, 1, request_len);
        return;
    }
    if (signal_len > frame_len - data_offset -
                     CYW43455_BCDC_DATA_HEADER_LEN) {
        return;
    }
    ethernet_offset = data_offset + CYW43455_BCDC_DATA_HEADER_LEN +
                      signal_len;
    ethernet_len = frame_len - ethernet_offset;
    if (fws_active) {
        if ((request[data_offset] >> 4) != CYW43455_BCDC_PROTO_VER ||
            (request[data_offset + 2] & 0x0f) ||
            !cyw43455_sdio_fws_parse(
                request + data_offset + CYW43455_BCDC_DATA_HEADER_LEN,
                signal_len, &fws_tag, &tim)) {
            trace_cyw43455_sdio_fws_drop(fws_tag, 1);
            return;
        }
        if (tim && !ethernet_len) {
            /* Signal-only TIM has no host hanger or Ethernet ownership. */
            return;
        }
    } else if (s->fws_enabled && signal_len) {
        return;
    }
    if (ethernet_len < ETH_HLEN) {
        return;
    }

    packet = request + ethernet_offset;
    drop = !cyw43455_sdio_link_available(s) ||
           (fws_active && !s->fws_if_open) ||
           (s->ap_mode && !(packet[0] & 1) &&
            memcmp(packet, cyw43455_sdio_peer_mac, ETH_ALEN));
    if (fws_active &&
        !cyw43455_sdio_fws_accept(s, fws_tag, drop)) {
        return;
    }
    if (drop) {
        trace_cyw43455_sdio_ap_drop(true, 2, ethernet_len);
        return;
    }
    eth = (const struct eth_header *)packet;
    ethertype = be16_to_cpu(eth->h_proto);
    if (ethertype == ETH_P_IP &&
        ethernet_len >= ETH_HLEN + sizeof(struct ip_header)) {
        ip = (const struct ip_header *)(packet + ETH_HLEN);
        ip_header_len = (ip->ip_ver_len & 0xf) * sizeof(uint32_t);
        if ((ip->ip_ver_len >> 4) == 4 &&
            ip_header_len >= sizeof(struct ip_header) &&
            ethernet_len >= ETH_HLEN + ip_header_len) {
            ip_protocol = ip->ip_p;
            if (ip_protocol == IP_PROTO_UDP &&
                ethernet_len >= ETH_HLEN + ip_header_len +
                                sizeof(struct udp_header)) {
                udp = (const struct udp_header *)(packet + ETH_HLEN +
                                                  ip_header_len);
                source_port = be16_to_cpu(udp->uh_sport);
                destination_port = be16_to_cpu(udp->uh_dport);
            }
        }
    }

    trace_cyw43455_sdio_data(ethernet_len, ethertype, ip_protocol,
                             source_port, destination_port);
    s->tx_packets++;
    s->tx_bytes += ethernet_len;
    if (packet[0] & 1) {
        s->tx_multicast_packets++;
        s->tx_multicast_bytes += ethernet_len;
    }
    qemu_send_packet(qemu_get_queue(s->nic), packet, ethernet_len);
}

static uint8_t cyw43455_sdio_forward_glom(CYW43455SDIOState *s,
                                          const uint8_t *request,
                                          uint32_t request_len)
{
    uint32_t offset = 0;
    unsigned int frames = 0;
    uint8_t last_sequence = request[CYW43455_SDPCM_HW_HEADER_LEN +
                                    CYW43455_SDPCM_HWEXT_LEN];

    while (request_len - offset >= CYW43455_SDPCM_HEADER_LEN +
                                   CYW43455_SDPCM_HWEXT_LEN) {
        const uint8_t *frame = request + offset;
        uint32_t extension = ldl_le_p(frame +
                                      CYW43455_SDPCM_HW_HEADER_LEN);
        uint32_t extension2 = ldl_le_p(
            frame + CYW43455_SDPCM_HW_HEADER_LEN + sizeof(extension));
        uint32_t frame_len = (extension &
                              CYW43455_SDPCM_HWEXT_LENGTH_MASK) +
                             CYW43455_SDPCM_HW_HEADER_LEN;
        uint32_t tail_pad = extract32(extension2, 16, 16);
        uint32_t stored_len;
        uint8_t software_offset = CYW43455_SDPCM_HW_HEADER_LEN +
                                  CYW43455_SDPCM_HWEXT_LEN;
        uint8_t data_offset;

        if (frame_len > request_len - offset ||
            tail_pad > request_len - offset - frame_len) {
            break;
        }
        stored_len = frame_len + tail_pad;
        data_offset = frame[software_offset + 3];
        if ((frame[software_offset + 1] & 0xf) !=
            CYW43455_SDPCM_DATA_CHANNEL ||
            data_offset < software_offset + 8 ||
            data_offset > frame_len) {
            break;
        }

        cyw43455_sdio_forward_data(s, frame, frame_len,
                                   software_offset, data_offset);
        last_sequence = frame[software_offset];
        frames++;
        if (extension & CYW43455_SDPCM_HWEXT_LAST) {
            break;
        }
        if (!stored_len) {
            break;
        }
        offset += stored_len;
    }

    trace_cyw43455_sdio_glom(request_len, frames, last_sequence);
    return last_sequence;
}

static uint8_t cyw43455_sdio_tx_max(CYW43455SDIOState *s,
                                    uint8_t tx_sequence)
{
    return tx_sequence + s->tx_credit_window;
}

static void cyw43455_sdio_emit_tx_credit_frame(CYW43455SDIOState *s)
{
    uint8_t *response = s->f2_rx_frame;

    assert(s->tx_credit_update_pending);
    memset(response, 0, CYW43455_SDPCM_HEADER_LEN);
    stw_le_p(response, CYW43455_SDPCM_HEADER_LEN);
    stw_le_p(response + 2, (uint16_t)~CYW43455_SDPCM_HEADER_LEN);
    response[4] = s->f2_rx_seq++;
    /* Observed firmware uses the event channel for header-only updates. */
    response[5] = CYW43455_SDPCM_EVENT_CHANNEL;
    response[7] = CYW43455_SDPCM_HEADER_LEN;
    response[9] = s->tx_credit_limit;

    s->f2_rx_len = CYW43455_SDPCM_HEADER_LEN;
    s->f2_rx_pos = 0;
    s->tx_credit_update_pending = false;
    s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
    trace_cyw43455_sdio_credit_emitted(s->tx_credit_seq, s->tx_credit_limit);
    cyw43455_sdio_update_irq(s);
}

static void cyw43455_sdio_emit_tx_credit(void *opaque)
{
    CYW43455SDIOState *s = opaque;

    if (!s->tx_credit_pending) {
        return;
    }
    s->tx_credit_limit = cyw43455_sdio_tx_max(s, s->tx_credit_seq);
    s->tx_credit_pending = false;
    s->tx_credit_update_pending = true;
    /* Coalesce notifications only while the guest has read none of it. */
    if (s->f2_rx_len == CYW43455_SDPCM_HEADER_LEN && !s->f2_rx_pos &&
        s->f2_rx_frame[5] == CYW43455_SDPCM_EVENT_CHANNEL &&
        s->f2_rx_frame[7] == CYW43455_SDPCM_HEADER_LEN) {
        s->f2_rx_frame[9] = s->tx_credit_limit;
        s->tx_credit_update_pending = false;
    }
    /* A busy receive FIFO defers notification, not credit retirement. */
    cyw43455_sdio_advance_rx(s);
}

static void cyw43455_sdio_schedule_tx_credit(CYW43455SDIOState *s,
                                             uint8_t tx_sequence)
{
    s->tx_credit_seq = tx_sequence;
    trace_cyw43455_sdio_credit_scheduled(
        tx_sequence, cyw43455_sdio_tx_max(s, tx_sequence),
        s->tx_credit_delay_ms);
    if (!s->tx_credit_delay_ms) {
        s->tx_credit_limit = cyw43455_sdio_tx_max(s, tx_sequence);
    }
    if (!s->tx_credit_pending) {
        s->tx_credit_pending = true;
        timer_mod(s->tx_credit_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  s->tx_credit_delay_ms);
    }
}

static void cyw43455_sdio_process_tx_frame(CYW43455SDIOState *s)
{
    const uint8_t *request = s->f2_tx_frame;
    uint8_t *response;
    uint16_t request_len;
    uint16_t request_checksum;
    uint8_t data_offset;
    uint8_t channel;
    uint8_t software_offset;
    uint32_t command;
    uint32_t data_len;
    uint32_t flags;
    uint32_t payload_len;
    uint32_t response_payload_len;
    uint32_t response_len;
    int32_t status;
    bool response_queued;
    bool set;
    char iovar[64] = { };

    if (s->f2_tx_len < CYW43455_SDPCM_HEADER_LEN +
                       CYW43455_BCDC_DATA_HEADER_LEN) {
        return;
    }

    request_len = lduw_le_p(request);
    request_checksum = lduw_le_p(request + 2);
    if ((uint16_t)~request_len != request_checksum ||
        request_len > s->f2_tx_len) {
        return;
    }

    software_offset = 4;
    channel = request[software_offset + 1] & 0xf;
    data_offset = request[software_offset + 3];
    if ((data_offset < software_offset + 8 ||
         data_offset > request_len) &&
        request_len >= CYW43455_SDPCM_HEADER_LEN + 8 +
                       CYW43455_BCDC_HEADER_LEN) {
        /* Transmit glomming inserts an eight-byte hardware extension. */
        software_offset += 8;
        channel = request[software_offset + 1] & 0xf;
        data_offset = request[software_offset + 3];
    }
    trace_cyw43455_sdio_frame(request_len, request[software_offset],
                              channel, data_offset);
    if (channel == CYW43455_SDPCM_DATA_CHANNEL) {
        uint8_t tx_sequence = request[software_offset];

        if (software_offset > CYW43455_SDPCM_HW_HEADER_LEN) {
            tx_sequence = cyw43455_sdio_forward_glom(s, request,
                                                     request_len);
        } else {
            cyw43455_sdio_forward_data(s, request, request_len,
                                       software_offset, data_offset);
        }
        cyw43455_sdio_schedule_tx_credit(s, tx_sequence);
        if (s->fws_negotiated) {
            cyw43455_sdio_advance_rx(s);
        }
        return;
    }
    if (channel != CYW43455_SDPCM_CONTROL_CHANNEL ||
        request_len < CYW43455_SDPCM_HEADER_LEN +
                      CYW43455_BCDC_HEADER_LEN ||
        data_offset < software_offset + 8 ||
        data_offset > request_len - CYW43455_BCDC_HEADER_LEN) {
        return;
    }

    command = ldl_le_p(request + data_offset);
    data_len = ldl_le_p(request + data_offset + 4);
    flags = ldl_le_p(request + data_offset + 8);
    set = flags & CYW43455_BCDC_DCMD_SET;
    payload_len = MIN(data_len, request_len - data_offset -
                                CYW43455_BCDC_HEADER_LEN);
    response_payload_len = set ? payload_len : data_len;
    response_len = CYW43455_SDPCM_HEADER_LEN + CYW43455_BCDC_HEADER_LEN +
                   response_payload_len;
    if (response_len > CYW43455_F2_FRAME_MAX) {
        return;
    }

    response_queued = s->f2_rx_len || s->f2_rx_pending_len ||
                      (s->sdio_intstatus & CYW43455_I_HMB_FRAME_IND);
    if (response_queued) {
        if (s->f2_rx_pending_len) {
            trace_cyw43455_sdio_control_dropped(command,
                                                extract32(flags, 16, 16));
            return;
        }
        response = s->f2_rx_pending_frame;
    } else {
        response = s->f2_rx_frame;
    }

    memset(response, 0, QEMU_ALIGN_UP(response_len, 4));
    stw_le_p(response, response_len);
    stw_le_p(response + 2, (uint16_t)~response_len);
    response[4] = s->f2_rx_seq++;
    response[5] = CYW43455_SDPCM_CONTROL_CHANNEL;
    response[7] = CYW43455_SDPCM_HEADER_LEN;
    /* A control response also acknowledges outstanding host transmit data. */
    response[9] = cyw43455_sdio_tx_max(s, request[software_offset]);

    s->tx_credit_seq = request[software_offset];
    s->tx_credit_limit = response[9];
    s->tx_credit_pending = false;
    s->tx_credit_update_pending = false;
    timer_del(s->tx_credit_timer);

    stl_le_p(response + CYW43455_SDPCM_HEADER_LEN, command);
    stl_le_p(response + CYW43455_SDPCM_HEADER_LEN + 4, data_len);
    if (extract32(flags, 12, 4)) {
        status = CYW43455_BCME_UNSUPPORTED;
    } else {
        status = cyw43455_sdio_control_reply(
            s, command, set,
            request + data_offset + CYW43455_BCDC_HEADER_LEN, payload_len,
            response + CYW43455_SDPCM_HEADER_LEN + CYW43455_BCDC_HEADER_LEN,
            response_payload_len, iovar, sizeof(iovar));
    }
    if (status < 0) {
        flags |= CYW43455_BCDC_DCMD_ERROR;
    }
    stl_le_p(response + CYW43455_SDPCM_HEADER_LEN + 8, flags);
    stl_le_p(response + CYW43455_SDPCM_HEADER_LEN + 12, status);

    if (response_queued) {
        s->f2_rx_pending_len = QEMU_ALIGN_UP(response_len, 4);
        trace_cyw43455_sdio_control_queued(s->f2_rx_pending_len);
    } else {
        s->f2_rx_len = QEMU_ALIGN_UP(response_len, 4);
        s->f2_rx_pos = 0;
        s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
    }
    trace_cyw43455_sdio_control(command, set,
                                extract32(flags, 16, 16), data_len);
    if (iovar[0]) {
        trace_cyw43455_sdio_iovar(iovar, set,
                                  extract32(flags, 16, 16), status);
    }
    if (status == 0 && !s->explicit_role && !set &&
        command == CYW43455_C_GET_VAR &&
        !strcmp(iovar, "arpoe")) {
        /* This is the final probe in the synthetic startup profile. */
        s->rx_data_enabled = true;
    }
    if (!set && command == CYW43455_C_GET_VAR &&
        !strcmp(iovar, "toe_ol") && s->link_event_sent) {
        s->link_event_sent = false;
        trace_cyw43455_sdio_link_rearmed();
    }
    if (set && command == CYW43455_C_SET_PROMISC && status == 0 &&
        s->auto_associate && !s->explicit_association && !s->explicit_role &&
        !s->link_event_sent && !s->link_event_pending &&
        !qemu_get_queue(s->nic)->link_down) {
        /* Netdev open has completed before this asynchronous filter update. */
        s->link_event_up = true;
        s->association_requested = true;
        s->link_event_pending = true;
    }
    if (!response_queued) {
        cyw43455_sdio_update_irq(s);
    }
}

static uint32_t cyw43455_sdio_backplane_window(CYW43455SDIOState *s)
{
    uint8_t *regs = s->regs[1];

    return (uint32_t)regs[CYW43455_SBADDRLOW] << 8 |
           (uint32_t)regs[CYW43455_SBADDRMID] << 16 |
           (uint32_t)regs[CYW43455_SBADDRHIGH] << 24;
}

static uint32_t cyw43455_sdio_erom_word(unsigned int index)
{
    unsigned int core_index = index / 5;
    unsigned int descriptor = index % 5;
    const CYW43455CoreInfo *core;

    if (core_index == ARRAY_SIZE(cyw43455_sdio_cores)) {
        return descriptor == 0 ? CYW43455_DMP_EOT : 0;
    }
    if (core_index > ARRAY_SIZE(cyw43455_sdio_cores)) {
        return 0;
    }

    core = &cyw43455_sdio_cores[core_index];
    switch (descriptor) {
    case 0:
        return (core->id << 8) | CYW43455_DMP_COMPONENT;
    case 1:
        return (core->revision << 24) | CYW43455_DMP_NUM_MWRAP |
               CYW43455_DMP_COMPONENT;
    case 2:
        return CYW43455_DMP_MASTER_PORT;
    case 3:
        return core->base | CYW43455_DMP_ADDRESS;
    case 4:
        return core->wrapper | CYW43455_DMP_MWRAP |
               CYW43455_DMP_ADDRESS;
    default:
        g_assert_not_reached();
    }
}

static uint32_t cyw43455_sdio_backplane_readl(CYW43455SDIOState *s,
                                               uint32_t address)
{
    unsigned int i;
    uint32_t sdio_offset;

    address &= ~3U;
    if (address >= CYW43455_ARMCR4_RAM_BASE &&
        address - CYW43455_ARMCR4_RAM_BASE <=
        CYW43455_ARMCR4_RAM_SIZE - sizeof(uint32_t)) {
        return ldl_le_p(s->armcr4_ram +
                        address - CYW43455_ARMCR4_RAM_BASE);
    }
    if (address == CYW43455_ENUM_BASE) {
        return (CYW43455_CHIP_ID & ~0xf0000U) |
               ((uint32_t)cyw43455_sdio_chip_revision(s) << 16);
    }
    if (address == CYW43455_EROM_POINTER) {
        return CYW43455_EROM_BASE;
    }
    if (address >= CYW43455_EROM_BASE &&
        address <= CYW43455_EROM_BASE +
                   ARRAY_SIZE(cyw43455_sdio_cores) * 5 * sizeof(uint32_t)) {
        return cyw43455_sdio_erom_word((address - CYW43455_EROM_BASE) / 4);
    }

    for (i = 0; i < ARRAY_SIZE(cyw43455_sdio_cores); i++) {
        if (address == cyw43455_sdio_cores[i].wrapper +
                       CYW43455_BCMA_IOCTL) {
            return s->wrapper_ioctl[i];
        }
        if (address == cyw43455_sdio_cores[i].wrapper +
                       CYW43455_BCMA_RESET_CTL) {
            return s->wrapper_reset[i];
        }
    }

    if (address == cyw43455_sdio_cores[2].base + CYW43455_ARMCR4_CAP) {
        /* Two 256 KiB banks and one 128 KiB bank. */
        return 0x12;
    }
    if (address == cyw43455_sdio_cores[2].base + CYW43455_ARMCR4_BANKIDX) {
        return s->armcr4_bankidx;
    }
    if (address == cyw43455_sdio_cores[2].base + CYW43455_ARMCR4_BANKINFO) {
        return s->armcr4_bankidx < CYW43455_ARMCR4_BANK_COUNT - 1 ?
               0x1f : 0x0f;
    }

    sdio_offset = address -
                  cyw43455_sdio_cores[CYW43455_SDIO_CORE_INDEX].base;
    switch (sdio_offset) {
    case CYW43455_SDIO_INTSTATUS:
        return s->sdio_intstatus;
    case CYW43455_SDIO_HOSTINTMASK:
        return s->sdio_hostintmask;
    case CYW43455_SDIO_TOSBMAILBOX:
        return s->sdio_tosbmailbox;
    case CYW43455_SDIO_TOHOSTMAILBOX:
        return s->sdio_tohostmailbox;
    case CYW43455_SDIO_TOSBMAILBOXDATA:
        return s->sdio_tosbmailboxdata;
    case CYW43455_SDIO_TOHOSTMAILBOXDATA:
        return s->sdio_tohostmailboxdata;
    default:
        break;
    }

    return 0;
}

static void cyw43455_sdio_backplane_writel(CYW43455SDIOState *s,
                                            uint32_t address, uint32_t value)
{
    unsigned int i;
    uint32_t sdio_offset;

    address &= ~3U;
    if (address >= CYW43455_ARMCR4_RAM_BASE &&
        address - CYW43455_ARMCR4_RAM_BASE <=
        CYW43455_ARMCR4_RAM_SIZE - sizeof(uint32_t)) {
        stl_le_p(s->armcr4_ram + address - CYW43455_ARMCR4_RAM_BASE,
                 value);
        return;
    }
    for (i = 0; i < ARRAY_SIZE(cyw43455_sdio_cores); i++) {
        if (address == cyw43455_sdio_cores[i].wrapper +
                       CYW43455_BCMA_IOCTL) {
            s->wrapper_ioctl[i] = value;
            return;
        }
        if (address == cyw43455_sdio_cores[i].wrapper +
                       CYW43455_BCMA_RESET_CTL) {
            s->wrapper_reset[i] = value;
            return;
        }
    }

    if (address == cyw43455_sdio_cores[2].base + CYW43455_ARMCR4_BANKIDX) {
        s->armcr4_bankidx = value;
        return;
    }

    sdio_offset = address -
                  cyw43455_sdio_cores[CYW43455_SDIO_CORE_INDEX].base;
    switch (sdio_offset) {
    case CYW43455_SDIO_INTSTATUS:
        cyw43455_sdio_clear_intstatus(s, value);
        break;
    case CYW43455_SDIO_HOSTINTMASK:
        s->sdio_hostintmask = value;
        cyw43455_sdio_update_irq(s);
        break;
    case CYW43455_SDIO_TOSBMAILBOX:
        s->sdio_tosbmailbox = value;
        break;
    case CYW43455_SDIO_TOHOSTMAILBOX:
        s->sdio_tohostmailbox = value;
        break;
    case CYW43455_SDIO_TOSBMAILBOXDATA:
        s->sdio_tosbmailboxdata = value;
        break;
    case CYW43455_SDIO_TOHOSTMAILBOXDATA:
        s->sdio_tohostmailboxdata = value;
        break;
    default:
        break;
    }
}

static uint8_t cyw43455_sdio_backplane_readb(CYW43455SDIOState *s,
                                              uint32_t address)
{
    return cyw43455_sdio_backplane_readl(s, address) >>
           ((address & 3) * 8);
}

static void cyw43455_sdio_backplane_writeb(CYW43455SDIOState *s,
                                            uint32_t address, uint8_t value)
{
    uint32_t word_address = address & ~3U;
    unsigned int shift = (address & 3) * 8;
    uint32_t word = cyw43455_sdio_backplane_readl(s, word_address);

    if (word_address ==
        cyw43455_sdio_cores[CYW43455_SDIO_CORE_INDEX].base +
        CYW43455_SDIO_INTSTATUS) {
        cyw43455_sdio_clear_intstatus(s, (uint32_t)value << shift);
        return;
    }

    word &= ~(0xffU << shift);
    word |= (uint32_t)value << shift;
    cyw43455_sdio_backplane_writel(s, word_address, word);
}

static void cyw43455_sdio_set_cis_pointer(CYW43455SDIOState *s,
                                          unsigned int function,
                                          uint32_t pointer)
{
    uint32_t base = function * SDIO_FBR_SIZE + SDIO_FBR_CIS_PTR;

    s->regs[0][base] = pointer;
    s->regs[0][base + 1] = pointer >> 8;
    s->regs[0][base + 2] = pointer >> 16;
}

static uint32_t cyw43455_sdio_add_manfid(CYW43455SDIOState *s,
                                         uint32_t offset)
{
    uint8_t *regs = s->regs[0];
    uint16_t device_id = cyw43455_sdio_device_id(s);

    regs[offset++] = SDIO_CISTPL_MANFID;
    regs[offset++] = 4;
    regs[offset++] = CYW43455_SDIO_VENDOR_ID & 0xff;
    regs[offset++] = CYW43455_SDIO_VENDOR_ID >> 8;
    regs[offset++] = device_id & 0xff;
    regs[offset++] = device_id >> 8;
    return offset;
}

static void cyw43455_sdio_add_function_cis(CYW43455SDIOState *s,
                                           uint32_t offset,
                                           uint16_t block_size)
{
    uint8_t *regs = s->regs[0];
    uint32_t tuple;

    offset = cyw43455_sdio_add_manfid(s, offset);
    regs[offset++] = SDIO_CISTPL_FUNCID;
    regs[offset++] = 2;
    regs[offset++] = 0x0c; /* SDIO function */
    regs[offset++] = 0x00;

    regs[offset++] = SDIO_CISTPL_FUNCE;
    regs[offset++] = 42;
    tuple = offset;
    memset(&regs[tuple], 0, 42);
    regs[tuple] = 0x01; /* function-extension tuple */
    regs[tuple + 12] = block_size;
    regs[tuple + 13] = block_size >> 8;
    regs[tuple + 28] = 100; /* 100 * 10 ms enable timeout */
    offset += 42;
    regs[offset] = SDIO_CISTPL_END;
}

static void cyw43455_sdio_init_function3(CYW43455SDIOState *s)
{
    uint8_t *regs = s->regs[0];
    uint32_t base = 3 * SDIO_FBR_SIZE;

    regs[base + SDIO_FBR_STD_IF] = 0x02;
    cyw43455_sdio_set_cis_pointer(s, 3, CYW43455_CIS_FUNC3);
    regs[base + SDIO_FBR_BLOCK_SIZE] = 0;
    regs[base + SDIO_FBR_BLOCK_SIZE + 1] = 2;
    cyw43455_sdio_add_function_cis(s, CYW43455_CIS_FUNC3, 512);
}

static void cyw43455_sdio_init_registers(CYW43455SDIOState *s)
{
    uint8_t *regs = s->regs[0];
    uint32_t offset;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->f3_regs, 0, sizeof(s->f3_regs));

    /* CCCR 1.20, SDIO 2.00, SD Physical Layer 2.00. */
    regs[SDIO_CCCR_REV] = 0x32;
    regs[SDIO_CCCR_SD_REV] = 0x02;
    regs[SDIO_CCCR_CAPS] = 0x03; /* direct-during-transfer, multi-block */
    regs[SDIO_CCCR_POWER] = 0x01; /* high-power mode supported */
    regs[SDIO_CCCR_SPEED] = 0x01; /* high-speed mode supported */

    cyw43455_sdio_set_cis_pointer(s, 0, CYW43455_CIS_COMMON);
    cyw43455_sdio_set_cis_pointer(s, 1, CYW43455_CIS_FUNC1);
    cyw43455_sdio_set_cis_pointer(s, 2, CYW43455_CIS_FUNC2);

    /* Function zero and function one use 64-byte blocks initially. */
    regs[SDIO_FBR_BLOCK_SIZE] = 64;
    regs[SDIO_FBR_SIZE + SDIO_FBR_BLOCK_SIZE] = 64;
    /* Function two is the frame transport and starts at 512 bytes. */
    regs[2 * SDIO_FBR_SIZE + SDIO_FBR_BLOCK_SIZE] = 0;
    regs[2 * SDIO_FBR_SIZE + SDIO_FBR_BLOCK_SIZE + 1] = 2;

    offset = cyw43455_sdio_add_manfid(s, CYW43455_CIS_COMMON);
    regs[offset++] = SDIO_CISTPL_FUNCE;
    regs[offset++] = 4;
    regs[offset++] = 0x00; /* common-extension tuple */
    regs[offset++] = 0x00; /* 512-byte maximum block size */
    regs[offset++] = 0x02;
    regs[offset++] = 0x32; /* 25 Mbit/s encoded transfer speed */
    regs[offset] = SDIO_CISTPL_END;

    cyw43455_sdio_add_function_cis(s, CYW43455_CIS_FUNC1, 512);
    cyw43455_sdio_add_function_cis(s, CYW43455_CIS_FUNC2, 512);
    cyw43455_sdio_init_function3(s);
}

static void cyw43455_sdio_reset_ap_state(CYW43455SDIOState *s)
{
    s->explicit_role = false;
    s->ap_mode = false;
    s->ap_started = false;
    s->ap_peer_associated = false;
    s->ap_channel_configured = false;
    s->ap_hidden = false;
    s->infra = true;
    s->regulatory = false;
    s->ap_beacon_period = CYW43455_BSS_BEACON_PERIOD;
    s->ap_dtim_period = CYW43455_BSS_DTIM_PERIOD;
    s->ap_ssid_len = 0;
    memset(s->ap_ssid, 0, sizeof(s->ap_ssid));
    s->ap_events = 0;
}

static void cyw43455_sdio_reset_state(CYW43455SDIOState *s)
{
    SDState *sd = &s->parent_obj;

    if (s->explicit_role && s->nic) {
        qemu_purge_queued_packets(qemu_get_queue(s->nic));
    }
    timer_del(s->tx_credit_timer);
    timer_del(s->rx_glom_timer);
    timer_del(s->escan_timer);
    timer_del(s->fws_timer);
    if (s->fws_migration_blocker) {
        migrate_del_blocker(&s->fws_migration_blocker);
    }
    s->fws_negotiated = false;
    s->fws_map_sent = false;
    s->fws_bcmc_sent = false;
    s->fws_if_open = true;
    s->fws_if_pending = 0;
    s->fws_if_reopen_pending = false;
    s->fws_status_head = 0;
    s->fws_status_count = 0;
    s->fws_retiring_count = 0;
    memset(s->fws_retiring_tags, 0, sizeof(s->fws_retiring_tags));
    s->fws_map_due_ms = -1;
    s->fws_credit_due_ms = -1;
    memset(s->fws_event_mask, 0, sizeof(s->fws_event_mask));
    s->fws_ac_available = 0;
    s->fws_bcmc_available = 0;
    memset(s->fws_credit_pending, 0, sizeof(s->fws_credit_pending));
    memset(s->fws_hanger_active, 0, sizeof(s->fws_hanger_active));
    memset(s->fws_status, 0, sizeof(s->fws_status));
    cyw43455_sdio_init_registers(s);
    memset(s->wrapper_ioctl, 0, sizeof(s->wrapper_ioctl));
    memset(s->wrapper_reset, 0, sizeof(s->wrapper_reset));
    s->armcr4_bankidx = 0;
    memset(s->armcr4_ram, 0, sizeof(s->armcr4_ram));
    s->sdio_intstatus = 0;
    s->sdio_hostintmask = 0;
    s->sdio_tosbmailbox = 0;
    s->sdio_tohostmailbox = 0;
    s->sdio_tosbmailboxdata = 0;
    s->sdio_tohostmailboxdata = 0;
    memset(s->f2_tx_frame, 0, sizeof(s->f2_tx_frame));
    memset(s->f2_rx_frame, 0, sizeof(s->f2_rx_frame));
    memset(s->f2_rx_pending_frame, 0, sizeof(s->f2_rx_pending_frame));
    s->f2_tx_len = 0;
    s->f2_rx_len = 0;
    s->f2_rx_pos = 0;
    s->f2_rx_pending_len = 0;
    s->f2_rx_seq = 0;
    s->rx_glom_count = 0;
    s->rx_glom_align = 4;
    s->rx_glom_len = 0;
    s->rx_glom_ready = false;
    s->rx_glom_super_pending = false;
    memset(s->rx_glom_frame, 0, sizeof(s->rx_glom_frame));
    memset(s->rx_glom_lengths, 0, sizeof(s->rx_glom_lengths));
    s->tx_credit_seq = 0;
    s->tx_credit_limit = s->tx_credit_window;
    s->tx_credit_pending = false;
    s->tx_credit_update_pending = false;
    s->rx_data_enabled = false;
    s->link_event_pending = false;
    s->link_event_sent = false;
    s->link_event_up = true;
    s->firmware_connected = false;
    s->backend_link_events_armed = false;
    cyw43455_sdio_reset_ap_state(s);
    s->association_requested = false;
    s->link_ssid_pending = false;
    s->escan_event_phase = CYW43455_ESCAN_EVENT_NONE;
    s->escan_event_ready = false;
    s->escan_sync_id = 0;
    s->chanspec = s->ap_chanspec;
    s->survey_duration_ms = 0;
    s->survey_active = false;
    memcpy(s->current_mac, s->conf.macaddr.a, ETH_ALEN);
    if (s->nic) {
        qemu_format_nic_info_str(qemu_get_queue(s->nic), s->current_mac);
    }
    memset(s->multicast, 0, sizeof(s->multicast));
    s->multicast_count = 0;
    memset(s->arp_hostip, 0, sizeof(s->arp_hostip));
    s->arp_hostip_count = 0;
    s->arp_mode = 0;
    memset(s->nd_hostip, 0, sizeof(s->nd_hostip));
    s->nd_hostip_count = 0;
    s->pm2_sleep_ret = 0;
    s->power_mode = CYW43455_PM_OFF;
    cyw43455_sdio_reset_country(s);
    s->obss_coex = CYW43455_OBSS_COEX_OFF;
    s->qtxpower = CYW43455_QTXPOWER_DEFAULT_QDBM;
    s->mfp_mode = CYW43455_MFP_NONE;
    cyw43455_sdio_pfn_clear(s);
    memset(s->pfn_scan_mac, 0, sizeof(s->pfn_scan_mac));
    s->pfn_scan_mac_flags = 0;
    s->pfn_enabled = false;
    s->tdls_enabled = false;
    s->roam_off = false;
    s->bcn_timeout = 0;
    s->roam_trigger = 0;
    s->roam_delta = 0;
    s->roam_trigger_5g = 0;
    s->roam_delta_5g = 0;
    s->tx_bytes = 0;
    s->rx_bytes = 0;
    s->tx_multicast_bytes = 0;
    s->rx_multicast_bytes = 0;
    s->tx_packets = 0;
    s->rx_packets = 0;
    s->tx_multicast_packets = 0;
    s->rx_multicast_packets = 0;
    s->association_time_ms = -1;
    s->arp_offload = false;
    s->nd_offload = false;
    s->allmulti = false;
    s->promiscuous = false;
    s->transfer_addr = 0;
    s->transfer_remaining = 0;
    s->transfer_func = 0;
    s->transfer_write = false;
    s->transfer_increment = false;
    s->selected = false;
    sd->dat_lines = 0xf;
    sd->cmd_line = true;
    cyw43455_sdio_update_irq(s);
}

static uint8_t cyw43455_sdio_read_reg(CYW43455SDIOState *s,
                                      unsigned int function,
                                      uint32_t address)
{
    if (function == 1 && address >= CYW43455_SB_ACCESS_START &&
        address < CYW43455_SB_ACCESS_END) {
        uint32_t backplane_address = cyw43455_sdio_backplane_window(s) |
                                     (address & CYW43455_SB_OFFSET_MASK);

        return cyw43455_sdio_backplane_readb(s, backplane_address);
    }

    return cyw43455_sdio_func_regs(s, function)[address];
}

static void cyw43455_sdio_write_reg(CYW43455SDIOState *s,
                                    unsigned int function,
                                    uint32_t address, uint8_t value)
{
    uint8_t *regs = cyw43455_sdio_func_regs(s, function);

    if (function != 0) {
        if (function == 1 && address >= CYW43455_SB_ACCESS_START &&
            address < CYW43455_SB_ACCESS_END) {
            uint32_t backplane_address = cyw43455_sdio_backplane_window(s) |
                                         (address & CYW43455_SB_OFFSET_MASK);

            cyw43455_sdio_backplane_writeb(s, backplane_address, value);
            return;
        }
        if (function == 1 && address == CYW43455_CHIPCLKCSR) {
            /*
             * The clock requests complete immediately in this transport
             * model.  Availability bits are read-only status, rather than
             * ordinary bytes that the guest can overwrite.
             */
            regs[address] = value & CYW43455_CLKCSR_CONTROL_MASK;
            if (value & (CYW43455_ALP_AVAIL_REQ | CYW43455_FORCE_ALP)) {
                regs[address] |= CYW43455_ALP_AVAIL;
            }
            if (value & (CYW43455_HT_AVAIL_REQ | CYW43455_FORCE_HT)) {
                regs[address] |= CYW43455_ALP_AVAIL | CYW43455_HT_AVAIL;
            }
            return;
        }
        regs[address] = value;
        return;
    }

    switch (address) {
    case SDIO_CCCR_IO_ENABLE:
        value &= CYW43455_SDIO_FUNC_MASK;
        regs[SDIO_CCCR_IO_ENABLE] = value;
        /* The model has no power-up latency, so functions are ready now. */
        regs[SDIO_CCCR_IO_READY] = value;
        cyw43455_sdio_flush_queued_packets(s);
        break;
    case SDIO_CCCR_INT_ENABLE:
        regs[address] = value & CYW43455_SDIO_INT_MASK;
        cyw43455_sdio_update_irq(s);
        break;
    case SDIO_CCCR_INT_PENDING:
        break;
    case SDIO_CCCR_ABORT:
        if (value & BIT(3)) {
            cyw43455_sdio_reset_state(s);
        } else {
            regs[address] = value & 0x7;
        }
        break;
    case SDIO_CCCR_BUS_IF:
        regs[address] = value & 0x83;
        break;
    case SDIO_CCCR_SPEED:
        regs[address] = 0x01 | (value & 0x02);
        break;
    case SDIO_CCCR_REV:
    case SDIO_CCCR_SD_REV:
    case SDIO_CCCR_IO_READY:
    case SDIO_CCCR_CAPS:
    case SDIO_CCCR_CIS_PTR ... SDIO_CCCR_CIS_PTR + 2:
    case SDIO_CCCR_POWER:
        break;
    default:
        /* Includes FBR block sizes and Broadcom's vendor CCCR range. */
        regs[address] = value;
        break;
    }
}

static size_t cyw43455_sdio_response(uint8_t *response, size_t response_size,
                                     uint32_t value)
{
    if (response_size < sizeof(value)) {
        return 0;
    }
    stl_be_p(response, value);
    return sizeof(value);
}

static size_t cyw43455_sdio_do_command(SDState *sd, SDRequest *request,
                                       uint8_t *response,
                                       size_t response_size)
{
    CYW43455SDIOState *s = CYW43455_SDIO(sd);
    uint32_t argument = request->arg;
    uint32_t address;
    uint32_t count;
    uint32_t status = 0;
    unsigned int function;
    uint8_t value = 0;

    switch (request->cmd) {
    case 0: /* GO_IDLE_STATE */
        cyw43455_sdio_reset_state(s);
        return 0;
    case 5: /* IO_SEND_OP_COND (R4) */
        status = SDIO_R4_READY |
                 (CYW43455_SDIO_NUM_FUNCS << SDIO_R4_NUM_FUNCS_SHIFT) |
                 CYW43455_SDIO_OCR;
        return cyw43455_sdio_response(response, response_size, status);
    case 3: /* SEND_RELATIVE_ADDR (R6) */
        status = CYW43455_SDIO_RCA << 16;
        return cyw43455_sdio_response(response, response_size, status);
    case 7: /* SELECT/DESELECT_CARD (R1) */
        s->selected = (argument >> 16) == CYW43455_SDIO_RCA;
        return cyw43455_sdio_response(response, response_size, 0);
    case 13: /* SEND_STATUS (R1) */
        return cyw43455_sdio_response(response, response_size, 0);
    case 52: /* IO_RW_DIRECT (R5) */
        function = extract32(argument, SDIO_CMD52_FUNC_SHIFT, 3);
        address = extract32(argument, SDIO_CMD52_ADDR_SHIFT, 17);
        if (function > CYW43455_SDIO_NUM_FUNCS) {
            status = SDIO_R5_FUNCTION_NUMBER;
        } else if (address >= CYW43455_SDIO_ADDR_SPACE_SIZE) {
            status = SDIO_R5_OUT_OF_RANGE;
        } else {
            if (argument & SDIO_CMD52_WRITE) {
                cyw43455_sdio_write_reg(s, function, address, argument);
                value = argument & SDIO_CMD52_RAW ?
                        cyw43455_sdio_read_reg(s, function, address) :
                        extract32(argument, 0, 8);
            } else {
                value = cyw43455_sdio_read_reg(s, function, address);
            }
            status = value;
        }
        return cyw43455_sdio_response(response, response_size, status);
    case 53: /* IO_RW_EXTENDED (R5) */
        function = extract32(argument, SDIO_CMD53_FUNC_SHIFT, 3);
        address = extract32(argument, SDIO_CMD53_ADDR_SHIFT, 17);
        if (function > CYW43455_SDIO_NUM_FUNCS) {
            status = SDIO_R5_FUNCTION_NUMBER;
        } else if (address >= CYW43455_SDIO_ADDR_SPACE_SIZE) {
            status = SDIO_R5_OUT_OF_RANGE;
        } else {
            count = extract32(argument, 0, 9);
            count = count ? count : 512;
            if (argument & SDIO_CMD53_BLOCK_MODE) {
                uint32_t base = function * SDIO_FBR_SIZE;
                uint32_t block_size;

                block_size = s->regs[0][base + SDIO_FBR_BLOCK_SIZE];
                block_size |= s->regs[0][base + SDIO_FBR_BLOCK_SIZE + 1]
                              << 8;
                if (block_size == 0) {
                    block_size = 512;
                }
                count *= block_size;
            }
            s->transfer_func = function;
            s->transfer_addr = address;
            s->transfer_remaining = count;
            s->transfer_write = argument & SDIO_CMD53_WRITE;
            s->transfer_increment = argument & SDIO_CMD53_INCREMENT;
            if (function == 2 && !s->transfer_write) {
                uint32_t first_word = UINT32_MAX;

                if (s->f2_rx_pos <= s->f2_rx_len &&
                    s->f2_rx_len - s->f2_rx_pos >= sizeof(first_word)) {
                    first_word = ldl_le_p(s->f2_rx_frame + s->f2_rx_pos);
                }
                trace_cyw43455_sdio_rx_read(count, s->f2_rx_len,
                                            s->f2_rx_pos, first_word);
            }
        }
        return cyw43455_sdio_response(response, response_size, status);
    default:
        /* Unsupported commands time out, as they do on an SDIO-only card. */
        return 0;
    }
}

static size_t cyw43455_sdio_read_data(SDState *sd, void *buffer, size_t length)
{
    CYW43455SDIOState *s = CYW43455_SDIO(sd);
    uint8_t *data = buffer;
    size_t i;

    for (i = 0; i < length; i++) {
        if (!s->transfer_write && s->transfer_remaining) {
            if (s->transfer_func == 2) {
                if (s->f2_rx_len) {
                    data[i] = s->f2_rx_pos < s->f2_rx_len ?
                              s->f2_rx_frame[s->f2_rx_pos] : 0;
                    s->f2_rx_pos++;
                } else {
                    /* An empty SDPCM FIFO is the all-zero end marker. */
                    data[i] = 0;
                }
            } else {
                data[i] = cyw43455_sdio_read_reg(s, s->transfer_func,
                                                 s->transfer_addr);
            }
            s->transfer_remaining--;
            if (s->transfer_increment &&
                s->transfer_addr + 1 < CYW43455_SDIO_ADDR_SPACE_SIZE) {
                s->transfer_addr++;
            }
        } else {
            data[i] = 0xff;
        }
    }
    if (!s->transfer_write && s->transfer_func == 2 &&
        !s->transfer_remaining && s->f2_rx_len &&
        s->f2_rx_pos >= s->f2_rx_len) {
        cyw43455_sdio_fws_status_read(s);
        s->f2_rx_len = 0;
        s->f2_rx_pos = 0;
        cyw43455_sdio_advance_rx(s);
    }
    return length;
}

static size_t cyw43455_sdio_write_data(SDState *sd, const void *buffer,
                                       size_t length)
{
    CYW43455SDIOState *s = CYW43455_SDIO(sd);
    const uint8_t *data = buffer;
    size_t i;

    for (i = 0; i < length; i++) {
        if (s->transfer_write && s->transfer_remaining) {
            if (s->transfer_func == 2 &&
                s->f2_tx_len < sizeof(s->f2_tx_frame)) {
                s->f2_tx_frame[s->f2_tx_len++] = data[i];
            }
            cyw43455_sdio_write_reg(s, s->transfer_func,
                                    s->transfer_addr, data[i]);
            s->transfer_remaining--;
            if (s->transfer_increment &&
                s->transfer_addr + 1 < CYW43455_SDIO_ADDR_SPACE_SIZE) {
                s->transfer_addr++;
            }
            if (s->transfer_func == 2 && !s->transfer_remaining) {
                /* Linux may split a frame into block and byte CMD53 writes. */
                if (s->f2_tx_len >= CYW43455_SDPCM_HW_HEADER_LEN) {
                    uint16_t frame_len = lduw_le_p(s->f2_tx_frame);
                    uint16_t checksum = lduw_le_p(s->f2_tx_frame + 2);

                    if ((uint16_t)~frame_len != checksum ||
                        frame_len < CYW43455_SDPCM_HEADER_LEN ||
                        frame_len > sizeof(s->f2_tx_frame)) {
                        s->f2_tx_len = 0;
                    } else if (frame_len <= s->f2_tx_len) {
                        cyw43455_sdio_process_tx_frame(s);
                        s->f2_tx_len = 0;
                    }
                }
            }
        }
    }
    return length;
}

static bool cyw43455_sdio_receive_ready(SDState *sd)
{
    CYW43455SDIOState *s = CYW43455_SDIO(sd);

    return s->transfer_write && s->transfer_remaining;
}

static bool cyw43455_sdio_data_ready(SDState *sd)
{
    CYW43455SDIOState *s = CYW43455_SDIO(sd);

    return !s->transfer_write && s->transfer_remaining;
}

static bool cyw43455_sdio_get_inserted(SDState *sd)
{
    return true;
}

static bool cyw43455_sdio_get_readonly(SDState *sd)
{
    return false;
}

static uint8_t cyw43455_sdio_get_dat_lines(SDState *sd)
{
    CYW43455SDIOState *s = CYW43455_SDIO(sd);

    /* In-band SDIO interrupts pull DAT1 low. */
    return cyw43455_sdio_card_irq_level(s) ? 0xd : 0xf;
}

static bool cyw43455_sdio_get_cmd_line(SDState *sd)
{
    return true;
}

static void cyw43455_sdio_set_voltage(SDState *sd, uint16_t millivolts)
{
}

static void cyw43455_sdio_reset(DeviceState *device)
{
    cyw43455_sdio_reset_state(CYW43455_SDIO(device));
}

static bool cyw43455_sdio_can_receive(NetClientState *nc)
{
    CYW43455SDIOState *s = qemu_get_nic_opaque(nc);

    /* Drop disconnected input instead of replaying it after association. */
    return !cyw43455_sdio_link_available(s) ||
           cyw43455_sdio_rx_ready(s) ||
           (s->arp_offload &&
            (s->arp_mode & CYW43455_ARP_OL_AGENT) &&
            s->arp_hostip_count) ||
           (s->nd_offload && s->nd_hostip_count);
}

static bool cyw43455_sdio_arp_offload(CYW43455SDIOState *s,
                                      const uint8_t *buffer, size_t size)
{
    const uint8_t *arp;
    const uint8_t *target_ip;
    uint8_t reply[60] = { };
    uint8_t *reply_arp = reply + ETH_HLEN;
    unsigned int i;

    if (!s->arp_offload || !(s->arp_mode & CYW43455_ARP_OL_AGENT) ||
        size < ETH_HLEN + 28 || lduw_be_p(buffer + 12) != ETH_P_ARP) {
        return false;
    }

    arp = buffer + ETH_HLEN;
    if (lduw_be_p(arp) != 1 || lduw_be_p(arp + 2) != ETH_P_IP ||
        arp[4] != ETH_ALEN || arp[5] != sizeof(uint32_t) ||
        lduw_be_p(arp + 6) != 1) {
        return false;
    }

    target_ip = arp + 24;
    for (i = 0; i < s->arp_hostip_count; i++) {
        if (!memcmp(target_ip, s->arp_hostip[i], sizeof(uint32_t))) {
            break;
        }
    }
    if (i == s->arp_hostip_count) {
        return false;
    }

    memcpy(reply, arp + 8, ETH_ALEN);
    memcpy(reply + ETH_ALEN, s->current_mac, ETH_ALEN);
    stw_be_p(reply + 2 * ETH_ALEN, ETH_P_ARP);
    stw_be_p(reply_arp, 1);
    stw_be_p(reply_arp + 2, ETH_P_IP);
    reply_arp[4] = ETH_ALEN;
    reply_arp[5] = sizeof(uint32_t);
    stw_be_p(reply_arp + 6, 2);
    memcpy(reply_arp + 8, s->current_mac, ETH_ALEN);
    memcpy(reply_arp + 14, target_ip, sizeof(uint32_t));
    memcpy(reply_arp + 18, arp + 8, ETH_ALEN);
    memcpy(reply_arp + 24, arp + 14, sizeof(uint32_t));

    qemu_send_packet(qemu_get_queue(s->nic), reply, sizeof(reply));
    trace_cyw43455_sdio_arp_reply(target_ip[0], target_ip[1],
                                  target_ip[2], target_ip[3]);
    return true;
}

static uint16_t cyw43455_sdio_icmp6_checksum(const uint8_t *source,
                                             const uint8_t *destination,
                                             uint8_t *payload,
                                             uint32_t payload_len)
{
    uint8_t pseudo[40] = { };
    uint32_t sum;

    memcpy(pseudo, source, 16);
    memcpy(pseudo + 16, destination, 16);
    stl_be_p(pseudo + 32, payload_len);
    pseudo[39] = CYW43455_ICMP6_NEXT_HEADER;
    sum = net_checksum_add(sizeof(pseudo), pseudo);
    sum += net_checksum_add(payload_len, payload);
    return net_checksum_finish(sum);
}

static bool cyw43455_sdio_nd_offload(CYW43455SDIOState *s,
                                     const uint8_t *buffer, size_t size)
{
    static const uint8_t zero_ip[16];
    const uint8_t *ip6;
    const uint8_t *icmp6;
    const uint8_t *target_ip;
    uint8_t reply[ETH_HLEN + 40 + CYW43455_ND_PAYLOAD_LEN] = { };
    uint8_t *reply_ip6 = reply + ETH_HLEN;
    uint8_t *reply_icmp6 = reply_ip6 + 40;
    uint16_t payload_len;
    unsigned int i;

    if (!s->nd_offload ||
        size < ETH_HLEN + 40 + 24 ||
        lduw_be_p(buffer + 12) != ETH_P_IPV6) {
        return false;
    }

    ip6 = buffer + ETH_HLEN;
    payload_len = lduw_be_p(ip6 + 4);
    if ((ip6[0] >> 4) != 6 || !memcmp(ip6 + 8, zero_ip, sizeof(zero_ip)) ||
        ip6[6] != CYW43455_ICMP6_NEXT_HEADER || ip6[7] != 255 ||
        payload_len < 24 || size < ETH_HLEN + 40 + payload_len) {
        return false;
    }

    icmp6 = ip6 + 40;
    if (icmp6[0] != CYW43455_ICMP6_NS || icmp6[1] ||
        cyw43455_sdio_icmp6_checksum(ip6 + 8, ip6 + 24,
                                     (uint8_t *)icmp6, payload_len)) {
        return false;
    }

    target_ip = icmp6 + 8;
    for (i = 0; i < s->nd_hostip_count; i++) {
        if (!memcmp(target_ip, s->nd_hostip[i], sizeof(s->nd_hostip[0]))) {
            break;
        }
    }
    if (i == s->nd_hostip_count) {
        return false;
    }

    memcpy(reply, buffer + ETH_ALEN, ETH_ALEN);
    memcpy(reply + ETH_ALEN, s->current_mac, ETH_ALEN);
    stw_be_p(reply + 2 * ETH_ALEN, ETH_P_IPV6);
    stl_be_p(reply_ip6, 6U << 28);
    stw_be_p(reply_ip6 + 4, CYW43455_ND_PAYLOAD_LEN);
    reply_ip6[6] = CYW43455_ICMP6_NEXT_HEADER;
    reply_ip6[7] = 255;
    memcpy(reply_ip6 + 8, target_ip, 16);
    memcpy(reply_ip6 + 24, ip6 + 8, 16);

    reply_icmp6[0] = CYW43455_ICMP6_NA;
    stl_be_p(reply_icmp6 + 4, BIT(30) | BIT(29));
    memcpy(reply_icmp6 + 8, target_ip, 16);
    reply_icmp6[24] = 2; /* target link-layer address */
    reply_icmp6[25] = 1; /* option length in eight-byte units */
    memcpy(reply_icmp6 + 26, s->current_mac, ETH_ALEN);
    stw_be_p(reply_icmp6 + 2,
             cyw43455_sdio_icmp6_checksum(reply_ip6 + 8, reply_ip6 + 24,
                                          reply_icmp6,
                                          CYW43455_ND_PAYLOAD_LEN));

    qemu_send_packet(qemu_get_queue(s->nic), reply, sizeof(reply));
    trace_cyw43455_sdio_nd_reply(target_ip[12], target_ip[13],
                                 target_ip[14], target_ip[15]);
    return true;
}

static bool cyw43455_sdio_accept_packet(CYW43455SDIOState *s,
                                        const uint8_t *buffer, size_t size)
{
    static const uint8_t broadcast[ETH_ALEN] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    };
    const uint8_t *destination = buffer;
    unsigned int i;

    if (size < ETH_ALEN) {
        return false;
    }
    if (s->promiscuous ||
        !memcmp(destination, s->current_mac, ETH_ALEN) ||
        !memcmp(destination, broadcast, ETH_ALEN)) {
        return true;
    }
    if (!(destination[0] & 1)) {
        return false;
    }
    if (s->allmulti) {
        return true;
    }
    for (i = 0; i < s->multicast_count; i++) {
        if (!memcmp(destination, s->multicast[i], ETH_ALEN)) {
            return true;
        }
    }
    return false;
}

static void cyw43455_sdio_emit_rx_glom(CYW43455SDIOState *s)
{
    uint8_t *frame = s->f2_rx_frame;
    uint32_t head_len = QEMU_ALIGN_UP(CYW43455_SDPCM_HEADER_LEN,
                                     s->rx_glom_align);
    uint32_t offset = head_len;
    uint32_t descriptor_len = CYW43455_SDPCM_HEADER_LEN +
                              2 * s->rx_glom_count;
    unsigned int i;

    assert(s->rx_glom_count && s->rx_glom_ready);
    timer_del(s->rx_glom_timer);
    s->rx_glom_ready = false;
    if (s->rx_glom_count == 1) {
        /* Sparse traffic keeps the ordinary data-channel framing. */
        s->f2_rx_len = s->rx_glom_len - head_len;
        memcpy(frame, s->rx_glom_frame + head_len,
               s->f2_rx_len);
        frame[4] = s->f2_rx_seq++;
        frame[9] = s->tx_credit_limit;
        s->rx_glom_count = 0;
        s->rx_glom_len = 0;
    } else {
        memset(frame, 0, QEMU_ALIGN_UP(descriptor_len, 4));
        stw_le_p(frame, descriptor_len);
        stw_le_p(frame + 2, (uint16_t)~descriptor_len);
        frame[4] = s->f2_rx_seq++;
        frame[5] = CYW43455_SDPCM_GLOM_CHANNEL | 0x80;
        frame[7] = CYW43455_SDPCM_HEADER_LEN;
        frame[9] = s->tx_credit_limit;
        stw_le_p(s->rx_glom_frame, s->rx_glom_len);
        stw_le_p(s->rx_glom_frame + 2, (uint16_t)~s->rx_glom_len);
        s->rx_glom_frame[4] = s->f2_rx_seq;
        s->rx_glom_frame[5] = CYW43455_SDPCM_GLOM_CHANNEL;
        s->rx_glom_frame[7] = head_len;
        s->rx_glom_frame[9] = s->tx_credit_limit;
        for (i = 0; i < s->rx_glom_count; i++) {
            stw_le_p(frame + CYW43455_SDPCM_HEADER_LEN + 2 * i,
                     s->rx_glom_lengths[i]);
            s->rx_glom_frame[offset + 4] = s->f2_rx_seq++;
            s->rx_glom_frame[offset + 9] = s->tx_credit_limit;
            offset += s->rx_glom_lengths[i] -
                      (i == 0 ? head_len : 0);
        }
        s->f2_rx_len = QEMU_ALIGN_UP(descriptor_len, 4);
        s->rx_glom_super_pending = true;
        trace_cyw43455_sdio_rx_glom(s->rx_glom_count, s->rx_glom_len, true);
    }
    s->tx_credit_update_pending = false;
    s->f2_rx_pos = 0;
    s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
    cyw43455_sdio_update_irq(s);
}

static void cyw43455_sdio_rx_glom_timeout(void *opaque)
{
    CYW43455SDIOState *s = opaque;

    if (s->rx_glom_count) {
        s->rx_glom_ready = true;
        cyw43455_sdio_advance_rx(s);
    }
}

static ssize_t cyw43455_sdio_receive(NetClientState *nc,
                                     const uint8_t *buffer, size_t size)
{
    CYW43455SDIOState *s = qemu_get_nic_opaque(nc);
    uint8_t *frame = s->f2_rx_frame;
    size_t frame_len = CYW43455_SDPCM_HEADER_LEN +
                       CYW43455_BCDC_DATA_HEADER_LEN + size;
    size_t stored_len;

    if (!cyw43455_sdio_link_available(s)) {
        return size;
    }
    if (s->ap_mode && (size < ETH_HLEN ||
        memcmp(buffer + ETH_ALEN, cyw43455_sdio_peer_mac, ETH_ALEN))) {
        trace_cyw43455_sdio_ap_drop(false, 2, size);
        return size;
    }
    if (cyw43455_sdio_arp_offload(s, buffer, size)) {
        return size;
    }
    if (cyw43455_sdio_nd_offload(s, buffer, size)) {
        return size;
    }
    if (frame_len > sizeof(s->f2_rx_frame)) {
        trace_cyw43455_sdio_rx_dropped((uint32_t)size);
        return size;
    }
    if (!cyw43455_sdio_rx_ready(s)) {
        return 0;
    }
    if (!cyw43455_sdio_accept_packet(s, buffer, size)) {
        trace_cyw43455_sdio_rx_filtered((uint32_t)size,
                                        size >= ETH_ALEN && (buffer[0] & 1));
        return size;
    }

    stored_len = QEMU_ALIGN_UP(frame_len, sizeof(uint32_t));
    if (s->rx_glom_max_frames > 1) {
        uint32_t head_len = QEMU_ALIGN_UP(CYW43455_SDPCM_HEADER_LEN,
                                         s->rx_glom_align);
        uint32_t offset = s->rx_glom_count ? s->rx_glom_len :
                                           head_len;

        stored_len = QEMU_ALIGN_UP(frame_len, s->rx_glom_align);

        if (QEMU_ALIGN_UP(offset + stored_len, 512) >
            sizeof(s->rx_glom_frame)) {
            if (s->rx_glom_count) {
                s->rx_glom_ready = true;
                cyw43455_sdio_advance_rx(s);
                return 0;
            }
            /* An individual large packet falls back to ordinary framing. */
        } else {
            if (!s->rx_glom_count) {
                memset(s->rx_glom_frame, 0, sizeof(s->rx_glom_frame));
                timer_mod(s->rx_glom_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                          s->rx_glom_delay_ms);
            }
            frame = s->rx_glom_frame + offset;
            s->rx_glom_lengths[s->rx_glom_count] = stored_len +
                (s->rx_glom_count == 0 ? head_len : 0);
            s->rx_glom_len = offset + stored_len;
            s->rx_glom_count++;
        }
    }
    memset(frame, 0, stored_len);
    stw_le_p(frame, frame_len);
    stw_le_p(frame + 2, (uint16_t)~frame_len);
    frame[4] = frame == s->f2_rx_frame ? s->f2_rx_seq++ : 0;
    frame[5] = CYW43455_SDPCM_DATA_CHANNEL;
    frame[7] = CYW43455_SDPCM_HEADER_LEN;
    frame[9] = s->tx_credit_limit;
    if (frame == s->f2_rx_frame) {
        s->tx_credit_update_pending = false;
    }
    frame[CYW43455_SDPCM_HEADER_LEN] =
        CYW43455_BCDC_PROTO_VER << 4;
    memcpy(frame + CYW43455_SDPCM_HEADER_LEN +
                   CYW43455_BCDC_DATA_HEADER_LEN,
           buffer, size);

    s->rx_packets++;
    s->rx_bytes += size;
    if (buffer[0] & 1) {
        s->rx_multicast_packets++;
        s->rx_multicast_bytes += size;
    }

    if (frame != s->f2_rx_frame) {
        if (s->rx_glom_count == s->rx_glom_max_frames) {
            s->rx_glom_ready = true;
            cyw43455_sdio_advance_rx(s);
        }
        return size;
    }
    s->f2_rx_len = stored_len;
    s->f2_rx_pos = 0;
    s->sdio_intstatus |= CYW43455_I_HMB_FRAME_IND;
    trace_cyw43455_sdio_rx_data((uint32_t)size, (uint32_t)frame_len,
                                frame[4], frame[9]);
    cyw43455_sdio_update_irq(s);
    return size;
}

static void cyw43455_sdio_link_status_changed(NetClientState *nc)
{
    CYW43455SDIOState *s = qemu_get_nic_opaque(nc);
    bool link_up = !nc->link_down;

    if (s->ap_mode) {
        if (!s->ap_started) {
            return;
        }
        if (!link_up) {
            s->ap_events &= ~CYW43455_AP_EVENT_ASSOC;
            if (s->ap_peer_associated) {
                s->ap_events |= CYW43455_AP_EVENT_DISASSOC;
            }
            s->ap_peer_associated = false;
            s->association_time_ms = -1;
            cyw43455_sdio_discard_uncommitted_rx(s);
        } else if (!s->ap_peer_associated) {
            s->ap_events |= CYW43455_AP_EVENT_ASSOC;
        }
        cyw43455_sdio_advance_rx(s);
        return;
    }
    if (!s->auto_associate || !s->backend_link_events_armed ||
        !s->association_requested) {
        return;
    }

    if (link_up == s->firmware_connected) {
        if (s->link_event_pending && s->link_event_up != link_up) {
            s->link_event_pending = false;
        }
        return;
    }

    s->link_event_up = link_up;
    if (!link_up && !s->rx_glom_super_pending) {
        timer_del(s->rx_glom_timer);
        s->rx_glom_count = 0;
        s->rx_glom_len = 0;
        s->rx_glom_ready = false;
    }
    s->link_ssid_pending = false;
    s->link_event_pending = true;
    cyw43455_sdio_advance_rx(s);
    if (link_up) {
        qemu_flush_queued_packets(nc);
    }
}

static NetClientInfo cyw43455_sdio_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = cyw43455_sdio_can_receive,
    .receive = cyw43455_sdio_receive,
    .link_status_changed = cyw43455_sdio_link_status_changed,
};

static void cyw43455_sdio_realize(DeviceState *device, Error **errp)
{
    static const MACAddr zero_mac;
    CYW43455SDIOState *s = CYW43455_SDIO(device);
    BusState *bus = qdev_get_parent_bus(device);
    uint8_t bandwidth_mhz;
    uint8_t control_channel;

    if (bus == NULL || !object_dynamic_cast(OBJECT(bus), TYPE_SD_BUS)) {
        error_setg(errp, "CYW43455 SDIO endpoint requires an SD bus");
        return;
    }
    if (s->hardware_profile > CYW43455_SDIO_PROFILE_PI5) {
        error_setg(errp, "hardware-profile must be 0 (Pi 400) or 1 (Pi 5)");
        return;
    }
    if (s->tx_credit_window < 2 ||
        s->tx_credit_window > CYW43455_TX_CREDIT_WINDOW_MAX) {
        error_setg(errp, "tx-credit-window must be between 2 and %u",
                   CYW43455_TX_CREDIT_WINDOW_MAX);
        return;
    }
    if (!s->rx_glom_max_frames ||
        s->rx_glom_max_frames > CYW43455_RX_GLOM_MAX ||
        s->rx_glom_delay_ms > 1000) {
        error_setg(errp, "rx-glom-max-frames must be 1..%u and "
                   "rx-glom-delay-ms must be 0..1000", CYW43455_RX_GLOM_MAX);
        return;
    }
    if (s->escan_event_delay_ms > 1000) {
        error_setg(errp, "escan-event-delay-ms must be 0..1000");
        return;
    }
    if (!s->fws_status_batch_max ||
        s->fws_status_batch_max > CYW43455_FWS_STATUS_BATCH_MAX) {
        error_setg(errp, "fws-status-batch-max must be 1..%u",
                   CYW43455_FWS_STATUS_BATCH_MAX);
        return;
    }
    if (!s->fws_credit_budget || s->fws_credit_budget > 8 ||
        s->fws_startup_delay_ms > 1000 || s->fws_status_delay_ms > 1000 ||
        s->fws_credit_delay_ms > 1000) {
        error_setg(errp, "fws-credit-budget must be 1..8 and FWS delays "
                   "must be 0..1000 milliseconds");
        return;
    }
    if (!cyw43455_sdio_chanspec_info(s->ap_chanspec, &control_channel,
                                     &bandwidth_mhz)) {
        error_setg(errp, "unsupported AP chanspec 0x%04x",
                   s->ap_chanspec);
        return;
    }

    s->tx_credit_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                      cyw43455_sdio_emit_tx_credit, s);
    s->rx_glom_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                    cyw43455_sdio_rx_glom_timeout, s);
    s->escan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                  cyw43455_sdio_escan_timeout, s);
    s->fws_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                cyw43455_sdio_fws_timeout, s);

    if (!memcmp(&s->conf.macaddr, &zero_mac, sizeof(zero_mac))) {
        memcpy(s->conf.macaddr.a, cyw43455_sdio_default_mac,
               sizeof(s->conf.macaddr.a));
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&cyw43455_sdio_net_info, &s->conf,
                          object_get_typename(OBJECT(device)), device->id,
                          &device->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);

    cyw43455_sdio_reset(device);
    sdbus_set_inserted(SD_BUS(bus), true);
    sdbus_set_readonly(SD_BUS(bus), false);
}

static void cyw43455_sdio_unrealize(DeviceState *device)
{
    CYW43455SDIOState *s = CYW43455_SDIO(device);
    BusState *bus = qdev_get_parent_bus(device);

    if (bus != NULL) {
        sdbus_set_card_irq(SD_BUS(bus), false);
        sdbus_set_inserted(SD_BUS(bus), false);
    }
    timer_free(s->tx_credit_timer);
    s->tx_credit_timer = NULL;
    timer_free(s->rx_glom_timer);
    s->rx_glom_timer = NULL;
    timer_free(s->escan_timer);
    s->escan_timer = NULL;
    timer_free(s->fws_timer);
    s->fws_timer = NULL;
    s->fws_retiring_count = 0;
    memset(s->fws_retiring_tags, 0, sizeof(s->fws_retiring_tags));
    if (s->fws_migration_blocker) {
        migrate_del_blocker(&s->fws_migration_blocker);
    }
    qemu_del_nic(s->nic);
    s->nic = NULL;
}

static int cyw43455_sdio_post_load(void *opaque, int version_id)
{
    CYW43455SDIOState *s = opaque;
    uint8_t bandwidth_mhz;
    uint8_t control_channel;
    unsigned int i;

    if (s->fws_migration_blocker) {
        return -EINVAL;
    }

    if (version_id < 29 &&
        s->hardware_profile != CYW43455_SDIO_PROFILE_PI400) {
        return -EINVAL;
    }
    if (version_id < 30) {
        cyw43455_sdio_reset_ap_state(s);
        /* The original station stream could not contain a five-GHz BSS. */
        if ((s->chanspec | s->ap_chanspec) & CYW43455_CHANSPEC_BAND_MASK) {
            return -EINVAL;
        }
    }
    if (version_id < 10) {
        cyw43455_sdio_init_function3(s);
    }
    if (version_id < 11) {
        s->link_event_up = true;
        s->firmware_connected = s->link_event_sent;
        s->backend_link_events_armed = s->link_event_sent;
    }
    if (version_id < 12) {
        memcpy(s->current_mac, s->conf.macaddr.a, ETH_ALEN);
    }
    if (version_id < 13) {
        memset(s->arp_hostip, 0, sizeof(s->arp_hostip));
        s->arp_hostip_count = 0;
        s->arp_mode = 0;
        s->arp_offload = false;
    }
    if (version_id < 14) {
        memset(s->nd_hostip, 0, sizeof(s->nd_hostip));
        s->nd_hostip_count = 0;
        s->nd_offload = false;
    }
    if (version_id < 15) {
        s->tx_bytes = 0;
        s->rx_bytes = 0;
        s->tx_multicast_bytes = 0;
        s->rx_multicast_bytes = 0;
        s->tx_packets = 0;
        s->rx_packets = 0;
        s->tx_multicast_packets = 0;
        s->rx_multicast_packets = 0;
        s->association_time_ms = s->firmware_connected ?
            qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) : -1;
    }
    if (version_id < 16) {
        s->escan_event_phase = CYW43455_ESCAN_EVENT_NONE;
        s->escan_sync_id = 0;
    }
    if (version_id < 17) {
        s->chanspec = CYW43455_CHANSPEC_2G_CH1_20MHZ;
        s->survey_duration_ms = 0;
        s->survey_active = false;
    }
    if (version_id < 19) {
        s->power_mode = CYW43455_PM_OFF;
    }
    if (version_id < 20) {
        s->obss_coex = CYW43455_OBSS_COEX_OFF;
    }
    if (version_id < 21) {
        s->qtxpower = CYW43455_QTXPOWER_DEFAULT_QDBM;
    }
    if (version_id < 22) {
        s->mfp_mode = CYW43455_MFP_NONE;
    }
    if (version_id < 23) {
        cyw43455_sdio_pfn_clear(s);
        memset(s->pfn_scan_mac, 0, sizeof(s->pfn_scan_mac));
        s->pfn_scan_mac_flags = 0;
        s->pfn_enabled = false;
    }
    if (version_id < 24) {
        s->tdls_enabled = false;
    }
    if (version_id < 25) {
        s->roam_off = false;
    }
    if (version_id < 26) {
        s->bcn_timeout = 0;
    }
    if (version_id < 27) {
        s->roam_trigger = 0;
        s->roam_delta = 0;
    }
    if (version_id < 28) {
        s->rx_glom_align = 4;
        /* Older streams retained the last completed TX frame in this buffer. */
        if (!s->transfer_write || s->transfer_func != 2 ||
            !s->transfer_remaining) {
            s->f2_tx_len = 0;
        }
        s->tx_credit_limit = s->tx_credit_seq + s->tx_credit_window;
        s->tx_credit_update_pending = false;
        s->association_requested = s->firmware_connected ||
                                   (s->link_event_pending && s->link_event_up);
        s->link_ssid_pending = false;
        s->rx_glom_count = 0;
        s->rx_glom_len = 0;
        s->rx_glom_ready = false;
        s->rx_glom_super_pending = false;
    }
    if (version_id < 31) {
        memset(s->armcr4_ram, 0, sizeof(s->armcr4_ram));
        cyw43455_sdio_reset_country(s);
        s->roam_trigger_5g = s->roam_trigger;
        s->roam_delta_5g = s->roam_delta;
        s->escan_event_ready = s->escan_event_phase !=
                               CYW43455_ESCAN_EVENT_NONE;
        timer_del(s->escan_timer);
    }
    if (s->rx_glom_align < 4 || s->rx_glom_align > 128 ||
        (s->rx_glom_align & (s->rx_glom_align - 1)) ||
        s->rx_glom_count > s->rx_glom_max_frames ||
        s->rx_glom_count > CYW43455_RX_GLOM_MAX ||
        s->rx_glom_len > sizeof(s->rx_glom_frame) ||
        (s->rx_glom_count && s->rx_glom_len < CYW43455_SDPCM_HEADER_LEN) ||
        (!s->rx_glom_count && (s->rx_glom_ready || s->rx_glom_super_pending)) ||
        (s->rx_glom_ready && s->rx_glom_super_pending)) {
        return -EINVAL;
    }
    if (s->rx_glom_count) {
        uint32_t total = 0;

        for (i = 0; i < s->rx_glom_count; i++) {
            if (s->rx_glom_lengths[i] < CYW43455_SDPCM_HEADER_LEN +
                (i == 0 ? CYW43455_SDPCM_HEADER_LEN : 0) ||
                s->rx_glom_lengths[i] % s->rx_glom_align) {
                return -EINVAL;
            }
            total += s->rx_glom_lengths[i];
        }
        if (total != s->rx_glom_len) {
            return -EINVAL;
        }
    }
    if (s->multicast_count > CYW43455_MULTICAST_MAX) {
        return -EINVAL;
    }
    if (s->arp_hostip_count > CYW43455_ARP_HOSTIP_MAX) {
        return -EINVAL;
    }
    if (s->nd_hostip_count > CYW43455_ND_HOSTIP_MAX) {
        return -EINVAL;
    }
    if (s->escan_event_phase > CYW43455_ESCAN_EVENT_COMPLETE ||
        (!s->escan_event_phase && s->escan_event_ready)) {
        return -EINVAL;
    }
    if (s->pfn_channel_count > CYW43455_PNO_MAX_CHANNELS ||
        s->pfn_network_count > CYW43455_PNO_MAX_NETWORKS ||
        s->pfn_bucket_count > CYW43455_PNO_MAX_BUCKETS ||
        (s->pfn_scan_freq &&
         (s->pfn_scan_freq < CYW43455_PNO_MIN_PERIOD ||
          s->pfn_scan_freq > CYW43455_PNO_MAX_PERIOD)) ||
        (s->pfn_scan_mac_flags & ~CYW43455_PNO_MAC_FLAGS_MASK) ||
        (s->pfn_enabled &&
         (!s->pfn_scan_freq || !s->pfn_channel_count ||
          !s->pfn_network_count || !s->pfn_bucket_count))) {
        return -EINVAL;
    }
    for (i = 0; i < s->pfn_channel_count; i++) {
        if (!cyw43455_sdio_channel_supported(s->pfn_channels[i])) {
            return -EINVAL;
        }
    }
    for (i = 0; i < s->pfn_network_count; i++) {
        if (!s->pfn_ssid_len[i] ||
            s->pfn_ssid_len[i] > CYW43455_PNO_SSID_MAX_LEN ||
            (s->pfn_network_flags[i] & ~CYW43455_PNO_HIDDEN)) {
            return -EINVAL;
        }
    }
    if (!cyw43455_sdio_chanspec_info(s->ap_chanspec, &control_channel,
                                     &bandwidth_mhz) ||
        !cyw43455_sdio_chanspec_info(s->chanspec, &control_channel,
                                     &bandwidth_mhz) ||
        s->power_mode > CYW43455_PM_FAST ||
        s->obss_coex < CYW43455_OBSS_COEX_AUTO ||
        s->obss_coex > CYW43455_OBSS_COEX_ON ||
        (s->qtxpower & ~(CYW43455_QTXPOWER_OVERRIDE |
                         CYW43455_QTXPOWER_MAX_QDBM)) ||
        s->mfp_mode > CYW43455_MFP_REQUIRED ||
        !cyw43455_sdio_country_valid(s->country_abbrev,
                                     s->country_code) ||
        s->survey_duration_ms > 60000 ||
        (s->survey_active && !s->survey_duration_ms)) {
        return -EINVAL;
    }
    if (!s->infra || !s->ap_beacon_period || !s->ap_dtim_period ||
        s->ap_ssid_len > CYW43455_AP_SSID_MAX ||
        (s->ap_events & ~CYW43455_AP_EVENT_MASK) ||
        (s->ap_mode && !s->explicit_role) ||
        (s->ap_mode && (s->firmware_connected || s->link_event_pending ||
                       s->association_requested ||
                       s->backend_link_events_armed || s->mfp_mode)) ||
        (s->ap_channel_configured && !s->ap_mode) ||
        (s->ap_started != (s->ap_ssid_len != 0)) ||
        (s->ap_started && (!s->ap_mode || !s->rx_data_enabled ||
                          !s->ap_channel_configured ||
                          s->firmware_connected || s->link_event_pending ||
                          s->association_requested)) ||
        (s->ap_peer_associated && !s->ap_started) ||
        (s->ap_peer_associated && s->ap_events) ||
        ((s->ap_events & CYW43455_AP_EVENT_DOWN) && s->ap_started) ||
        ((s->ap_events & (CYW43455_AP_EVENT_UP | CYW43455_AP_EVENT_ASSOC)) &&
         !s->ap_started) ||
        (s->ap_events && !s->explicit_role) ||
        (s->ap_channel_configured &&
         (!cyw43455_sdio_chanspec_info(s->chanspec, &control_channel,
                                       &bandwidth_mhz) ||
          bandwidth_mhz != 20))) {
        return -EINVAL;
    }
    cyw43455_sdio_update_irq(s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->current_mac);
    cyw43455_sdio_advance_rx(s);
    return 0;
}

static int cyw43455_sdio_pre_save(void *opaque)
{
    CYW43455SDIOState *s = opaque;

    return s->fws_migration_blocker ? -EBUSY : 0;
}

static const VMStateDescription cyw43455_sdio_vmstate = {
    .name = TYPE_CYW43455_SDIO,
    /*
     * Preserve the private Pi5 v29/v30 layout.  Pi4 main assigned those
     * numbers independently to RAM/country; importing that field ordering
     * would reinterpret existing Pi5 streams.  New fields are appended here.
     * Cross-fork Pi4/Pi5 migration is not a supported machine contract.
     */
    .version_id = 31,
    .minimum_version_id = 1,
    .pre_save = cyw43455_sdio_pre_save,
    .post_load = cyw43455_sdio_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_2DARRAY(regs, CYW43455SDIOState,
                             CYW43455_SDIO_LEGACY_REG_BANKS,
                             CYW43455_SDIO_ADDR_SPACE_SIZE),
        VMSTATE_UINT32(transfer_addr, CYW43455SDIOState),
        VMSTATE_UINT32(transfer_remaining, CYW43455SDIOState),
        VMSTATE_UINT8(transfer_func, CYW43455SDIOState),
        VMSTATE_BOOL(transfer_write, CYW43455SDIOState),
        VMSTATE_BOOL(transfer_increment, CYW43455SDIOState),
        VMSTATE_BOOL(selected, CYW43455SDIOState),
        VMSTATE_UINT32_ARRAY_V(wrapper_ioctl, CYW43455SDIOState,
                               ARRAY_SIZE(cyw43455_sdio_cores), 2),
        VMSTATE_UINT32_ARRAY_V(wrapper_reset, CYW43455SDIOState,
                               ARRAY_SIZE(cyw43455_sdio_cores), 2),
        VMSTATE_UINT32_V(armcr4_bankidx, CYW43455SDIOState, 2),
        VMSTATE_UINT32_V(sdio_intstatus, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(sdio_hostintmask, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(sdio_tosbmailbox, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(sdio_tohostmailbox, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(sdio_tosbmailboxdata, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(sdio_tohostmailboxdata, CYW43455SDIOState, 3),
        VMSTATE_UINT8_ARRAY_V(f2_tx_frame, CYW43455SDIOState,
                              CYW43455_F2_FRAME_MAX, 3),
        VMSTATE_UINT8_ARRAY_V(f2_rx_frame, CYW43455SDIOState,
                              CYW43455_F2_FRAME_MAX, 3),
        VMSTATE_UINT32_V(f2_tx_len, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(f2_rx_len, CYW43455SDIOState, 3),
        VMSTATE_UINT32_V(f2_rx_pos, CYW43455SDIOState, 3),
        VMSTATE_UINT8_V(f2_rx_seq, CYW43455SDIOState, 3),
        VMSTATE_BUFFER_V(conf.macaddr.a, CYW43455SDIOState, 4),
        VMSTATE_UINT8_V(tx_credit_seq, CYW43455SDIOState, 5),
        VMSTATE_BOOL_V(tx_credit_pending, CYW43455SDIOState, 5),
        VMSTATE_TIMER_PTR_V(tx_credit_timer, CYW43455SDIOState, 5),
        VMSTATE_BOOL_V(rx_data_enabled, CYW43455SDIOState, 6),
        VMSTATE_UINT8_ARRAY_V(f2_rx_pending_frame, CYW43455SDIOState,
                              CYW43455_F2_FRAME_MAX, 7),
        VMSTATE_UINT32_V(f2_rx_pending_len, CYW43455SDIOState, 7),
        VMSTATE_BOOL_V(link_event_pending, CYW43455SDIOState, 8),
        VMSTATE_BOOL_V(link_event_sent, CYW43455SDIOState, 8),
        VMSTATE_UINT8_2DARRAY_V(multicast, CYW43455SDIOState,
                                CYW43455_MULTICAST_MAX, ETH_ALEN, 9),
        VMSTATE_UINT32_V(multicast_count, CYW43455SDIOState, 9),
        VMSTATE_UINT32_V(pm2_sleep_ret, CYW43455SDIOState, 9),
        VMSTATE_BOOL_V(allmulti, CYW43455SDIOState, 9),
        VMSTATE_BOOL_V(promiscuous, CYW43455SDIOState, 9),
        VMSTATE_UINT8_ARRAY_V(f3_regs, CYW43455SDIOState,
                              CYW43455_SDIO_ADDR_SPACE_SIZE, 10),
        VMSTATE_BOOL_V(link_event_up, CYW43455SDIOState, 11),
        VMSTATE_BOOL_V(firmware_connected, CYW43455SDIOState, 11),
        VMSTATE_BOOL_V(backend_link_events_armed, CYW43455SDIOState, 11),
        VMSTATE_UINT8_ARRAY_V(current_mac, CYW43455SDIOState, ETH_ALEN, 12),
        VMSTATE_UINT8_2DARRAY_V(arp_hostip, CYW43455SDIOState,
                                CYW43455_ARP_HOSTIP_MAX, sizeof(uint32_t),
                                13),
        VMSTATE_UINT32_V(arp_hostip_count, CYW43455SDIOState, 13),
        VMSTATE_UINT32_V(arp_mode, CYW43455SDIOState, 13),
        VMSTATE_BOOL_V(arp_offload, CYW43455SDIOState, 13),
        VMSTATE_UINT8_2DARRAY_V(nd_hostip, CYW43455SDIOState,
                                CYW43455_ND_HOSTIP_MAX, 16, 14),
        VMSTATE_UINT32_V(nd_hostip_count, CYW43455SDIOState, 14),
        VMSTATE_BOOL_V(nd_offload, CYW43455SDIOState, 14),
        VMSTATE_UINT64_V(tx_bytes, CYW43455SDIOState, 15),
        VMSTATE_UINT64_V(rx_bytes, CYW43455SDIOState, 15),
        VMSTATE_UINT64_V(tx_multicast_bytes, CYW43455SDIOState, 15),
        VMSTATE_UINT64_V(rx_multicast_bytes, CYW43455SDIOState, 15),
        VMSTATE_UINT32_V(tx_packets, CYW43455SDIOState, 15),
        VMSTATE_UINT32_V(rx_packets, CYW43455SDIOState, 15),
        VMSTATE_UINT32_V(tx_multicast_packets, CYW43455SDIOState, 15),
        VMSTATE_UINT32_V(rx_multicast_packets, CYW43455SDIOState, 15),
        VMSTATE_INT64_V(association_time_ms, CYW43455SDIOState, 15),
        VMSTATE_UINT8_V(escan_event_phase, CYW43455SDIOState, 16),
        VMSTATE_UINT16_V(escan_sync_id, CYW43455SDIOState, 16),
        VMSTATE_UINT32_V(chanspec, CYW43455SDIOState, 17),
        VMSTATE_UINT32_V(survey_duration_ms, CYW43455SDIOState, 17),
        VMSTATE_BOOL_V(survey_active, CYW43455SDIOState, 17),
        VMSTATE_UINT32_V(ap_chanspec, CYW43455SDIOState, 18),
        VMSTATE_UINT32_V(power_mode, CYW43455SDIOState, 19),
        VMSTATE_INT32_V(obss_coex, CYW43455SDIOState, 20),
        VMSTATE_UINT32_V(qtxpower, CYW43455SDIOState, 21),
        VMSTATE_UINT32_V(mfp_mode, CYW43455SDIOState, 22),
        VMSTATE_UINT16_ARRAY_V(pfn_channels, CYW43455SDIOState,
                               CYW43455_PNO_MAX_CHANNELS, 23),
        VMSTATE_UINT8_ARRAY_V(pfn_ssid_len, CYW43455SDIOState,
                              CYW43455_PNO_MAX_NETWORKS, 23),
        VMSTATE_UINT8_2DARRAY_V(pfn_ssids, CYW43455SDIOState,
                                CYW43455_PNO_MAX_NETWORKS,
                                CYW43455_PNO_SSID_MAX_LEN, 23),
        VMSTATE_UINT32_ARRAY_V(pfn_network_flags, CYW43455SDIOState,
                               CYW43455_PNO_MAX_NETWORKS, 23),
        VMSTATE_UINT8_ARRAY_V(pfn_scan_mac, CYW43455SDIOState,
                              ETH_ALEN, 23),
        VMSTATE_UINT32_V(pfn_scan_freq, CYW43455SDIOState, 23),
        VMSTATE_UINT32_V(pfn_channel_count, CYW43455SDIOState, 23),
        VMSTATE_UINT32_V(pfn_network_count, CYW43455SDIOState, 23),
        VMSTATE_UINT8_V(pfn_scan_mac_flags, CYW43455SDIOState, 23),
        VMSTATE_UINT8_V(pfn_bucket_count, CYW43455SDIOState, 23),
        VMSTATE_BOOL_V(pfn_enabled, CYW43455SDIOState, 23),
        VMSTATE_BOOL_V(tdls_enabled, CYW43455SDIOState, 24),
        VMSTATE_BOOL_V(roam_off, CYW43455SDIOState, 25),
        VMSTATE_UINT32_V(bcn_timeout, CYW43455SDIOState, 26),
        VMSTATE_INT32_V(roam_trigger, CYW43455SDIOState, 27),
        VMSTATE_INT32_V(roam_delta, CYW43455SDIOState, 27),
        VMSTATE_UINT8_V(tx_credit_limit, CYW43455SDIOState, 28),
        VMSTATE_BOOL_V(tx_credit_update_pending, CYW43455SDIOState, 28),
        VMSTATE_BOOL_V(association_requested, CYW43455SDIOState, 28),
        VMSTATE_BOOL_V(link_ssid_pending, CYW43455SDIOState, 28),
        VMSTATE_UINT8_V(rx_glom_count, CYW43455SDIOState, 28),
        VMSTATE_UINT16_V(rx_glom_align, CYW43455SDIOState, 28),
        VMSTATE_UINT16_ARRAY_V(rx_glom_lengths, CYW43455SDIOState,
                              CYW43455_RX_GLOM_MAX, 28),
        VMSTATE_UINT8_ARRAY_V(rx_glom_frame, CYW43455SDIOState,
                             CYW43455_F2_FRAME_MAX, 28),
        VMSTATE_UINT32_V(rx_glom_len, CYW43455SDIOState, 28),
        VMSTATE_BOOL_V(rx_glom_ready, CYW43455SDIOState, 28),
        VMSTATE_BOOL_V(rx_glom_super_pending, CYW43455SDIOState, 28),
        VMSTATE_TIMER_PTR_V(rx_glom_timer, CYW43455SDIOState, 28),
        VMSTATE_UINT32_EQUAL_V(hardware_profile, CYW43455SDIOState, 29, NULL),
        VMSTATE_BOOL_V(explicit_role, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(ap_mode, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(ap_started, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(ap_peer_associated, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(ap_channel_configured, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(ap_hidden, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(infra, CYW43455SDIOState, 30),
        VMSTATE_BOOL_V(regulatory, CYW43455SDIOState, 30),
        VMSTATE_UINT16_V(ap_beacon_period, CYW43455SDIOState, 30),
        VMSTATE_UINT8_V(ap_dtim_period, CYW43455SDIOState, 30),
        VMSTATE_UINT8_V(ap_ssid_len, CYW43455SDIOState, 30),
        VMSTATE_UINT8_ARRAY_V(ap_ssid, CYW43455SDIOState,
                              CYW43455_AP_SSID_MAX, 30),
        VMSTATE_UINT8_V(ap_events, CYW43455SDIOState, 30),
        VMSTATE_UINT8_ARRAY_V(armcr4_ram, CYW43455SDIOState,
                              CYW43455_ARMCR4_RAM_SIZE, 31),
        VMSTATE_UINT8_ARRAY_V(country_abbrev, CYW43455SDIOState,
                              CYW43455_COUNTRY_BUF_SIZE, 31),
        VMSTATE_UINT32_V(country_rev, CYW43455SDIOState, 31),
        VMSTATE_UINT8_ARRAY_V(country_code, CYW43455SDIOState,
                              CYW43455_COUNTRY_BUF_SIZE, 31),
        VMSTATE_INT32_V(roam_trigger_5g, CYW43455SDIOState, 31),
        VMSTATE_INT32_V(roam_delta_5g, CYW43455SDIOState, 31),
        VMSTATE_BOOL_V(escan_event_ready, CYW43455SDIOState, 31),
        VMSTATE_TIMER_PTR_V(escan_timer, CYW43455SDIOState, 31),
        VMSTATE_END_OF_LIST()
    },
};


static Property cyw43455_sdio_properties[] = {
    DEFINE_PROP_UINT32("hardware-profile", CYW43455SDIOState,
                       hardware_profile, CYW43455_SDIO_PROFILE_PI400),
    DEFINE_NIC_PROPERTIES(CYW43455SDIOState, conf),
    DEFINE_PROP_UINT32("tx-credit-delay-ms", CYW43455SDIOState,
                       tx_credit_delay_ms, 0),
    DEFINE_PROP_UINT8("tx-credit-window", CYW43455SDIOState,
                      tx_credit_window,
                      CYW43455_TX_CREDIT_WINDOW_DEFAULT),
    DEFINE_PROP_BOOL("fws-enabled", CYW43455SDIOState, fws_enabled, false),
    DEFINE_PROP_UINT8("fws-credit-budget", CYW43455SDIOState,
                      fws_credit_budget, 2),
    DEFINE_PROP_UINT8("fws-status-batch-max", CYW43455SDIOState,
                      fws_status_batch_max, 1),
    DEFINE_PROP_UINT32("fws-startup-delay-ms", CYW43455SDIOState,
                       fws_startup_delay_ms, 1),
    DEFINE_PROP_UINT32("fws-status-delay-ms", CYW43455SDIOState,
                       fws_status_delay_ms, 1),
    DEFINE_PROP_UINT32("fws-credit-delay-ms", CYW43455SDIOState,
                       fws_credit_delay_ms, 1),
    DEFINE_PROP_BOOL("auto-associate", CYW43455SDIOState,
                     auto_associate, true),
    DEFINE_PROP_BOOL("explicit-association", CYW43455SDIOState,
                     explicit_association, false),
    DEFINE_PROP_UINT8("rx-glom-max-frames", CYW43455SDIOState,
                      rx_glom_max_frames, 1),
    DEFINE_PROP_UINT32("rx-glom-delay-ms", CYW43455SDIOState,
                       rx_glom_delay_ms, 1),
    DEFINE_PROP_UINT32("escan-event-delay-ms", CYW43455SDIOState,
                       escan_event_delay_ms,
                       CYW43455_ESCAN_EVENT_DELAY_MS_DEFAULT),
    DEFINE_PROP_UINT32("ap-chanspec", CYW43455SDIOState,
                       ap_chanspec, CYW43455_CHANSPEC_2G_CH1_20MHZ),
    DEFINE_PROP_END_OF_LIST(),
};

/* This QEMU's card interface: a fixed response buffer, data a byte at a time */
static int cyw43455_sdio_do_command_compat(SDState *sd, SDRequest *request,
                                           uint8_t *response)
{
    return cyw43455_sdio_do_command(sd, request, response, 16);
}

static void cyw43455_sdio_write_byte(SDState *sd, uint8_t value)
{
    cyw43455_sdio_write_data(sd, &value, 1);
}

static uint8_t cyw43455_sdio_read_byte(SDState *sd)
{
    uint8_t value;

    cyw43455_sdio_read_data(sd, &value, 1);
    return value;
}

static void cyw43455_sdio_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SD_CARD_CLASS(klass);

    dc->desc = "Experimental CYW43455 SDIO endpoint";
    dc->realize = cyw43455_sdio_realize;
    dc->unrealize = cyw43455_sdio_unrealize;
    dc->vmsd = &cyw43455_sdio_vmstate;
    dc->reset = cyw43455_sdio_reset;
    device_class_set_props(dc, cyw43455_sdio_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);

    sc->set_voltage = cyw43455_sdio_set_voltage;
    sc->get_dat_lines = cyw43455_sdio_get_dat_lines;
    sc->get_cmd_line = cyw43455_sdio_get_cmd_line;
    sc->do_command = cyw43455_sdio_do_command_compat;
    sc->write_byte = cyw43455_sdio_write_byte;
    sc->read_byte = cyw43455_sdio_read_byte;
    sc->receive_ready = cyw43455_sdio_receive_ready;
    sc->data_ready = cyw43455_sdio_data_ready;
    sc->get_inserted = cyw43455_sdio_get_inserted;
    sc->get_readonly = cyw43455_sdio_get_readonly;
}

static const TypeInfo cyw43455_sdio_info = {
    .name           = TYPE_CYW43455_SDIO,
    .parent         = TYPE_SD_CARD,
    .instance_size  = sizeof(CYW43455SDIOState),
    .class_init     = cyw43455_sdio_class_init,
};

static void cyw43455_sdio_register_types(void)
{
    type_register_static(&cyw43455_sdio_info);
}

type_init(cyw43455_sdio_register_types)
