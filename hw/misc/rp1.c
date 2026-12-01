/*
 * Raspberry Pi RP1 south bridge (PCIe endpoint 1de4:0001)
 *
 * The PCI face and the interrupt path match a Pi 5 with its firmware: three
 * BARs (MSI-X table, the 4 MiB peripheral space, the 64 KiB shared SRAM), PM,
 * PCIe and MSI-X capabilities where the real chip has them, and one MSI-X
 * vector per RP1 interrupt line, sent according to the PCIE_APBS MSIX_CFG
 * registers the way Linux's drivers/mfd/rp1.c expects (edge, or level with
 * IACK).
 *
 * Modelled peripherals: the six PL011 UARTs, the Cadence GEM Ethernet MAC and
 * the two DWC3 USB 3 host controllers. Everything else in the peripheral space
 * is a register file whose reset state was read from a running Pi 5 (see
 * rp1_reset_values.h), with the RP1 SET/CLR/XOR aliases on the GPIO, RIO and
 * pad banks and PLLs that report lock, so that the clock and pinctrl drivers
 * probe. Register map from the RP1 peripherals datasheet, the Linux RP1 device
 * tree and https://github.com/G33KatWork/RP1-Reverse-Engineering.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "hw/pci/pci_bus.h"
#include "hw/misc/rp1.h"
#include "hw/misc/rp1_reset_values.h"
#include "net/net.h"
#include "sysemu/sysemu.h"

#define RP1_VENDOR_ID       0x1de4
#define RP1_DEVICE_ID       0x0001

#define RP1_PM_CAP          0x40
#define RP1_PCIE_CAP        0x70
#define RP1_MSIX_CAP        0xb0
#define RP1_MSIX_PBA        0x2000

#define RP1_UART0_BASE      0x030000
#define RP1_UART_STRIDE     0x4000
#define RP1_CLOCKS_BASE     0x018000
#define RP1_PLL_SYS_CS      0x020000
#define RP1_PLL_AUDIO_CS    0x024000
#define RP1_PLL_VIDEO_CS    0x028000
#define RP1_PLL_CS_LOCK     0x80000000u
#define RP1_IO_BANKS_BASE   0x0d0000
#define RP1_PADS_END        0x0fc000
#define RP1_ETH_BASE        0x100000
#define RP1_APBS_BASE       0x108000
#define RP1_USB_BASE        0x200000
#define RP1_USB_STRIDE      0x100000
#define RP1_USB_DEV_REGS    0xc700      /* DWC3 device-mode registers */
#define DWC3_DCTL           0x04
#define DWC3_DCTL_CSFTRST   (1u << 30)

#define APBS_MSIX_CFG(n)    (0x008 + 4 * (n))
#define APBS_INTSTATL       0x108
#define APBS_INTSTATH       0x10c
#define APBS_SET            0x800
#define APBS_CLR            0xc00
#define MSIX_CFG_IACK_EN    (1u << 3)
#define MSIX_CFG_IACK       (1u << 2)
#define MSIX_CFG_ENABLE     (1u << 0)

/* RP1 interrupt lines, from the Linux RP1 device tree */
#define RP1_INT_ETH         6
#define RP1_INT_USB0        31
#define RP1_INT_USB1        36
static const int rp1_uart_irq[RP1_NUM_UARTS] = { 25, 42, 43, 44, 45, 46 };

static void rp1_send(RP1State *s, int n)
{
    PCIDevice *pdev = PCI_DEVICE(s);

    if (!(s->msix_cfg[n] & MSIX_CFG_ENABLE)) {
        return;
    }
    if (s->msix_cfg[n] & MSIX_CFG_IACK_EN) {
        if (s->wait_iack[n]) {
            return;
        }
        s->wait_iack[n] = true;
    }
    if (msix_enabled(pdev)) {
        msix_notify(pdev, n);
    }
}

static void rp1_set_irq(void *opaque, int n, int level)
{
    RP1State *s = opaque;
    bool was = s->level[n];

    s->level[n] = level;
    if (level && !was) {
        rp1_send(s, n);
    }
}

/* PCIE_APBS: MSIX_CFG with SET and CLR aliases, and the raw line state */

static uint64_t rp1_apbs_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = opaque;
    hwaddr reg = addr & 0x7ff;
    uint64_t bits = 0;
    int n;

    if (reg >= APBS_MSIX_CFG(0) && reg < APBS_MSIX_CFG(RP1_NUM_IRQS)) {
        return s->msix_cfg[(reg - APBS_MSIX_CFG(0)) / 4];
    }
    if (reg == APBS_INTSTATL || reg == APBS_INTSTATH) {
        for (n = 0; n < RP1_NUM_IRQS; n++) {
            bits |= (uint64_t)s->level[n] << n;
        }
        return reg == APBS_INTSTATL ? (uint32_t)bits : bits >> 32;
    }
    return 0;
}

static void rp1_apbs_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    RP1State *s = opaque;
    hwaddr reg = addr & 0x7ff;
    uint32_t old, cfg;
    int n;

    if (reg < APBS_MSIX_CFG(0) || reg >= APBS_MSIX_CFG(RP1_NUM_IRQS)) {
        return;
    }
    n = (reg - APBS_MSIX_CFG(0)) / 4;
    old = s->msix_cfg[n];
    if (addr >= APBS_CLR) {
        cfg = old & ~value;
    } else if (addr >= APBS_SET) {
        cfg = old | value;
    } else {
        cfg = value;
    }
    s->msix_cfg[n] = cfg & ~MSIX_CFG_IACK;

    if (cfg & MSIX_CFG_IACK) {
        s->wait_iack[n] = false;
        if (s->level[n]) {
            rp1_send(s, n);
        }
    } else if ((cfg & MSIX_CFG_ENABLE) && !(old & MSIX_CFG_ENABLE) && s->level[n]) {
        rp1_send(s, n);
    }
}

static const MemoryRegionOps rp1_apbs_ops = {
    .read = rp1_apbs_read,
    .write = rp1_apbs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Register file behind the modelled peripherals */

static bool rp1_has_atomic_aliases(hwaddr addr)
{
    return addr >= RP1_IO_BANKS_BASE && addr < RP1_PADS_END;
}

static uint64_t rp1_regfile_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = opaque;
    uint32_t value;

    if (rp1_has_atomic_aliases(addr)) {
        addr &= ~(hwaddr)0x3000;
    }
    value = s->regs[addr / 4];
    if (addr == RP1_PLL_SYS_CS || addr == RP1_PLL_AUDIO_CS ||
        addr == RP1_PLL_VIDEO_CS) {
        value |= RP1_PLL_CS_LOCK;
    }
    return value;
}

static void rp1_regfile_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    RP1State *s = opaque;
    uint32_t *reg;

    if (!rp1_has_atomic_aliases(addr)) {
        s->regs[addr / 4] = value;
        return;
    }
    reg = &s->regs[(addr & ~(hwaddr)0x3000) / 4];
    switch ((addr >> 12) & 3) {
    case 0:
        *reg = value;
        break;
    case 1:
        *reg ^= value;
        break;
    case 2:
        *reg |= value;
        break;
    case 3:
        *reg &= ~value;
        break;
    }
}

static const MemoryRegionOps rp1_regfile_ops = {
    .read = rp1_regfile_read,
    .write = rp1_regfile_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * The DWC3 model covers the xHCI and global registers only. Linux still soft
 * resets the (unused) device side of the host-only controllers and waits for
 * DCTL.CSFTRST to clear, which here happens at once.
 */
static uint64_t rp1_usb_dev_read(void *opaque, hwaddr addr, unsigned size)
{
    uint32_t *reg = opaque;

    return reg[addr / 4];
}

static void rp1_usb_dev_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    uint32_t *reg = opaque;

    if (addr == DWC3_DCTL) {
        value &= ~DWC3_DCTL_CSFTRST;
    }
    reg[addr / 4] = value;
}

static const MemoryRegionOps rp1_usb_dev_ops = {
    .read = rp1_usb_dev_read,
    .write = rp1_usb_dev_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rp1_reset(DeviceState *dev)
{
    RP1State *s = RP1(dev);
    int i;

    memset(s->regs, 0, RP1_PERIPH_SIZE);
    for (i = 0; i < ARRAY_SIZE(rp1_reset_values); i++) {
        s->regs[rp1_reset_values[i].offset / 4] = rp1_reset_values[i].value;
    }
    memset(s->msix_cfg, 0, sizeof(s->msix_cfg));
    memset(s->wait_iack, 0, sizeof(s->wait_iack));
}

static void rp1_realize(PCIDevice *pdev, Error **errp)
{
    RP1State *s = RP1(pdev);
    MemoryRegion *dma = pci_device_iommu_address_space(pdev)->root;
    SysBusDevice *sbd;
    int i;

    pci_config_set_interrupt_pin(pdev->config, 1);
    qdev_init_gpio_in(DEVICE(pdev), rp1_set_irq, RP1_NUM_IRQS);

    if (pci_add_capability(pdev, PCI_CAP_ID_PM, RP1_PM_CAP, PCI_PM_SIZEOF, errp) < 0) {
        return;
    }
    if (pcie_endpoint_cap_init(pdev, RP1_PCIE_CAP) < 0) {
        error_setg(errp, "rp1: cannot add the PCIe capability");
        return;
    }

    memory_region_init(&s->msix_bar, OBJECT(s), "rp1-msix", RP1_MSIX_BAR_SIZE);
    if (msix_init(pdev, RP1_NUM_IRQS, &s->msix_bar, 0, 0, &s->msix_bar, 0,
                  RP1_MSIX_PBA, RP1_MSIX_CAP, errp) < 0) {
        return;
    }
    for (i = 0; i < RP1_NUM_IRQS; i++) {
        msix_vector_use(pdev, i);
    }
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->msix_bar);

    s->regs = g_malloc0(RP1_PERIPH_SIZE);
    memory_region_init(&s->periph, OBJECT(s), "rp1-periph", RP1_PERIPH_SIZE);
    memory_region_init_io(&s->regfile, OBJECT(s), &rp1_regfile_ops, s,
                          "rp1-regfile", RP1_PERIPH_SIZE);
    memory_region_add_subregion_overlap(&s->periph, 0, &s->regfile, -1);
    memory_region_init_io(&s->apbs, OBJECT(s), &rp1_apbs_ops, s, "rp1-pcie-apbs",
                          0x1000);
    memory_region_add_subregion(&s->periph, RP1_APBS_BASE, &s->apbs);

    for (i = 0; i < RP1_NUM_UARTS; i++) {
        qdev_prop_set_chr(DEVICE(&s->uart[i]), "chardev",
                          serial_hd(s->first_serial + i));
        sbd = SYS_BUS_DEVICE(&s->uart[i]);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        memory_region_add_subregion(&s->periph, RP1_UART0_BASE + i * RP1_UART_STRIDE,
                                    sysbus_mmio_get_region(sbd, 0));
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(pdev), rp1_uart_irq[i]));
    }

    qemu_configure_nic_device(DEVICE(&s->gem), true, NULL);
    qdev_prop_set_uint8(DEVICE(&s->gem), "phy-addr", 1);
    object_property_set_link(OBJECT(&s->gem), "dma", OBJECT(dma), &error_abort);
    sbd = SYS_BUS_DEVICE(&s->gem);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    memory_region_add_subregion(&s->periph, RP1_ETH_BASE,
                                sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(pdev), RP1_INT_ETH));

    for (i = 0; i < RP1_NUM_USB; i++) {
        object_property_set_link(OBJECT(&s->usb[i].sysbus_xhci), "dma",
                                 OBJECT(dma), &error_abort);
        sbd = SYS_BUS_DEVICE(&s->usb[i]);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        memory_region_add_subregion(&s->periph, RP1_USB_BASE + i * RP1_USB_STRIDE,
                                    sysbus_mmio_get_region(sbd, 0));
        memory_region_init_io(&s->usb_dev_regs[i], OBJECT(s), &rp1_usb_dev_ops,
                              s->usb_dev_reg[i], "rp1-usb-dev-regs",
                              sizeof(s->usb_dev_reg[i]));
        memory_region_add_subregion(&s->periph, RP1_USB_BASE + i * RP1_USB_STRIDE +
                                    RP1_USB_DEV_REGS, &s->usb_dev_regs[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->usb[i].sysbus_xhci), 0,
                           qdev_get_gpio_in(DEVICE(pdev),
                                            i ? RP1_INT_USB1 : RP1_INT_USB0));
    }
    pci_register_bar(pdev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->periph);

    memory_region_init_ram(&s->sram, OBJECT(s), "rp1-sram", RP1_SRAM_SIZE, errp);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->sram);

    rp1_reset(DEVICE(s));
}

static void rp1_exit(PCIDevice *pdev)
{
    RP1State *s = RP1(pdev);

    msix_uninit(pdev, &s->msix_bar, &s->msix_bar);
    g_free(s->regs);
}

static void rp1_init(Object *obj)
{
    RP1State *s = RP1(obj);
    int i;

    for (i = 0; i < RP1_NUM_UARTS; i++) {
        object_initialize_child(obj, "uart[*]", &s->uart[i], TYPE_PL011);
    }
    object_initialize_child(obj, "gem", &s->gem, TYPE_CADENCE_GEM);
    for (i = 0; i < RP1_NUM_USB; i++) {
        object_initialize_child(obj, "usb[*]", &s->usb[i], TYPE_USB_DWC3);
    }
}

static Property rp1_properties[] = {
    /* Host serial port 0 is the SoC's debug UART; a board may take more */
    DEFINE_PROP_UINT32("first-serial", RP1State, first_serial, 1),
    DEFINE_PROP_END_OF_LIST(),
};

static void rp1_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = rp1_realize;
    k->exit = rp1_exit;
    k->vendor_id = RP1_VENDOR_ID;
    k->device_id = RP1_DEVICE_ID;
    k->revision = 0;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    dc->reset = rp1_reset;
    device_class_set_props(dc, rp1_properties);
    dc->desc = "Raspberry Pi RP1 south bridge";
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo rp1_info = {
    .name = TYPE_RP1,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(RP1State),
    .instance_init = rp1_init,
    .class_init = rp1_class_init,
    .interfaces = (InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

static void rp1_register_types(void)
{
    type_register_static(&rp1_info);
}

type_init(rp1_register_types)
