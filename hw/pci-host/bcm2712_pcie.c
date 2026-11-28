/*
 * BCM2712 (Raspberry Pi 5) PCIe root complex and MIP MSI doorbell
 *
 * Enough of the brcmstb PCIe controller for Linux's pcie-brcmstb driver
 * (compatible "brcm,bcm2712-pcie"): the root port's config space at the start
 * of the register block, the EXT_CFG index/data window for the devices behind
 * it, a link that is always up, and MDIO that completes at once. The outbound
 * and inbound windows are fixed to what bcm2712-rpi-5-b.dtb asks for, so the
 * window registers are only stored. Register values that Linux checks come from
 * a running Pi 5 (PCIE_MISC_PCIE_STATUS 0x0003e0b0, PCIE_MISC_REVISION 0x500,
 * root port 14e4:2712 rev 0x21 with its PCIe capability at 0xac).
 *
 * The MIP turns a write of N to its doorbell (PCIe address 0xff_ffff_f000)
 * into an edge on GIC SPI 128 + N.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_bus.h"
#include "hw/pci/pci_bridge.h"
#include "hw/pci/pcie_port.h"
#include "hw/pci-host/bcm2712_pcie.h"

#define RC_CFG_END                  0x1000
#define RC_DL_MDIO_WR_DATA          0x1104
#define RC_DL_MDIO_RD_DATA          0x1108
#define MDIO_DATA_DONE              0x80000000u
#define MISC_PCIE_STATUS            0x4068
#define MISC_REVISION               0x406c
#define EXT_CFG_DATA                0x8000
#define EXT_CFG_DATA_END            0x9000
#define EXT_CFG_INDEX               0x9000

#define PCIE_STATUS_LINK_UP_RC      0x0003e0b0u
#define PCIE_HW_REVISION            0x0500u

#define OUTBOUND_WIN0_PCI           0x0ULL
#define OUTBOUND_WIN0_SIZE          0x100000000ULL
#define OUTBOUND_WIN1_PCI           0x400000000ULL
#define OUTBOUND_WIN1_SIZE          0x300000000ULL
#define PCI_MMIO_SIZE               0x1000000000ULL
#define SELF_WINDOW_SIZE            0x410000ULL

static PCIDevice *bcm2712_pcie_root_port(BCM2712PCIeHostState *s)
{
    return pci_find_device(PCI_HOST_BRIDGE(s)->bus, 0, PCI_DEVFN(0, 0));
}

static PCIDevice *bcm2712_pcie_cfg_target(BCM2712PCIeHostState *s)
{
    uint8_t bus = extract32(s->cfg_index, 20, 8);
    uint8_t devfn = extract32(s->cfg_index, 12, 8);

    return pci_find_device(PCI_HOST_BRIDGE(s)->bus, bus, devfn);
}

static uint64_t bcm2712_pcie_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712PCIeHostState *s = opaque;
    PCIDevice *dev;

    if (addr < RC_CFG_END) {
        dev = bcm2712_pcie_root_port(s);
        return pci_host_config_read_common(dev, addr, pci_config_size(dev), size);
    }
    if (addr >= EXT_CFG_DATA && addr < EXT_CFG_DATA_END) {
        dev = bcm2712_pcie_cfg_target(s);
        if (!dev) {
            return size == 4 ? 0xffffffffu : (1u << (size * 8)) - 1;
        }
        addr -= EXT_CFG_DATA;
        return pci_host_config_read_common(dev, addr, pci_config_size(dev), size);
    }

    switch (addr & ~3) {
    case EXT_CFG_INDEX:
        return s->cfg_index;
    case MISC_PCIE_STATUS:
        return PCIE_STATUS_LINK_UP_RC;
    case MISC_REVISION:
        return PCIE_HW_REVISION;
    case RC_DL_MDIO_RD_DATA:
        return MDIO_DATA_DONE;
    case RC_DL_MDIO_WR_DATA:
        return s->reg[addr / 4] & ~MDIO_DATA_DONE;
    }
    return extract64(s->reg[addr / 4], (addr & 3) * 8, size * 8);
}

static void bcm2712_pcie_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    BCM2712PCIeHostState *s = opaque;
    PCIDevice *dev;

    if (addr < RC_CFG_END) {
        dev = bcm2712_pcie_root_port(s);
        pci_host_config_write_common(dev, addr, pci_config_size(dev), value, size);
        return;
    }
    if (addr >= EXT_CFG_DATA && addr < EXT_CFG_DATA_END) {
        dev = bcm2712_pcie_cfg_target(s);
        if (dev) {
            pci_host_config_write_common(dev, addr - EXT_CFG_DATA,
                                         pci_config_size(dev), value, size);
        }
        return;
    }
    if ((addr & ~3) == EXT_CFG_INDEX) {
        s->cfg_index = value;
        return;
    }
    s->reg[addr / 4] = deposit64(s->reg[addr / 4], (addr & 3) * 8, size * 8, value);
}

static const MemoryRegionOps bcm2712_pcie_ops = {
    .read = bcm2712_pcie_read,
    .write = bcm2712_pcie_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void bcm2712_pcie_set_intx(void *opaque, int pin, int level)
{
    BCM2712PCIeHostState *s = opaque;

    qemu_set_irq(s->intx[pin], level);
}

static int bcm2712_pcie_map_intx(PCIDevice *dev, int pin)
{
    return pin;
}

static AddressSpace *bcm2712_pcie_dma_as(PCIBus *bus, void *opaque, int devfn)
{
    BCM2712PCIeHostState *s = opaque;

    return &s->dma_as;
}

static const PCIIOMMUOps bcm2712_pcie_iommu_ops = {
    .get_address_space = bcm2712_pcie_dma_as,
};

static void bcm2712_pcie_realize(DeviceState *dev, Error **errp)
{
    BCM2712PCIeHostState *s = BCM2712_PCIE_HOST(dev);
    PCIHostState *pci = PCI_HOST_BRIDGE(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    PCIDevice *root_port;

    if (!s->cpu_mem || !s->mip_mem) {
        error_setg(errp, "cpu-memory and mip-memory links are required");
        return;
    }

    memory_region_init_io(&s->regs, OBJECT(s), &bcm2712_pcie_ops, s,
                          "bcm2712-pcie-regs", BCM2712_PCIE_REGS_SIZE);
    sysbus_init_mmio(sbd, &s->regs);

    memory_region_init(&s->pci_mmio, OBJECT(s), "bcm2712-pcie-mmio", PCI_MMIO_SIZE);
    memory_region_init(&s->pci_io, OBJECT(s), "bcm2712-pcie-io", 64 * KiB);
    memory_region_init_alias(&s->mmio_win[0], OBJECT(s), "bcm2712-pcie-win0",
                             &s->pci_mmio, OUTBOUND_WIN0_PCI, OUTBOUND_WIN0_SIZE);
    memory_region_init_alias(&s->mmio_win[1], OBJECT(s), "bcm2712-pcie-win1",
                             &s->pci_mmio, OUTBOUND_WIN1_PCI, OUTBOUND_WIN1_SIZE);
    sysbus_init_mmio(sbd, &s->mmio_win[0]);
    sysbus_init_mmio(sbd, &s->mmio_win[1]);

    /* What a bus master sees: RAM at +64G, its own BARs at 0, the MIP doorbell */
    memory_region_init(&s->dma_root, OBJECT(s), "bcm2712-pcie-dma", UINT64_MAX);
    memory_region_init_alias(&s->dma_ram, OBJECT(s), "bcm2712-pcie-dma-ram",
                             s->cpu_mem, 0, BCM2712_PCIE_DMA_RAM_SIZE);
    memory_region_add_subregion(&s->dma_root, BCM2712_PCIE_DMA_RAM_BASE, &s->dma_ram);
    memory_region_init_alias(&s->dma_self, OBJECT(s), "bcm2712-pcie-dma-self",
                             s->cpu_mem, s->self_base, SELF_WINDOW_SIZE);
    memory_region_add_subregion(&s->dma_root, 0, &s->dma_self);
    memory_region_init_alias(&s->dma_mip, OBJECT(s), "bcm2712-pcie-dma-mip",
                             s->mip_mem, 0, memory_region_size(s->mip_mem));
    memory_region_add_subregion(&s->dma_root, BCM2712_PCIE_MIP_MSG_ADDR, &s->dma_mip);
    address_space_init(&s->dma_as, &s->dma_root, "bcm2712-pcie-dma");

    pci->bus = pci_root_bus_new(dev, "pcie2", &s->pci_mmio, &s->pci_io, 0,
                                TYPE_PCIE_BUS);
    pci_setup_iommu(pci->bus, &bcm2712_pcie_iommu_ops, s);
    for (int i = 0; i < PCI_NUM_PINS; i++) {
        sysbus_init_irq(sbd, &s->intx[i]);
    }
    pci_bus_irqs(pci->bus, bcm2712_pcie_set_intx, s, PCI_NUM_PINS);
    pci_bus_map_irqs(pci->bus, bcm2712_pcie_map_intx);

    root_port = pci_new(PCI_DEVFN(0, 0), TYPE_BCM2712_PCIE_ROOT_PORT);
    qdev_prop_set_uint8(DEVICE(root_port), "chassis", 2);
    pci_realize_and_unref(root_port, pci->bus, errp);
}

static Property bcm2712_pcie_properties[] = {
    DEFINE_PROP_LINK("cpu-memory", BCM2712PCIeHostState, cpu_mem,
                     TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_LINK("mip-memory", BCM2712PCIeHostState, mip_mem,
                     TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_UINT64("self-base", BCM2712PCIeHostState, self_base, 0),
    DEFINE_PROP_END_OF_LIST(),
};

static void bcm2712_pcie_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = bcm2712_pcie_realize;
    device_class_set_props(dc, bcm2712_pcie_properties);
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
    dc->user_creatable = false;
}

/* Root port: what a Pi 5 reports, minus the vendor-specific registers */

static uint8_t bcm2712_root_port_aer_vector(const PCIDevice *d)
{
    return 0;
}

static void bcm2712_root_port_class_init(ObjectClass *klass, void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    PCIERootPortClass *rpc = PCIE_ROOT_PORT_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->vendor_id = 0x14e4;
    k->device_id = 0x2712;
    k->revision = 0x21;
    rpc->exp_offset = 0xac;
    rpc->aer_offset = 0x100;
    rpc->aer_vector = bcm2712_root_port_aer_vector;
    dc->user_creatable = false;
}

/* MIP */

#define MIP_INT_RAISE   0x00

static uint64_t bcm2712_mip_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712MipState *s = opaque;

    return addr < sizeof(s->reg) ? s->reg[addr / 4] : 0;
}

static void bcm2712_mip_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    BCM2712MipState *s = opaque;

    if (addr == MIP_INT_RAISE) {
        if (value < BCM2712_MIP_NUM_MSIS) {
            qemu_irq_pulse(s->irq[value]);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "bcm2712-mip: MSI %" PRIu64
                          " out of range\n", value);
        }
        return;
    }
    if (addr < sizeof(s->reg)) {
        s->reg[addr / 4] = value;
    }
}

static const MemoryRegionOps bcm2712_mip_ops = {
    .read = bcm2712_mip_read,
    .write = bcm2712_mip_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void bcm2712_mip_init(Object *obj)
{
    BCM2712MipState *s = BCM2712_MIP(obj);

    memory_region_init_io(&s->iomem, obj, &bcm2712_mip_ops, s, "bcm2712-mip",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out(DEVICE(obj), s->irq, BCM2712_MIP_NUM_MSIS);
}

static const TypeInfo bcm2712_pcie_types[] = {
    {
        .name = TYPE_BCM2712_PCIE_HOST,
        .parent = TYPE_PCI_HOST_BRIDGE,
        .instance_size = sizeof(BCM2712PCIeHostState),
        .class_init = bcm2712_pcie_class_init,
    }, {
        .name = TYPE_BCM2712_PCIE_ROOT_PORT,
        .parent = TYPE_PCIE_ROOT_PORT,
        .class_init = bcm2712_root_port_class_init,
    }, {
        .name = TYPE_BCM2712_MIP,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(BCM2712MipState),
        .instance_init = bcm2712_mip_init,
    },
};

DEFINE_TYPES(bcm2712_pcie_types)
