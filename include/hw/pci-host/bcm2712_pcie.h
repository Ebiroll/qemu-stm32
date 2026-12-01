/*
 * BCM2712 (Raspberry Pi 5) PCIe root complex and MIP MSI doorbell
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PCI_HOST_BCM2712_PCIE_H
#define HW_PCI_HOST_BCM2712_PCIE_H

#include "hw/pci/pci_host.h"
#include "hw/sysbus.h"
#include "qom/object.h"

#define TYPE_BCM2712_PCIE_HOST "bcm2712-pcie-host"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712PCIeHostState, BCM2712_PCIE_HOST)

#define TYPE_BCM2712_PCIE_ROOT_PORT "bcm2712-pcie-root-port"

#define TYPE_BCM2712_MIP "raspi5-mip" /* "bcm2712-mip" is hw/intc/bcm2712_mip.c */
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712MipState, BCM2712_MIP)

#define BCM2712_PCIE_REGS_SIZE      0x10000
#define BCM2712_PCIE_OUT_WINS       4
/* CPU range the outbound windows can be placed in */
#define BCM2712_PCIE_OUTBOUND_BASE  0x1000000000ULL
#define BCM2712_PCIE_OUTBOUND_SIZE  0x1000000000ULL
#define BCM2712_MIP_NUM_MSIS        64

/* PCIe-side addresses, from the inbound windows in bcm2712-rpi-5-b.dtb */
#define BCM2712_PCIE_DMA_RAM_BASE   0x1000000000ULL /* CPU 0 ... */
#define BCM2712_PCIE_DMA_RAM_SIZE   0x1000000000ULL
#define BCM2712_PCIE_MIP_MSG_ADDR   0xfffffff000ULL /* MIP doorbell */

struct BCM2712PCIeHostState {
    PCIHostState parent_obj;

    MemoryRegion regs;
    MemoryRegion pci_mmio;
    MemoryRegion pci_io;
    MemoryRegion outbound;
    MemoryRegion mmio_win[BCM2712_PCIE_OUT_WINS];
    MemoryRegion dma_root;
    MemoryRegion dma_ram;
    MemoryRegion dma_ram_fw;    /* RAM at PCI 0, as the firmware leaves it */
    MemoryRegion dma_self;
    MemoryRegion dma_mip;
    AddressSpace dma_as;

    qemu_irq intx[PCI_NUM_PINS];
    uint32_t reg[BCM2712_PCIE_REGS_SIZE / 4];
    uint32_t cfg_index;

    /* Links set by the machine: CPU memory seen by bus masters, the MIP doorbell */
    MemoryRegion *cpu_mem;
    MemoryRegion *mip_mem;
    uint64_t self_base;      /* CPU address that PCI address 0 maps back to */
};

struct BCM2712MipState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[BCM2712_MIP_NUM_MSIS];
    uint32_t reg[0x100 / 4];
};

#endif
