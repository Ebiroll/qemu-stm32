/*
 * Raspberry Pi RP1 south bridge (PCIe endpoint 1de4:0001)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RP1_H
#define HW_MISC_RP1_H

#include "qemu/units.h"
#include "hw/pci/pci_device.h"
#include "hw/char/pl011.h"
#include "hw/net/cadence_gem.h"
#include "hw/usb/hcd-dwc3.h"
#include "qom/object.h"

#define TYPE_RP1 "rp1"
OBJECT_DECLARE_SIMPLE_TYPE(RP1State, RP1)

#define RP1_NUM_IRQS        61
#define RP1_NUM_UARTS       6
#define RP1_NUM_USB         2
#define RP1_PERIPH_SIZE     (4 * MiB)
#define RP1_SRAM_SIZE       (64 * KiB)
#define RP1_MSIX_BAR_SIZE   (16 * KiB)

struct RP1State {
    PCIDevice parent_obj;

    MemoryRegion msix_bar;
    MemoryRegion periph;
    MemoryRegion regfile;
    MemoryRegion apbs;
    MemoryRegion sram;

    PL011State uart[RP1_NUM_UARTS];
    CadenceGEMState gem;
    USBDWC3 usb[RP1_NUM_USB];
    MemoryRegion usb_dev_regs[RP1_NUM_USB];
    uint32_t usb_dev_reg[RP1_NUM_USB][0x900 / 4];

    /* The first of the host serial ports (-serial) the UARTs take */
    uint32_t first_serial;

    uint32_t *regs;
    uint32_t msix_cfg[RP1_NUM_IRQS];
    bool level[RP1_NUM_IRQS];
    bool wait_iack[RP1_NUM_IRQS];
};

#endif
