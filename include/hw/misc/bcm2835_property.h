/*
 * Raspberry Pi emulation (c) 2012 Gregory Estrade
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef BCM2835_PROPERTY_H
#define BCM2835_PROPERTY_H

#include "hw/sysbus.h"
#include "net/net.h"
#include "hw/display/bcm2835_fb.h"
#include "hw/nvram/bcm2835_otp.h"
#include "qom/object.h"

#define TYPE_BCM2835_PROPERTY "bcm2835-property"
OBJECT_DECLARE_TYPE(BCM2835PropertyState, BCM2835PropertyClass,
                    BCM2835_PROPERTY)

struct BCM2835PropertyState {
    /*< private >*/
    SysBusDevice busdev;
    /*< public >*/

    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    MemoryRegion iomem;
    qemu_irq mbox_irq;
    BCM2835FBState *fbdev;
    BCM2835OTPState *otp;

    MACAddr macaddr;
    uint32_t board_rev;
    uint64_t board_serial;
    uint32_t dma_channel_mask;
    uint32_t addr;
    char *command_line;
    bool pending;
};

struct BCM2835PropertyClass {
    /*< private >*/
    SysBusDeviceClass parent_class;
    /*< public >*/

    /*
     * For the firmware of a particular board: answer the tag @tag, whose
     * header is at @value and whose value buffer holds @bufsize bytes,
     * ahead of the device. Return true with the response length in
     * *@resplen, or false to leave the tag to the device.
     */
    bool (*answer_tag)(BCM2835PropertyState *s, uint32_t tag, hwaddr value,
                       uint32_t bufsize, size_t *resplen);
};

/*
 * Accessors of the value buffer of the tag at @value, which holds
 * @bufsize bytes: answer_tag reads its request and writes its answer
 * with them, as the device does. A request field the buffer does not
 * hold reads as zero, and an answer it does not hold is not written.
 * bcm2835_property_answer() writes @len bytes of @data, or as many as
 * the buffer holds, and returns @len, the response length.
 */
size_t bcm2835_property_answer(BCM2835PropertyState *s, hwaddr value,
                               uint32_t bufsize, const void *data,
                               size_t len);
size_t bcm2835_property_answer32(BCM2835PropertyState *s, hwaddr value,
                                 uint32_t bufsize, uint32_t data);
uint32_t bcm2835_property_get32(BCM2835PropertyState *s, hwaddr value,
                                uint32_t bufsize, uint32_t offset);
void bcm2835_property_put32(BCM2835PropertyState *s, hwaddr value,
                            uint32_t bufsize, uint32_t offset, uint32_t data);

extern const VMStateDescription vmstate_bcm2835_property;

#endif
