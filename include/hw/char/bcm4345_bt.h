/*
 * Broadcom BCM4345C0 (CYW43455) Bluetooth controller, UART (H4) side
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BCM4345_BT_H
#define HW_CHAR_BCM4345_BT_H

#include "chardev/char.h"

#define TYPE_CHARDEV_BCM4345_BT "chardev-bcm4345-bt"

/*
 * Create the controller as a character backend, to give to the UART it is
 * wired to. @powered is the level of BT_REG_ON out of reset: false on a
 * board that wires the pin to a GPIO and calls bcm4345_bt_set_power().
 */
Chardev *bcm4345_bt_new(bool powered);

/* BT_REG_ON: low holds the chip in reset, a rising edge boots its ROM */
void bcm4345_bt_set_power(Chardev *chr, bool on);

#endif
