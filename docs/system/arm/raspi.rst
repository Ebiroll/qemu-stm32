Raspberry Pi boards (``raspi0``, ``raspi1ap``, ``raspi2b``, ``raspi3ap``, ``raspi3b``, ``raspi4b``)
===================================================================================================


QEMU provides models of the following Raspberry Pi boards:

``raspi0`` and ``raspi1ap``
  ARM1176JZF-S core, 512 MiB of RAM
``raspi2b``
  Cortex-A7 (4 cores), 1 GiB of RAM
``raspi3ap``
  Cortex-A53 (4 cores), 512 MiB of RAM
``raspi3b``
  Cortex-A53 (4 cores), 1 GiB of RAM
``raspi4b``
  Cortex-A72 (4 cores), 2 GiB of RAM


Implemented devices
-------------------

 * ARM1176JZF-S, Cortex-A7, Cortex-A53 or Cortex-A72 CPU
 * Interrupt controller
 * DMA controller
 * Clock and reset controller (CPRMAN)
 * System Timer
 * GPIO controller
 * Serial ports (BCM2835 AUX - 16550 based - and PL011)
 * Random Number Generator (RNG)
 * Frame Buffer
 * USB host (USBH)
 * GPIO controller
 * SD/MMC host controller
 * SoC thermal sensor
 * USB2 host controller (DWC2 and MPHI)
 * MailBox controller (MBOX)
 * VideoCore firmware (property)
 * Peripheral SPI controller (SPI)
 * Broadcom Serial Controller (I2C)
 * PCIe Root Complex (raspi4b)
 * GENET Ethernet Controller (raspi4b)


Missing devices
---------------

 * Pulse Width Modulation (PWM)
 * PCIe MSI/MSI-X interrupt delivery (raspi4b) -- INTx works; a PCIe
   device that only signals via MSI/MSI-X needs ``msi=off,msix=off``

Raspberry Pi 5 (``raspi5``)
---------------------------

A partial BCM2712 model that boots unmodified Raspberry Pi OS and Ubuntu
images to a login prompt. The kernel, device tree and (for Ubuntu) initrd are
taken from the image's boot partition and passed with ``-kernel``, ``-dtb``
and ``-initrd``; the SD image itself must be a power-of-two size, so use a
qcow2 overlay on top of it:

.. code-block:: bash

  $ qemu-img create -f qcow2 -F raw -b raspios-arm64-lite.img sd.qcow2 4G
  $ qemu-system-aarch64 -M raspi5 -m 2G \
      -kernel kernel_2712.img -dtb bcm2712-rpi-5-b.dtb \
      -append "console=ttyAMA10,115200 root=/dev/mmcblk0p2 rootwait" \
      -drive file=sd.qcow2,if=sd,format=qcow2 \
      -nic user -device usb-kbd,bus=usb-bus.0 -nographic

QNX Neutrino 7.1 images that rely on the firmware having set up RP1
(``pciex4_reset=0`` in ``config.txt``) need the same from QEMU:

.. code-block:: bash

  $ qemu-system-aarch64 -M raspi5,pciex4-reset=off -m 4G \
      -kernel ifs-rpi5.bin -dtb bcm2712-rpi-5-b.dtb -nographic

With ``pciex4-reset=off`` the machine leaves the PCIe outbound window, the
root port and RP1's BARs (PCI ``0x8000_0000``) and MSI-X as the Pi 5 firmware
does; Linux reprograms all of it, so it boots either way.

Implemented:

* 4 Cortex-A76 cores (PSCI via SMC), GIC-400, the debug UART (``ttyAMA10``),
  the VideoCore mailbox with the firmware property interface, and the SD card
  slot
* PCIe2 root complex (``brcm,bcm2712-pcie``) with its rescal reset, and the
  MIP that delivers PCIe MSIs to the GIC
* RP1 south bridge behind PCIe2, with the PCI IDs, BAR layout, capabilities
  and MSI-X interrupt routing of the real chip: UART0-5 (``-serial`` 2-7),
  Ethernet (Cadence GEM, ``-nic``), and two USB 3 host controllers (DWC3,
  ``usb-bus.0`` and ``usb-bus.1``). The rest of RP1 is a register file
  initialised from a running board, so that its clock, pinctrl and GPIO
  drivers probe (the SD card detect GPIO is on RP1).

Missing: HDMI/display (other than the mailbox framebuffer), the BCM2712 IOMMUs,
the second PCIe controller and the Wi-Fi SDIO slot, and the behaviour behind
RP1's GPIO, I2C, SPI, PWM, PIO, ADC, camera and display blocks.
