.. zephyr:board:: sf32lb57_devkit_lcd_n16r16

Overview
********

The SF32LB57-DevKit-LCD-N16R16 is a development board for the SiFli
SF32LB57GYD7N6 SoC. It is built around the SF32LB57-MOD-WD module and targets
multimedia AIoT applications such as smart HMI, video intercom and wearables,
providing a DPI-RGB parallel display interface, a DCMI camera interface,
audio playback and recording, and Wi-Fi connectivity.

The SF32LB57GYD7N6 integrates a dual-core Arm Cortex-M33 STAR-MC1 running at up
to 240 MHz, 592 KB of on-chip SRAM (512 KB HPSYS + 80 KB LPSYS, fully
retained), stacked QSPI-NOR boot flash and OPI-PSRAM. The ``N16R16`` suffix
denotes the 16 MB QSPI-NOR and 16 MB OPI-PSRAM module variant.

More information about the board can be found at the
`SF32LB57-DevKit-LCD website`_.

Hardware
********

The SF32LB57-DevKit-LCD-N16R16 provides the following hardware components:

- SF32LB57-MOD-WD module based on the SF32LB57GYD7N6

  - Dual-core Arm Cortex-M33 STAR-MC1 @ 240 MHz
  - 592 KB on-chip SRAM (512 KB HPSYS + 80 KB LPSYS, fully retained)
  - 16 MB QSPI-NOR boot flash
  - 16 MB OPI-PSRAM
  - AIC8800D40LS-N Wi-Fi companion chip on SDIO
  - 48 MHz crystal (SF32LB57GYD7N6) and 40 MHz crystal (AIC8800D40LS-N)

- Display interface

  - DPI-RGB888 parallel interface on a 40-pin 0.5 mm FPC connector
  - Software configurable to RGB565 and other data widths
  - ePicasso 3.0 2D/2.5D graphics acceleration, up to 2048x2048 @ 60 fps
  - Panel and touch reset driven by the IO expander, backlight on PA11

- Camera interface

  - DCMI DVP interface on a 24-pin 0.5 mm FPC connector
  - Supports GC032A, OV2640, OV5640 and OV3660 DVP camera modules
  - Dedicated DVDD_1V5, DVDD_2V8 and AVDD_2V8 LDOs

- Audio

  - 24-bit DAC output through an on-board NS4150B Class-D amplifier
  - Two PDM digital microphones, on-board 1.25 mm speaker connector

- USB

  - Type-C USB-to-UART bridge (CH343P) for firmware download and console,
    can also supply power
  - Type-C USB 2.0 Full-Speed interface (PA35/PA36), can also supply power

- Storage

  - Micro SD card slot on a 1-bit SDIO interface

- Human machine interface

  - Three GPADC resistor-divider buttons on PA34 (KEY-1/KEY-2/KEY-3)
  - One hardware reset button
  - Three user LEDs (red/green/blue) driven by the AW9523B IO expander
  - One WS2812B addressable RGB LED

- Expansion

  - Raspberry Pi compatible 40-pin 2.54 mm header with GPIO, I2C, SPI, UART
    and SWD signals
  - AW9523B 16-channel I2C IO expander for power, reset and LED control

.. note::

   The current Zephyr port exposes the serial console, the GPADC button
   ladder on PA34, the AW9523B IO expander and the 16 MB OPI-PSRAM region.
   A placeholder ``led0`` is mapped to PA41 (DPI_G6) so that generic LED
   samples can be built before the DPI display driver exists. The DPI panel,
   the SDIO TF card and the DCMI camera are listed above for hardware
   reference, but Zephyr has no driver for them yet, so they are not enabled
   in the board devicetree.

Supported Features
==================

.. zephyr:board-supported-hw::

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

Refer to `sftool website`_ for more information.

References
**********

.. target-notes::

.. _SF32LB57-DevKit-LCD website:
   https://wiki.sifli.com/board/sf32lb57x/SF32LB57-DevKit-LCD.html

.. _sftool website:
   https://github.com/OpenSiFli/sftool
