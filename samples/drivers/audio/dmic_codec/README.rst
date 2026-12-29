.. zephyr:code-sample:: dmic_codec
   :name: DMIC to audio codec loopback
   :relevant-api: audio_dmic_interface audio_codec_interface

   Record audio from the PDM digital microphone and play it through the on-chip DAC.

Overview
********

This sample targets the SF32LB57 DevKit LCD. It records four seconds of 16 kHz,
16-bit mono PCM from the left PDM microphone into RAM, stops microphone capture,
and then plays the captured samples through the on-chip audio codec DAC. The
recording and playback phases repeat with a two-second pause between rounds.

The green LED is on during capture and off during playback. Speak while the LED
is on and listen to the speaker after it turns off.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/audio/dmic_codec
   :board: sf32lb57_devkit_lcd_n16r16
   :goals: build flash
   :compact:

The sample uses the board's ``dmic0``, ``codec0`` and ``led1`` devicetree aliases.
