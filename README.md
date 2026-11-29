# Lighthouse

Experimental Raspberry Pi Pico firmware for decoding timing pulses from SteamVR Lighthouse base stations.

The firmware samples the signal on GPIO 15, classifies sync and sweep pulses, tracks the base-station phase, and prints calculated sensor angles over USB serial. This is a prototype: it is useful for development and signal inspection, but it has not been packaged as a production-ready tracking library.

## Hardware

- Raspberry Pi Pico or another RP2040 board supported by the Pico SDK
- A Lighthouse-compatible optical sensor and signal-conditioning circuit
- Sensor output connected to GPIO 15

Change `INPUT_PIN` in `Lighthouse.c` if your wiring uses another pin.

## Build

Install the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk), then configure and build with CMake:

```sh
mkdir build
cd build
cmake ..
cmake --build .
```

Copy the generated UF2 file to the Pico while it is in BOOTSEL mode. Open the board's USB serial port to inspect decoded output.

## Status

Early prototype. Pulse decoding currently assumes two base stations and one sensor input, and the input pin is fixed at compile time.
