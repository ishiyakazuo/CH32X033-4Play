# CH32X033 4-Port NES/SNES and PSX/PS2 USB HID Adapter

A WCH CH32X033F8P6 port of the 4NES4SNES/4Play USB HID adapters, with support for NES/SNES or PlayStation/PlayStation 2 controllers (unified firmware, requires different HW).
CH32X033 is cheaper than CH551 in 2026, and supports more USB endpoints, so in theory this might expand back to 5 controllers, as some older code changes allowed.

The project is now somewhat loosely based on [4NES4SNES by Raphnet](https://github.com/raphnet/4nes4snes). This port uses the CH32X033F8P6 and is intended to be built with MounRiver Studio, `riscv-none-embed-gcc`, and the CH32X035 EVT SDK.

> **Hardware warning:** The controller modes use different supply-voltage arrangements. Follow the mode-specific wiring below. Do not power the device using the wrong mode’s supply arrangement.
> **Clarification:** You can only use up to 4x NES/SNES controllers or PSX/PS2 controllers at a time.  You can mix/match NES/SNES controllers or PSX/PS2 controllers, but not both.

## Supported modes

- **NES/SNES mode:** Select by leaving PB12 floating. The design specifies USB VBUS (5 V) at VDD.
- **PSX/PS2 mode:** Select by tying PB12 to GND. The design specifies a 3.3 V LDO at VDD.

PB12 selects the mode; it does **not** regulate or switch the supply voltage. Ensure the supply and controller wiring match the selected mode before powering the board.

## Pinout

The table uses the CH32X033F8P6 TSSOP-20 package pin numbers.

| Package pin | CH32X033 pin | NES/SNES mode | PSX/PS2 mode |
|---:|---|---|---|
| 1 | PB11 | Status LED | Status LED |
| 2 | PB12 | Mode select; leave floating | Mode select; tie to GND |
| 5 | VSS | GND | GND |
| 6 | VDD | USB VBUS, 5 V; add 0.1 µF decoupling | 3.3 V LDO output; add 0.1 µF decoupling |
| 7 | PA0 | Latch output | Command / MOSI output |
| 8 | PA1 | Clock output | Clock output |
| 9 | PA2 | Data #1 input, pull-up | ATT / CS #1 output |
| 10 | PA3 | Data #2 input, pull-up | ATT / CS #2 output |
| 11 | PA4 | Data #3 input, pull-up | ATT / CS #3 output |
| 12 | PA5 | Data #4 input, pull-up | ATT / CS #4 output |
| 13 | PA6 | Multitap I/O output | Data / MISO input, pull-up |
| 14 | PC16 | USB D− | USB D− |
| 15 | PC17 | USB D+ | USB D+ |
| 18 | PB1 | Unused | ACK input, pull-up |

### Decoupling

The pinout specifies a 0.1 µF capacitor between VDD and GND. Place it close to the microcontroller’s supply pins. The board’s power and USB wiring should follow the CH32X033 datasheet and the requirements of the selected controller mode.

## Current status

Untested on real hardware.  Posted only so I don't lose track of it once I get around to soldering it up.

## Hardware and testing notes

- The PSX/PS2 mode uses a 3.3 V supply as specified above.
- The NES/SNES mode uses USB VBUS (5V) directly
- This project is completely untested, both in build chain and in HW.  It is vibe-coded based on CH551-4NES4SNES, as CH551 is less available in 2026.

## Build

**Toolchain:** MounRiver Studio / `riscv-none-embed-gcc` with the CH32X035 EVT SDK.

Open or build the project with the toolchain and SDK versions used by this port. Add the exact build and flashing commands here once they are confirmed for the published repository.

## Credits and license

This project is based on [Raphnet’s 4NES4SNES](https://github.com/raphnet/4nes4snes).
The project is licensed under GPL-2.0.