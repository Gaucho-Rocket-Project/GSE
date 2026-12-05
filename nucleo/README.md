# Nucleo-H753ZI direct Ethernet actuator

This is a **Zephyr C application**, not an Arduino `.ino` sketch. It replaces
only the two-ESP32 actuator path; the controller can still use the original
USB/ESP-NOW path.

```text
laptop --Ethernet/TCP/IPv4--> NUCLEO-H753ZI --PWM/GPIO--> FILL, SRV, IGN
                                             ^
telemetry source --3.3 V UART--> USART2 --TCP--/
```

The command IDs, packet/ACK/telemetry codecs, and actuator state transitions
are parity-checked against `ground/ground.ino` and `vehicle/vehicle.ino`.
Both control implementations use the same TEST/LIVE command sets, pulse bounds
and durations, interlocks, ignition sequence, timed phases, and ALL OFF
behavior. The Ethernet transport intentionally differs in duplicate handling:
it retries with one token and replays the original ACK (64 cached results);
the ESP-NOW receiver drops duplicate tokens (8 cached tokens). Both paths
execute a given token at most once.

| Behavior | ESP32 reference | Nucleo implementation |
| --- | --- | --- |
| TEST commands | 1–4; servo hold ≤5000 ms, IGN pulse ≤2000 ms | Same IDs and limits |
| LIVE commands | 10–19 | Same IDs and transitions |
| Servo outputs | 50 Hz; 500–2500 µs; 2500 µs home | Same values |
| FILL/SRV/IGN interlocks and countdown | In `vehicle.ino` | Same checks in `src/control.c` |
| IGN ON | Requires completed arm; atomically opens SRV | Same |
| IGN OFF / ALL OFF | IGN OFF keeps SRV open; ALL OFF closes both servos and resets IGN | Same |

## Board wiring (provisional; verify before powering outputs)

| Nucleo signal | Function | Electrical requirement |
| --- | --- | --- |
| PA8 / TIM1 CH1 | FILL servo PWM | 50 Hz, 500–2500 µs, 2500 µs home |
| PB1 / TIM3 CH4 | SRV servo PWM | 50 Hz, 500–2500 µs, 2500 µs home |
| PB2 | Ignition request | Active HIGH; drive a suitable ignition driver |
| PD6 / USART2 RX | Telemetry input | 115200 8N1, 3.3 V TTL |
| PD5 / USART2 TX | Telemetry return (optional) | 115200 8N1, 3.3 V TTL |
| RJ45 | Ethernet | Board PHY; JP6 and JP7 must be ON |
| PD8 / PD9 / USART3 | ST-LINK virtual COM console | Firmware log, not actuator telemetry |

**Disconnect the igniter and detach servo horns for initial tests.** PB2 is a
logic output, not an igniter supply. Use an active-high driver and an external
pulldown/physical arming interlock. Servos need a separate adequately rated
5–6 V BEC; do not power them from the Nucleo 3.3 V pin. Common all grounds and
verify signal-level compatibility.

The PA8/PB1/PD5/PD6 assignments are provisional because they were not verified
against a physical MB1364 board in this environment. Their Zephyr v4.4.0
pinctrl symbols were verified. PA2 and PB13 are shared with Arduino connector
functions and are used by Ethernet; check the ST user manual UM2407 and your
board revision for conflicts.

## Network defaults

| Setting | Default |
| --- | --- |
| Nucleo IPv4 | `192.168.10.2/24` |
| Allowed laptop / gateway | `192.168.10.1` |
| Nucleo TCP server port | `14551` |
| Controller laptop source port | Ephemeral (chosen by the OS) |

Use a direct laptop-to-Nucleo cable or an isolated switch. Configure the laptop
adapter to `192.168.10.1/24` (no default gateway needed for this direct link).
The Nucleo accepts one TCP client at a time and only from the configured
allowed laptop IPv4 address. PING/PONG, ACK, and telemetry share that connection.
TCP/CRC/IP filtering is **not authentication or a safety interlock**.

Static addresses are set in `prj.conf` with the Zephyr `NET_CONFIG_*`
settings. The allowed-client constant is `CONFIG_NET_CONFIG_PEER_IPV4_ADDR`.
If addresses change, update both the firmware and controller together and
rebuild/reflash. There is no DHCP in this design.

## Build with Zephyr 4.4.0 / SDK 1.0.1

Prerequisites: Linux/macOS, Python 3.10+, Git, CMake 3.20+, Ninja, Zephyr SDK
1.0.1 (or a GNU Arm Embedded toolchain with `arm-none-eabi-gcc`), and
`dtc` 1.4.6+. Zephyr v4.4.0 is pinned in `west.yml`; its `SDK_VERSION` is
1.0.1, so the installed `zephyr-sdk-1.0.1` is accepted by CMake.

From the repository root:

```bash
python3 -m venv .venv-zephyr
. .venv-zephyr/bin/activate
pip install west
west init -l nucleo
west update
west zephyr-export
pip install -r zephyr/scripts/requirements.txt
west build -p always -b nucleo_h753zi nucleo
```

The resulting application image is `build/zephyr/zephyr.hex` (also `.bin`,
`.elf`, and signed `.hex`). Flash the Intel HEX image; the raw `.bin` can span
large SRAM/DMA gaps on this memory-mapped H7 and is not the preferred image.
Zephyr's flash runner uses OpenOCD when installed:

```bash
west flash
```

If OpenOCD is not on PATH, use STM32CubeProgrammer to program `zephyr.hex` via
the board's ST-LINK, or install an OpenOCD build with STM32H7 support. Follow
the board documentation for power and ST-LINK jumpers. Do not use Arduino IDE
or an `.ino` build for this firmware.

A known-good build should report no Kconfig warnings and must include the
STM32H7 Ethernet DMA sections. With H7 DMA buffers in SRAM2/SRAM3, the linker
map should place `.eth_stm32_desc` and `.eth_stm32_buf` in those regions, not
DTCM. Earlier compile/link validation was done against Zephyr v4.1.0 with a
temporary LLVM/Zig wrapper; after moving the pin to v4.4.0 for SDK 1.0.1,
rebuild with the normal Zephyr SDK and re-check the DMA sections. No image
has been flashed or hardware-validated in this environment, and the validation
image should not replace a normal SDK build for flight or bench use.

## Run the desktop controller

```bash
cd controller
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python src/ground_controller.py
```

Choose **Ethernet / Nucleo H753ZI**, verify the Nucleo IP and TCP port, and
click Connect. The controller opens a TCP connection and sends `PING`; a
returned `PONG` confirms the TCP path. Commands retain the existing fixed-size
`RCK1` binary format. TCP provides reliable ordered delivery, so the controller
writes each command once; the Nucleo retains same-token duplicate protection
for explicitly repeated wire commands. A missing ACK is still not
proof of no actuation.

The same UI keeps TEST pulses, LIVE countdowns, button gating, ALL OFF and
CSV telemetry storage. Disconnecting, switching links, or closing the controller
queues ALL OFF and flushes the TCP write before closing the connection. USB-serial mode remains available for the original ESP32 pair.

## Telemetry

Connect a 3.3 V TTL telemetry source TX to Nucleo PD6 (USART2 RX). The firmware
keeps the latest complete printable-ASCII line (1–200 bytes, CRLF accepted),
samples it at most every 500 ms, and sends a best-effort 215-byte `TLM1`
frame to the laptop over the active TCP connection after PING establishes the
client. There is no retry or onboard storage. The controller turns it into
the existing `TLM <sequence> <uptime_ms> <payload>` line and appends the same
CSV format as the ESP32 path. Set `GSE_DATA_DIR` to override output location.

## Host tests (no ARM toolchain required)

```bash
nucleo/tests/run_host_tests.sh
python3 -m unittest discover -s controller/tests -v
```

The C tests cover CRC known vectors, Python/C command-byte parity, codec
round-trips, interlocks, pulse timing (including uptime wrap), and duplicate
tokens with preserved accepted/rejected results. Python tests cover the codec
and, when Qt native libraries are installed, loopback TCP
framing/dispatch and the final ALL OFF flush.

## Bench validation order

1. Confirm fuse/jumper/power configuration and console boot with outputs
   disconnected. Verify Ethernet link and TCP `PING`/`PONG`.
2. Measure 50 Hz PWM and 2500 µs home on PA8/PB1 with an oscilloscope or servo
   analyzer. Verify pulse limits with horns detached.
3. Measure PB2 LOW at boot, during FILL/SRV operations, IGN ARM, ALL OFF and
   reset. Only then connect an LED/dummy load.
4. Verify all TEST commands and ACK rejections, including duplicate tokens,
   SRV/IGN blocked with FILL open, FILL blocked with SRV/IGN, IGN countdown,
   and IGN ON opening SRV and ignition atomically.
5. Feed printable ASCII/CRLF telemetry and confirm TCP/CSV logging. Test
   overlong, non-printable, partial and idle lines.
6. Test cable loss, reboot and power recovery. Outputs are initialized safe,
   but a live ignition latch remains on until explicitly cleared or power is
   removed; use a physical interlock and never rely on link loss to disarm.
