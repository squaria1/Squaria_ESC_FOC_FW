# Squaria ESC FOC Firmware

Firmware for the Squaria FOC board based on the STM32G474VBT6. It drives up to
three brushless motors using six-PWM outputs and sensorless control. The default
build uses SimpleFOC for the motor-driver layer; an alternate build uses the
project's bare-metal sine-PWM plant.

This firmware targets the Squaria board and its pinout, not arbitrary ESC
hardware. See [the board pinout](boards/squaria_foc_board_pinout.txt) before
connecting a receiver, motor, or debugger.

## Requirements

### Hardware

- Squaria FOC board with an STM32G474VBT6.
- ST-Link-compatible SWD debugger/programmer (the default PlatformIO upload
  protocol is ST-Link).
- USB data cable for the board's USB CDC serial interface.
- Supported three-phase motors and a power source appropriate for the board,
  gate drivers, and motors.
- Optional: an FS-i6 transmitter paired with an FS-iA6-compatible receiver
  providing six separate PWM channel outputs.

Check the board schematic and component ratings for supply, current, and wiring
limits; this repository does not define a universal motor or battery rating.

### Software

- [PlatformIO Core](https://platformio.org/install/cli) or the PlatformIO IDE
  extension for VS Code.
- Python 3 and `pyserial` to use the USB-to-PlotJuggler bridge.
- [PlotJuggler](https://github.com/facontidavide/PlotJuggler) with a
  JSON-over-UDP data source/plugin to plot bridged telemetry.
- Optional: Doxygen to generate the API documentation in `doc/html/`.

The default PlatformIO environment downloads SimpleFOC automatically on its
first build.

## Installation, build, and upload

Clone the repository and enter its root directory:

```sh
git clone https://github.com/squaria1/Squaria_ESC_FOC_FW.git
cd Squaria_ESC_FOC_FW
```

Build the default firmware:

```sh
pio run -e stm32g474vbt6
```

Build the alternate bare-metal plant:

```sh
pio run -e stm32g474vbt6_baremetal
```

Connect an ST-Link to the board's SWD interface, then build and upload either
environment:

```sh
pio run -e stm32g474vbt6 -t upload
# or
pio run -e stm32g474vbt6_baremetal -t upload
```

The default environment uses SimpleFOC 2.x; the bare-metal environment omits
that library and uses the project's own sine-PWM implementation. Environment
and upload settings are in [platformio.ini](platformio.ini).

## First power-up

1. Secure the board and motor setup. Remove propellers or other loads that
   could cause injury, and use a current-limited supply appropriate for the
   hardware.
2. Keep the receiver's arm switch low and the throttle at minimum, if a
   receiver is connected.
3. Connect USB, upload the firmware, and open the CDC serial port. Firmware
   status and telemetry use USB CDC; USART1 is not the debug console.
4. Confirm the startup text reports `gates OFF`. The outputs remain off until a
   USB speed command or a valid receiver arm command requests motion.
5. Test at low speed with the motor setup secured and clear of people and
   loose objects.

Do not treat USB disconnect, closing a terminal, or stopping the PlotJuggler
bridge as a motor stop. Send `stop` over USB or disarm the receiver with CH6
low. If CH6 remains armed, receiver input can resume commanding the motors
after a USB `stop`.

## USB CDC commands

The firmware accepts one ASCII command per line on the USB CDC port. Commands
are case-insensitive; terminate each with Enter/newline. For example, with
PlatformIO:

```sh
pio device list
pio device monitor -p /dev/ttyACM0 -b 115200
```

Replace `/dev/ttyACM0` with the port shown on your system (for example `COM3`
on Windows). The configured baud rate is nominal for USB CDC. Only one program
can normally own the serial port at a time: close the monitor before starting
the PlotJuggler bridge, and vice versa.

| Command | Effect |
| --- | --- |
| `spin [rad/s]` | Set all three motor targets to the given mechanical speed. With no argument, uses `0.5 rad/s`. |
| `m <0-2> <rad/s>` | Set one motor target: index `0`, `1`, or `2`. |
| `stop` | Turn off all motor gates and clear the run requests. |
| `rate <5-1000>` | Set the normal CSV telemetry rate in Hz. Default is 200 Hz. |
| `cal` | Recalibrate current offsets; requires a measured battery voltage of at least 10 V. |
| `rx` | Print the latest receiver channel pulse measurements and arm/motor-mode state. |
| `cap <1-400>` | Request that many fast-capture samples for motor 0. |
| `capdiv <1-200>` | Set the PWM-sample decimation for fast capture. |
| `torque <0\|1>` | Allow or disallow the observer's torque-control handoff. |
| `recover` | Request one stall-recovery attempt for motor 0. |

Speed values are in mechanical radians per second and are clamped to
`-1000..1000 rad/s`. `spin 0` or an `m` command with a zero target is not a
reliable gate-off command for a motor that is already running; use `stop`.
`recover` and `torque` affect advanced control behavior.

An unrecognized command prints the available command summary. The line
buffer accepts up to 47 ASCII bytes per command.

### Telemetry fields

When a host opens the CDC port and asserts DTR, the firmware emits a CSV header
and data rows. The normal columns are:

- `time`: elapsed seconds; `cmd0..2` and `est0..2`: commanded and estimated
  mechanical speed in rad/s.
- `i0a..i2c`: phase currents in amperes; `vq0..2` and `vstart0..2`: q-axis and
  startup voltage values.
- `vbat`: measured battery voltage; `startup0..2` and `emergency0..2`: state
  flags; `adc_hz` and `telem_hz`: measured sample and telemetry rates.
- `mode0..2`: `0` idle, `1` startup, `2` closed loop, `3` emergency, `4` torque.
- `fast_ia`, `fast_ib`, `fast_ic`, `fast_id`, `fast_iq`, `fast_uq`,
  `fast_theta`, and `fast_est`: decimated motor-0 capture values. These are
  populated when fast capture is requested.

## PlotJuggler over USB

The [bridge script](tools/plotjuggler_usb_bridge.py) reads the firmware's CSV
stream from USB CDC, converts each valid row to a JSON object, and sends it as
a UDP datagram to PlotJuggler. It renames the CSV `time` column to JSON
`timestamp` (seconds) and forwards other non-empty columns by name. It requires
Python 3 and `pyserial`.

Create a Python environment and install the dependency:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install pyserial
```

Start PlotJuggler's JSON-over-UDP data source and configure it to listen on
`127.0.0.1:9870`. Then, from the repository root, start the bridge:

```sh
python tools/plotjuggler_usb_bridge.py --device /dev/ttyACM0
```

The defaults are USB device `/dev/ttyACM0`, nominal baud `115200`, UDP
destination `127.0.0.1`, and port `9870`. Change the device for your system;
for example, on Windows:

```sh
python tools/plotjuggler_usb_bridge.py --device COM3
```

Use `--host` and `--udp-port` if PlotJuggler is listening at a different
address or port. The bridge waits for a recognized CSV header before sending
telemetry. Once running in an interactive terminal, you can type firmware
commands directly into that same terminal, for example:

```text
rate 200
spin 20
stop
```

Send `stop` (and disarm CH6 if receiver control is active) before exiting with
Ctrl+C. Closing the bridge only closes USB/UDP; it does not stop a motor.

## FS-i6 / FS-iA6 PWM receiver

The receiver interface captures six separate 50 Hz PWM pulse channels. It does
not decode iBUS, PPM, or SBUS. Connect the receiver's PWM signal outputs to the
board inputs below and connect receiver ground to board ground. Confirm the
signal voltage is electrically safe for the MCU input; do not connect a
receiver's power rail to a signal pin.

| Receiver channel | Board MCU input | Firmware use |
| --- | --- | --- |
| CH1 | PD3 / RX_CH1 | Captured and reported by `rx`. |
| CH2 | PD4 / RX_CH2 | Captured and reported by `rx`. |
| CH3 | PD7 / RX_CH3 | Throttle/speed command. |
| CH4 | PD6 / RX_CH4 | Captured and reported by `rx`. |
| CH5 | PB4 / RX_CH5 | Low selects motor 0; high selects all three motors. |
| CH6 | PB5 / RX_CH6 | Arm switch: low is safe/disarmed; high arms. |

Configure the transmitter to put throttle on CH3 and switches on CH5 and CH6.
With a typical 20 ms servo frame, the throttle maps approximately from a 1 ms
low pulse (off) to a 2 ms high pulse (full speed, 300 rad/s). CH5 and CH6 use
their low and high switch endpoints; CH6 low disarms. The receiver link should
provide valid PWM frames with a 16-24 ms period.

Before enabling the arm switch, check the channel readings with the USB `rx`
command and confirm CH3 is at minimum, CH6 is low, and CH5 selects the intended
motor set. Use the `rx` output to diagnose missing or invalid channel frames.
Firmware disarms after valid CH6 frames are absent for 1.5 seconds, but this
is not a substitute for configuring and testing the transmitter's failsafe.

## Generate API documentation

With Doxygen installed, generate the HTML documentation from the repository
root:

```sh
cd doc
doxygen Doxyfile
```

The generated site is written to `doc/html/`. The Doxyfile uses the vendored
Doxygen Awesome stylesheet for dark-mode support; the theme follows the
browser/OS color-scheme preference.

