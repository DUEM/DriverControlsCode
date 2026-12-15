# Driver Controls

Code for the driver controls board in Durham University Solar Car's vehicles. The board reads the driver's switches and dials, tells the motor controller what to do over the CAN bus, and shows the speed on the dashboard.

The `BWSC2027` branch is the main branch and holds the code for the 2027 car. It is all in one file: [BWSC2027/BWSC2027.ino](BWSC2027/BWSC2027.ino).

- [How it works](#how-it-works)
- [The display](#the-display)
- [Wiring](#wiring)
- [CAN messages](#can-messages)
- [Build and upload](#build-and-upload)
- [Branches](#branches)
- [Known issues](#known-issues)

## How it works

```
 switches, dials ──►  Arduino Mega 2560  ──► 7-segment display (I2C)
                        │         ▲
        drive commands  │         │  speed, temperatures, battery
                        ▼         │
                   MCP2515 CAN controller
                        │
                     CAN bus ── motor controller (Tritium WaveSculptor 22),
                                battery management system (Orion), telemetry
```

The driver has two dials. One sets the **target speed** and the other sets the **current**, which is how hard the motor pushes or brakes. The accelerator is an on/off switch: while it is pressed, the motor works towards the target speed using up to the set current.

Each time round the main loop, the board reads the inputs and picks the first row that matches:

| Ignition | Brake | Other switches | Speed sent | Current sent | Result |
|---|---|---|---|---|---|
| Off | any | any | unchanged | 0 | Car coasts |
| On | Pressed | Regen on | 0 | Current dial | Motor brakes the car and charges the battery |
| On | Pressed | Regen off | 0 | 0 | No motor braking |
| On | Released | Accelerator pressed, forward | Speed dial | Current dial | Drives forward |
| On | Released | Accelerator pressed, reverse | Minus speed dial | Current dial | Drives backward |
| On | Released | Accelerator released | unchanged | 0 | Car coasts |

The speed dial gives 30 m/s (108 km/h) at an analogue reading of 800. The current dial gives 100% at 800 and is capped there; 100% is taken as 60 A, which must match the motor controller's own setting. 800 is used instead of 1023 because the dials did not reach full scale when this was set up. Check it again on the V2 board, where the dials run from the board's own 5 V supply.

Timers in the main loop run the other jobs:

| Job | Intended interval | Function |
|---|---|---|
| Send drive commands | 100 ms | `setDriverControls22` |
| Update the display | 200 ms | `dispSpeed` |
| Send the dial setting to telemetry | 1 s | `TelemCANMsg` |

Waiting CAN messages are read twice in every loop, not on a timer (`onCanReceived`).

Each job can run at most once per loop, so a slow loop delays all of them. Printing to the serial monitor is the slowest part, so it is off unless `DEBUG` is defined at the top of the sketch, and runs at 115200 baud. Think about the loop time before adding more prints, and don't lower the baud rate: the motor controller stops driving if it waits more than 250 ms for a drive command ([manual](https://nusolar.github.io/training-f23/pdfs/WaveSculptor22.pdf), section 18.2.1).

The board also runs the motor controller's two cooling fans, based on its heat-sink temperature.

## The display

A four-digit 7-segment display with a colon. The left pair is the target speed and the right pair is the actual speed, both in km/h.

| Part | Meaning |
|---|---|
| Digits 1 and 2 | Target speed, last two digits |
| Dot after digit 1 | Accelerator pressed |
| Dot after digit 2 | Target speed is 100 km/h or more (add 100) |
| Flashing colon | Battery warning |
| Digits 3 and 4 | Actual speed, last two digits |
| Dot after digit 3 | Brake pressed with regen switched on |
| Dot after digit 4 | Actual speed is 100 km/h or more (add 100) |
| `--` instead of actual speed | No speed received from the motor controller for 1 second |

For example, `05.:42` with the dot after the second digit means a target of 105 km/h, an actual speed of 42 km/h and a battery warning.

At start-up every segment lights for 1 second, so you can spot any that have failed. If the display is not found, the car still works and the board looks for it again every 2 seconds.

The battery warning is meant to come on when the battery is above 45 °C, or when any cell is above 4.45 V or below 2.75 V.

## Wiring

A new circuit board, V2, is being built (December 2026). The car still has the older board. The pins below come from the code and have been checked against the V2 design of 20 November 2026 (KiCad project `KiCAD WIP_V2`), but not against the older board. V2 carries an Arduino Mega 2560 Pro Mini, which uses the same chip and upload settings as a full-size Mega 2560.

> **Warning:** this code is not ready for the V2 board. Its direction switch works the opposite way round, so the car would drive backward. See [Known issues](#known-issues).

The switches connect their pin to ground when closed. The pins use the Arduino's internal pull-up resistors, so a broken wire reads the same as an open switch.

| Pin | Connected to | Code reads closed (to ground) as | Code reads open as |
|---|---|---|---|
| 45 | Ignition | On | Off |
| 43 | Regen | On | Off |
| 41 | Direction | Forward (V2 board: **reverse**) | Reverse (V2 board: **forward**) |
| 37 | Brake | Pressed | Released |
| 33 | Accelerator | Pressed | Released |

| Pin | Connected to |
|---|---|
| A0 | Speed dial, or a signal from the telemetry board, chosen by the "auto drive" switch |
| A1 | Current dial |
| 10 | Motor controller cooling fans, speed (PWM) |
| 20, 21 | Display, I2C address `0x70` |
| 50, 51, 52, 53 | MCP2515 CAN controller (SPI, chip select on 53) |

These are on the V2 board, but the code does not use them yet:

| Pin | Connected to |
|---|---|
| 2 | Relay that powers the cooling fans (HIGH = on) |
| 3, 5, 7, 9 | Four small switches, meant for choosing between code versions. They connect to ground, so use `INPUT_PULLUP`. |
| 39 | Second brake contact, closed when the brake is **not** pressed. Comparing it with pin 37 would show a broken brake wire. |
| 32, 34, 36, 38, 40 | Debug lights: accelerator, brake, regen, ignition, CAN |
| A12, A14 | Debug lights: speed dial, current dial |

The debug lights only work when the board's debug switch is on. Pin A3 (accelerator position sensor) is named in the code, but the V2 board has no sensor connected to it.

## CAN messages

The bus runs at 125 kbit/s and the MCP2515 uses an 8 MHz crystal. Values are 32-bit floats, low byte first, unless noted.

**Sent by this board**

| ID | Bytes 0–3 | Bytes 4–7 |
|---|---|---|
| `0x101` Drive command | Target motor speed, rpm (negative = reverse) | Motor current, 0 to 1 |
| `0x102` Power command | 0 | Battery current limit, always 1 (100%) |
| `0x500` Telemetry | Current dial, 0 to about 1.28 (not capped) | Motor current sent, 0 to 1 |

**Read by this board**

| ID | From | Used for |
|---|---|---|
| `0x303` | Motor controller | Actual speed (bytes 4–7, m/s) |
| `0x30B` | Motor controller | Heat-sink temperature (bytes 4–7, °C), for the fan |
| `0x701` | Battery | Temperature (byte 4, °C) |
| `0x702` | Battery | Lowest cell (bytes 0–1) and highest cell (bytes 2–3), whole numbers in units of 0.1 mV |

The MCP2515 ignores every other ID. To read a new one, add it to `setCanFilters` as well as `onCanReceived`.

## Build and upload

You need the Arduino IDE with the **Arduino AVR Boards** package. The code has been built with version 1.8.8 for the Arduino Mega 2560.

1. Clone the repository and stay on the `BWSC2027` branch.
2. In the Arduino IDE settings, set the **sketchbook location** to the repository's `BWSC2027` folder, so the IDE uses the libraries supplied there.
3. Open `BWSC2027.ino` and choose **Arduino Mega or Mega 2560** with the **ATmega2560** processor.
4. Click **Upload**.

Or build it with `arduino-cli`, from the repository folder:

```
arduino-cli compile -b arduino:avr:mega:cpu=atmega2560 --libraries BWSC2027/libraries BWSC2027
```

Test new code with the driven wheel off the ground. To see every input and what is being sent, remove the `//` from `// #define DEBUG` at the top of the sketch, upload it, and set the serial monitor to **115200 baud**. Turn `DEBUG` off again before driving.

Only five of the supplied libraries are used: `autowp-mcp2515`, `Ticker`, `Adafruit_LED_Backpack_Library`, `Adafruit_GFX_Library` and `Adafruit_BusIO`.

## Branches

Each car has its own branch. New work goes on a development branch named `BWSC2027-Development-<initials>-<month and year>-<what it does>`.

| | `BWSC2027` (this branch) | `IESC2026` | `IESC2024` |
|---|---|---|---|
| **Motors** | One (Marand) | One (Marand) | Two (Marand and Gerald), current split 60/40 |
| **Motor controllers** | WaveSculptor 22 | WaveSculptor 22 | WaveSculptor 22 and 20 |
| **Accelerator** | On/off switch | On/off switch | Position sensor, with the switch as a backup |
| **Drive command timer** | 100 ms | 100 ms | 200 ms |
| **Dials reach 100% at** | 800 | 800 | 1024 |
| **Display** | 4 digits | 8 digits | 8 digits |
| **Display shows** | Target and actual speed; dots for accelerator, regen and +100 km/h | Target and actual speed, regen, accelerator, current dial | Target and actual speed, current dial |
| **Speeds of 100 km/h or more** | Shown with a dot | Break the display | Break the display |
| **No speed received** | Shows `--` | Keeps the last speed | Keeps the last speed |
| **Display missing or frozen** | Car keeps working, display is retried | Not handled | Not handled |
| **Battery warning** | Flashing colon | Worked out but not shown | Worked out but not shown |
| **Battery temperature check** | Works | Never triggers (stored as true/false) | Never triggers (stored as true/false) |
| **Second value in `0x500`** | Motor current sent, 0 to 1 | Motor current sent, 0 to 1 | Total current for both motors, in amps |

`BWSC2027-Development-JLCJ-1226-CruiseControl` is for adding cruise control. So far its code is the same as this branch; only a README has been added. The plan is to replace the "auto drive" switch with a push button on pin 19.

## Known issues

Found by reading the code, the V2 board design and, for the drive commands, recordings of the car. The first two only affect the V2 board and must be fixed before it goes in the car.

| Issue | Effect | Cause and possible fix |
|---|---|---|
| **Forward and reverse are swapped on the V2 board** | With the switch set to forward, the car would drive backward. The display does not show it, because it ignores direction. | The board design has pin 41 HIGH for forward, so that a loose wire means forward. The code treats HIGH as reverse. Change `if (rev)` to `if (!rev)` for the V2 board, then check the direction with the driven wheel off the ground. |
| **Cooling fans never turn on with the V2 board** | The motor controller gets no fan cooling. | The fans get their power through a relay switched by pin 2, which the code never uses. Set pin 2 as an output and make it HIGH when the fans are needed. |
| **Drive commands were sent too slowly** (changed, not yet tested on the car) | They went out about every 318 ms, over the motor controller's 250 ms limit, so the motor could cut out between commands. | Each loop printed about 300 characters at 9600 baud. The baud rate is now 115200 and the dashed line is gone, so they should go out about every 100 ms. To check, measure the time between `0x101` messages in a telemetry recording. |
| **Fan slows down when hottest** | Above 65 °C the fan's power setting drops, to about 4% at 66 °C and 24% at 70 °C. | The fan value goes past its maximum of 255 and wraps round. The formula fits 45–65 °C, so the two cases look swapped. |
| **Battery warning is always on** | The colon flashes from start-up, even with a healthy battery. | The lowest cell voltage starts at 0, which counts as too low, and the warning is never cleared. Wait for the first battery message before checking. |
| **Most CAN messages were missed** (changed, not yet tested on the car) | Battery, temperature and speed updates arrived late, and `--` could appear when nothing was wrong. | One message was read every 200 ms. Every waiting message is now read twice in each loop, and the MCP2515 ignores unused IDs. |
| **An old speed could look current** (changed, not yet tested on the car) | If all CAN messages stopped, the last speed could stay on the display instead of `--`. | The last message was processed again when there was no new one. Only new messages are processed now. |
| **An unplugged display may not come back** | It can stay blank after being plugged back in. | Only a frozen connection is detected, not a missing display. Check whether the display replies to each update. |
