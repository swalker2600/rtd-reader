# RTD Reader

A battery-powered thermometer for two PT100 probes, built around an ESP32-C3 and two MAX31865 boards. It shows both temperatures on a 2" color display, draws a graph, and has a web page and a small JSON API. It runs from one 18650 cell and switches itself off before the cell gets too low.

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

![The finished reader showing two temperatures](images/rtd-reader.jpg)

| | |
|---|---|
| ![Main screen](images/main-screen.jpg) | ![Graph screen](images/graph-screen.jpg) |
| Main screen | Graph of both sensors, 5 to 50 minutes |
| ![Menu](images/menu-screen.jpg) | ![Reference adjustment](images/ref-screen.jpg) |
| Menu | Calibrating one sensor against the other |

**Using a MAX31865 board with a 3-wire probe? Read [Set the MAX31865 jumpers](#set-the-max31865-jumpers) first.** The trace you have to cut can't be seen, and the traces you can see are the wrong ones.

## How it works

- Each PT100 has its own MAX31865 board, which measures the probe's resistance against a 430 ohm reference resistor. The probes are 3-wire, so the resistance of the cable is cancelled out.
- The display and both MAX31865 boards share one SPI bus. Each has its own CS pin.
- A START button turns the power on. The ESP32-C3 then holds it on, and lets go to switch itself off. No mechanical power switch is needed.
- The 18650 is charged through an XT60 connector from a bench supply. There is no charger inside.

## Parts

- LuatOS CORE-ESP32-C3 board (the 21 x 51 mm version with 32 holes and a CH343 USB chip)
- 2 MAX31865 boards with a 430 ohm reference resistor, for PT100
- 2 PT100 probes, 3-wire
- 2" ST7789 display board, 320x240, with a rotary encoder and a button (59.5 x 69.2 mm)
- TPS63020 buck/boost module with an EN pad, set to 3.3 V
- 18650 cell
- XT60 connector (male)
- 12 mm momentary push button
- Perfboard, about 48 x 44 mm
- 2 resistors 1k, 1 resistor 100k
- 1 capacitor 22 µF
- 1 diode 1N4148
- 1 trim pot 100k, 20 turns
- 1 resistor 10k, for the display's CS line if your ESP32-C3 board has no pull-up on IO02
- Magnets for the lid (6 mm holes), 2 zip ties, screws

## Set the MAX31865 jumpers

The boards arrive set up for 2-wire or 4-wire probes. For a 3-wire probe there is **one cut and two solder blobs**. Do both boards.

![Where to cut and where to solder](images/max31865-3wire-jumpers.jpg)

The photo shows a board that is already finished. Left to right, the three small pads are **24**, **center** and **3**.

![The three steps for the 24/3 jumper](images/max31865-jumper-steps.svg)

1. **Cut the link between the 24 pad and the center pad.** It sits in the narrow gap between those two pads, and you can't see it. Draw a sharp blade through the gap a few times.
2. **Check it with a meter before you solder anything.** 24 to center must not beep. If it still beeps, cut again.
3. **Solder the center pad to the 3 pad** with one blob. It must not touch the 24 pad.
4. **Solder the two pads marked "2/3 Wire" together.**
5. **Leave the pads marked "2 Wire" open.**
6. Measure again: center to 3 beeps, center to 24 does not.

**Don't cut the traces you can see near the jumper.** They connect the jumper pads to the chip.

If the hidden link is still there, the F+ terminal is shorted to ground and the reader says "sensor shorted" whatever you connect.

### Connect the probe

Two of the probe's three wires are connected together inside the probe and usually have the same color. They read close to 0 ohms between them.

| Terminal | Probe wire |
|---|---|
| F+ | one of the matching pair |
| RTD+ | the other one of the pair |
| RTD- | nothing |
| F- | the odd one |

### Test a board without a probe

Connect a 100 ohm resistor from RTD+ to RTD-, and a short wire from F+ to RTD+. The reader should show about 0 °C. With a 1% resistor, up to 3 °C off is normal.

| What you see | What it means |
|---|---|
| About 0 °C | The board works |
| "Sensor shorted" | The 24 link isn't cut, the resistor and the wire have changed places, or nothing is connected |
| "Sensor open / not wired" | The wire from F+ to RTD+ is there but the resistor is missing |

## Power board

![Power board schematic](images/power-board-schematic.svg)

**How it switches**

- **On:** pressing START charges C1 through R1. That raises the EN pin, and the TPS63020 turns on. The ESP32-C3 starts and sets IO01 high, which keeps EN high through R2 and D1.
- **Off:** the ESP32-C3 sets IO01 low. C1 drains through R3, and the power goes off about 5 to 6 seconds later. If the sketch never starts, the power goes off by itself in the same way.
- **When it switches off:** hold the display board's button for 2 seconds, or let the cell drop below 3.0 V for 10 seconds. A warning appears at 3.2 V. It can also switch off by itself after a while without input, see **Auto off** in the [menu](#menu).

**Before you connect the module,** remove its 10k resistor between EN and VIN. With it in place the power never goes off. Measure from EN to VIN with the power off: about 10k means it's still there.

![The resistor to remove on the TPS63020 module](images/tps63020-remove-resistor.jpg)

![Power board with the parts labelled](images/power-board-labelled.jpg)

### Battery voltage

![Battery voltage divider](images/battery-divider-schematic.svg)

The trim pot halves the cell voltage so the ESP32-C3 can read it. **Set it before you connect it to IO00:** turn it until the center pin reads exactly half of what the cell reads. The 10k resistor and the 0.1 µF capacitor are optional. They aren't on the board in the photos, where the center pin goes straight to IO00 as in the power board schematic above.

### Charging

**The XT60 is connected straight to the cell, and there is no protection circuit.** Only use a supply set to 4.2 V with a current limit that suits your cell, check the polarity, and don't leave it unattended. The 3.0 V cutoff is done by the sketch, so it doesn't protect against a short circuit or overcharging. A protected cell or a 1S protection board is a good addition.

**Disconnect the battery before you plug in USB.**

## Wiring

Pin chart for the ESP32-C3 version ([`arduino/rtd-reader-c3`](arduino/rtd-reader-c3)), which uses a LuatOS CORE-ESP32-C3 board. The pins are listed in the order they sit on the board, so they can be soldered one after another.

Both tables start at the **antenna end** and work toward the **USB end**. Left and right are with the **chip side up and USB at the top**. From the back the sides swap, so go by the printed labels.

### Left side (IO02 to IO09)

| # | Pin | Goes to |
|---|---|---|
| 1 | GND | Ground |
| 2 | 3.3V | Spare, handy for the IO02 pull-up |
| 3 | IO02 | Display CS, plus 10k to 3.3V if the display board has no pull-up |
| 4 | IO03 | Display TRA |
| 5 | IO10 | Display PSH |
| 6 | IO06 | Display SDA, MAX31865 #1 SDI, MAX31865 #2 SDI |
| 7 | IO07 | Display TRB |
| 8 | IO11 | Don't use (flash power) |
| 9 | GND | Ground |
| 10 | 3.3V | Spare |
| 11 | IO05 | MAX31865 #1 SDO, MAX31865 #2 SDO |
| 12 | IO04 | Display SCL, MAX31865 #1 CLK, MAX31865 #2 CLK |
| 13 | IO08 | MAX31865 #2 CS |
| 14 | IO09 | MAX31865 #1 CS |
| 15 | +5V | Leave open |
| 16 | GND | Ground |

### Right side (IO00 to EN)

| # | Pin | Goes to |
|---|---|---|
| 1 | GND | Ground |
| 2 | IO00 | Battery trim pot, center pin |
| 3 | IO01 | Power board, power hold (yellow wire) |
| 4 | IO12 | Spare |
| 5 | IO18 | Display K0 |
| 6 | IO19 | Display DC |
| 7 | GND | Ground |
| 8 | RX0 | Leave open (USB serial) |
| 9 | TX0 | Leave open (USB serial) |
| 10 | IO13 | Display BLK |
| 11 | NC | Leave open |
| 12 | EN | Display RES |
| 13 | 3.3V | Power board OUT |
| 14 | GND | Power board GND |
| 15 | PWR | Leave open |
| 16 | +5V | Leave open |

### Power for the other boards

| From | To |
|---|---|
| 3.3V | Display VDD, power pin on both MAX31865 modules |
| GND | Display GND, GND on both MAX31865 modules, battery trim pot - side |
| Battery + | Battery trim pot + side |

Leave RDY open on both MAX31865 modules.

IO08 and IO09 already have 10k pull-ups on the ESP32-C3 board.

Before the first power-up, check that 3.3V and GND aren't shorted, and that the center pin of the trim pot reads half the battery voltage before it's connected to IO00.

Check that the backlight pin (BLK) draws no more than 20 mA before you connect it to IO13. If it draws more, use a transistor.

| | |
|---|---|
| ![Inside the reader](images/inside.jpg) | ![The MAX31865 boards and the power board](images/boards.jpg) |
| Everything in place | The two MAX31865 boards and the power board |

## Enclosure

![The box](images/render-closed.png)

Print these three files from `stl/`:

- `rtd-reader-c3-lid.stl`, with the button cap printed in place
- `rtd-reader-c3-base.stl`
- `rtd-reader-c3-plate.stl`, which drops into the base and holds the boards and the battery. Set it on the print bed in your slicer.

The source is `scad/rtd-reader-c3.scad`. It needs the [HDHingeBox](https://github.com/swalker2600/HDHingeBox) library.

![The parts laid out for printing](images/render-print.png)

## Software

The sketch is in `arduino/rtd-reader-c3/`.

### Arduino IDE settings

- Board: **ESP32C3 Dev Module** (ESP32 core 3.3.12)
- **Flash Mode: DIO.** The board needs it, and it frees IO12 and IO13.
- USB CDC On Boot: Disabled

### Libraries

- Adafruit GFX 1.13.0
- Adafruit ST7735 and ST7789 1.12.0
- Adafruit BusIO 1.17.4
- Adafruit MAX31865 1.6.2, **with the small addition below**
- [qEncoder](https://github.com/swalker2600/vortex-cooler/tree/main/arduino/qEncoder)

**The sketch won't compile until you add one function to the Adafruit MAX31865 library.** It reads the latest value while the chip measures continuously.

In `Adafruit_MAX31865.h`, in the `public:` section:

```cpp
uint16_t readRTDContinuous();
```

At the end of `Adafruit_MAX31865.cpp`:

```cpp
uint16_t Adafruit_MAX31865::readRTDContinuous() {
  uint16_t rtd = readRegister16(MAX31865_RTDMSB_REG);
  return rtd >> 1;  // Remove the fault bit
}
```

Updating the library removes it, so you would have to add it again.

### Your network

1. Copy `secrets.h.example` to `secrets.h` and fill in your WiFi name and password. `secrets.h` is never committed.
2. Set the static IP address near the top of the sketch, or set `USE_STATIC_IP` to `0` for DHCP.
3. Upload once over USB.

### Updates over WiFi

Define `OTA_PASSWORD` in `secrets.h` before the first upload. After that, pick the `rtd-reader` network port in the Arduino IDE. WiFi has to be on in the menu.

## Using it

Press START to switch on. Hold the button next to the knob for 2 seconds to switch off. The backlight goes off after 2 minutes without input, or another time set in the menu, and the first turn or press only wakes the screen.

### Menu

Press the knob to open the menu, turn it to move and press to select. Holding the knob for a second goes back to the main screen from anywhere, and the menu closes by itself after a minute. When the backlight is off, the first turn or press only turns it on.

- **Graph**: both sensors over the last 5, 10, 25 or 50 minutes. Turn to change the time, press to leave.
- **Sensor 1 ref, Sensor 2 ref**: the reference resistor value, in 0.01 ohm steps (faster when spun). The temperature follows as you turn, with the other sensor's temperature and the difference below it, so the two can be matched. Press to save, hold to undo. A short press of K0 goes back to the value in the sketch. Changing the value in the sketch drops the saved one.
- **Brightness**: 5 to 100%. The display follows as you turn.
- **Screen off**: how long the backlight stays on after the last input: 30 seconds, 1, 2, 5, 10 or 30 minutes, or never. The default is 2 minutes.
- **Auto off**: switches the reader off after 15 or 30 minutes, or 1, 2, 4 or 8 hours without input. The default is never. Only the knob and the buttons count as input, not the web page. The display counts down for the last 30 seconds, and any turn or press keeps it on. It can't switch off while USB powers it.
- **WiFi**: turns the radio on or off, and remembers it. While it's off there's no web page and no updates over WiFi.

In **Brightness**, **Screen off** and **Auto off**, press to save and hold to undo, and a short press of K0 goes back to the default.

### Calibration

Each sensor has its own reference value, which corrects for that board and probe together. **The values in the sketch belong to my boards, so set your own.**

1. Fill a cup with crushed ice and just enough water to fill the gaps. Put both probes in, stir, and wait a few minutes.
2. In the menu, open **Sensor 1 ref** and turn the knob until it reads 0.00 °C. Press to save.
3. Do the same for sensor 2.

To match one sensor to the other at any temperature, tie the probe tips together in stirred water and turn the knob until **diff** is close to zero. One click is about 0.006 °C.

### Web page and API

The web page is at the address shown on the display, or at `http://rtd-reader.local`.

| Address | What it returns |
|---|---|
| `/` | web page with both temperatures and a graph |
| `/api/temps` | JSON with both sensors and the battery voltage |
| `/api/temp?ch=0` | one temperature as plain text, `ch` is 0 or 1, `nan` if there's no reading |
| `/api/history` | JSON, the last 50 minutes |
| `/log` | recent log lines |

`/api/temps` looks like this (example values, with the details under `health` left out):

```json
{
  "device": "rtd-reader",
  "uptime_s": 1080,
  "rssi": -58,
  "health": { },
  "battery": { "volts": 3.61, "status": "ok" },
  "channels": [
    { "ch": 0, "name": "Sensor 1", "temp_c": 19.120, "ohms": 107.450, "rref": 431.65,
      "raw": 8157, "status": "ok", "message": "ok", "age_ms": 12, "slope_c_per_min": -0.0210 },
    { "ch": 1, "name": "Sensor 2", "temp_c": 19.060, "ohms": 107.430, "rref": 431.74,
      "raw": 8154, "status": "ok", "message": "ok", "age_ms": 13, "slope_c_per_min": -0.0190 }
  ]
}
```

The graph and the history can't show anything above about 320 °C.

## License

[GPL v3](LICENSE), except for the code below.

The web page's graph uses [Chart.js](https://www.chartjs.org) 4.6.1, which includes [@kurkle/color](https://github.com/kurkle/color). Both are under the MIT License, and an unmodified copy is in `arduino/rtd-reader-c3/chart_js.h`. See [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for their copyright and license notices.

The large numbers on the display use characters from the [DejaVu Sans Condensed Bold](https://dejavu-fonts.github.io) font, in `arduino/rtd-reader-c3/big_font.h`. Its license is in [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) too.

The Arduino libraries you install yourself aren't part of this repository and have their own licenses.
