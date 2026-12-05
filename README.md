# PestoLink-Receive

Do you want to Control your ESP32 robot wirelessly over Bluetooth? PestoLink-Receive is the library for you! Once you set up your robot with PestoLink-Receive, you can open the web app [PestoLink-Online](https://github.com/AlfredoSystems/PestoLink-Online), connect to your ESP32 with Bluetooth, and drive your robot in real time!

This library is a BLE alternative to [AlfredoConnect-Receive](https://github.com/AlfredoElectronics/AlfredoConnect-Receive)

### Installation

> **Dashboard beta:** download `PestoLink-Receive-1.14.0-beta.2.zip` from this fork's
> [Releases](https://github.com/Jimit805/PestoLink-Receive/releases) instead of the ZIP in
> step 2. If you installed PestoLink-Receive from the Library Manager before, remove that copy
> first (Library Manager → PestoLink-Receive → Remove), so the IDE can't pick the old one.

1. **Get the Arduino IDE**. If you don't already have it, download it from the [Arduino website](https://www.arduino.cc/en/main/software) and install it.

2. **Download this repository as a ZIP**. Click the green button on this page that says `Code`, then `Download ZIP`.

3. **Add this library to the Arduino IDE**. In the Arduino IDE, Click `Sketch` > `Include Library` > `Add .ZIP Library...`, and select the ZIP file you downloaded.

4. **Configure the Arduino IDE to upload to an ESP32** In the Arduino IDE, click File > Preferences. Paste the following in the Additional Boards Manager URLs field.

`https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`

Then, go to Tools > Board > Boards Manager. Search for “ESP32” and install the package “esp32 by Espressif Systems”.

### Robot Code

1. Create a new sketch in the Arduino IDE and include this library with `#include <PestoLink-Receive.h>`. Call `PestoLink.begin("your robot name")` in `setup()`.

2. Use `PestoLink.getAxis(0)` and `PestoLink.buttonHeld(0)` in `loop()` to read controller input.

3. Select the ESP32 board. Go to Tools > Board and select ESP32 Dev Module from the long list.

4. Select the COM port. Connect the ESP32 to your computer using a micro-USB cable and select the new COM port that appears under Tools > Port. The correct COM port may say (Silicon Labs) next to it. If none of them do, you can unplug and replug the USB to see which COM port disappears and reappears.

5. Upload. Clicking the Upload button (the arrow in the top left pointing right). If the console on the bottom of the window starts showing the text Connecting....._____....., hold down the BOOT button on the ESP32.

### Connecting and Driving

1. Press/click `CONNECT`. A pairing menu will appear, find and select the robot name you chose.

2. After the connection opens, you can now drive your robot!

## Dashboard

The dashboard shows your robot's variables live in the PestoLink website, lets you change
tuning values while the robot runs, and has an Enable/Disable button like FRC's Driver
Station. You list what to show once in `setup()`; the website builds the widgets itself.

It needs a PestoLink-Online build with the dashboard (Chrome or Edge on a computer). Until
it is part of pestol.ink, use **https://jimit805.github.io/PestoLink-Online/**. Turn on
**⚙ → Dashboard (desktop)**, then connect as usual.

Try it first: open `File > Examples > PestoLink-Receive > Dashboard_Basic` (no motors or
sensors needed), then `Dashboard_Tuning` (a heading PID on a NoU3 you can tune live).

### The basics

```cpp
#include <PestoLink-Receive.h>

float shooterRpm = 0;
bool noteLoaded = false;
float shooterKp = 0.4;

void setup() {
  PestoLink.begin("MyRobot");

  Dash.graph("Shooter RPM", &shooterRpm, "rpm").rate(20).group("Shooter");
  Dash.indicator("Note loaded", &noteLoaded).group("Shooter");
  Dash.tune("Shooter kP", &shooterKp, 0, 1, 0.001).group("Shooter");
}

void loop() {
  Dash.update();          // once per loop: sends values, applies changes from the website
  // ... your robot code ...
}
```

You pass a **pointer** to your variable (`&shooterRpm`); Dash reads it (and, for tunables,
writes it) only inside `Dash.update()`, in the same task as `loop()`. So you never need locks,
and a value changed from the website shows up between two runs of your `loop()`.

### What you can show

| Code | Widget | Types |
|---|---|---|
| `Dash.readout("Name", &var, "units")` | name and number | float, double, int, long, bool |
| `Dash.graph("Name", &var, "units")` | live line graph | float, double, int, long |
| `Dash.indicator("Name", &flag)` | green / red light | bool |
| `Dash.tune("Name", &var, min, max, step)` | number box (clamped to min–max) | float, double, int, long |
| `Dash.choice("Name", &index, {"A", "B", "C"})` | dropdown (up to 8 options) | int (0 = first) |
| `Dash.toggle("Name", &flag)` | switch | bool |
| `Dash.button("Name", [] { ... })` | button that runs your code | — |

Add options after any of them:

| Option | What it does |
|---|---|
| `.group("Shooter")` | which group it belongs to. The website can show all groups together or one at a time. No group = "Other". |
| `.rate(20)` | sends per second for readouts, graphs and indicators (default 10). Values are only sent when they change, plus a keep-alive. |
| `.graph("Shooter RPM")` | put this graph on the same plot as another one |
| `.units("rpm")`, `.label("Shooter kP")` | change the units or the displayed name |
| `.disabledOnly()` | the robot refuses changes (or button presses) while enabled |
| `.labels({"Teleop", "Auto"})` | whole-number readouts only: show text instead of the number (value 0 = first label). Good for state machines. |

Limits: 32 items (`#define DASH_MAX_ENTRIES 48` before the include to raise it), names up to
24 characters, groups 16, units 8. Text you pass must stay alive for the whole program:
string literals are fine.

### Changing values from the website

Type a new value and press the ✓ button (or Enter). Nothing is sent until you do. The robot
clamps the value to its min–max, applies it in `Dash.update()`, and replies:

- ✓ green: the robot is using exactly this value
- orange: the robot changed it to fit the range (the box shows what it is really using)
- ✕ red: refused (for example a `.disabledOnly()` value while enabled)
- ⚠ "No reply": the robot didn't answer within a second; press ✓ to try again

A yellow dot and ↺ next to a name mean it differs from the value in your code; ↺ puts the
code value back.

### Enable / Disable

```cpp
void loop() {
  Dash.update();
  if (PestoLink.isEnabled()) {
    drivetrain.arcadeDrive(PestoLink.getAxis(1), PestoLink.getAxis(0));
  } else {
    NoU3.stopMotors();        // every loop while disabled
  }
}
```

`PestoLink.isEnabled()` is true only while the website is connected, its **Enable** button is
on, and its heartbeat arrived in the last 500 ms. **Spacebar**, switching to another window,
closing the tab or losing Bluetooth all disable within half a second. Every new connection
starts disabled. PestoLink never stops motors by itself — your code decides what "disabled"
means. Websites without the dashboard (like pestol.ink today) never enable, so only use
`isEnabled()` if your drivers use the dashboard build.

### Keeping tuned values

**Save to robot** (website) stores the current tunable values in the robot's flash. On the
next power-up they are loaded instead of the values in your code (matched by name, clamped to
the current min–max). The website shows **Saved** with the date, or **Code values**.
**Clear saved** goes back to the code values. Uploading a new program automatically ignores
and erases the old save, so your code is always the starting point after an upload.
`Dash.usingSavedValues()` tells your code which one is running.

To make tuned values permanent, put tunables in a `Config.h` and register them with
`DASH_TUNE`, which also remembers the variable's C++ name:

```cpp
// Config.h
#pragma once
namespace Config {
  inline float turnKp = 0.02f;
  inline float turnKd = 0.001f;
}

// setup()
DASH_TUNE(Config::turnKp, 0, 0.2, 0.001).label("kP").group("Turn PID");
DASH_TUNE(Config::turnKd, 0, 0.02, 0.0001).label("kD").group("Turn PID");
```

Then **Config.h ⬇** on the website downloads a new `Config.h` with the values the robot is
using. Replace yours with it and upload. For toggles and choices, add
`.varName("Config::name")` yourself.

### Bandwidth

Bluetooth carries about 150 messages a second; Dash uses at most 100 by default so driving
always gets through. A few graphs at 20–25 Hz plus some readouts use roughly 30–60. If the
website's link-health line shows drops, lower some `.rate()` values or call
`Dash.setMaxMessagesPerSecond(50)` in `setup()`.

### Troubleshooting

- **No dashboard on the website:** turn on ⚙ → Dashboard (desktop); it's hidden on phones and
  in the mobile layout.
- **"… doesn't have a dashboard":** the robot runs an older PestoLink-Receive.
- **"No reply from the robot":** `Dash.update()` isn't being called, or nothing is registered.
- **Values greyed out:** no data from the robot for 1.5 s (or disconnected: "Stale"). Is
  `Dash.update()` called every loop? A long `delay()` or blocking call in `loop()` stops it.
- **Can't enable:** the robot must report enabled within 1.5 s; check that the robot runs a
  library with the dashboard and that `loop()` isn't stuck.

The Bluetooth message format is documented in [PROTOCOL.md](PROTOCOL.md).
