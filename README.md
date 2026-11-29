<div align="center">

# AutoPathingFTC

**Click-to-path planner and TeleOp generator for FIRST Tech Challenge robots. Draw a path or set up your robot, export a ready-to-run Java OpMode.**

![Java](https://img.shields.io/badge/Java-FTC%20SDK%2012.0-ED8B00?logo=openjdk&logoColor=white)
![JavaScript](https://img.shields.io/badge/JavaScript-Vanilla%20ES2020-F7DF1E?logo=javascript&logoColor=black)
![Swift](https://img.shields.io/badge/Swift-macOS%20App-F05138?logo=swift&logoColor=white)
![Platform](https://img.shields.io/badge/platform-macOS%2012%2B%20%7C%20any%20browser-lightgrey)
![Dependencies](https://img.shields.io/badge/dependencies-0-brightgreen)
![License](https://img.shields.io/github/license/noproblemerr-web/autopathing-ftc)
![Last commit](https://img.shields.io/github/last-commit/noproblemerr-web/autopathing-ftc)
![Status](https://img.shields.io/badge/status-active%20development-blue)

<img src="docs/media/hero.png" alt="AutoPathingFTC planner: waypoints on the field map, inspector panel, and generated Java code" width="900">

</div>

---

## Table of Contents
- [Overview](#overview)
- [Key Features](#key-features)
- [Tech Stack & Architecture](#tech-stack--architecture)
- [Getting Started](#getting-started)
- [Usage](#usage)
- [Configuration](#configuration)
- [Project Structure](#project-structure)
- [Roadmap](#roadmap)
- [License & Author](#license--author)

---

## Overview

Writing FTC autonomous routines by hand usually means guessing coordinates, recompiling, redeploying, and re-testing until the robot ends up roughly where you wanted it. **AutoPathingFTC turns that loop into a visual one:**

1. **Draw:** Click on a top-down field map to drop waypoints. Then drag them, snap them to a grid, and set a heading and behavior for each one.
2. **Preview:** Watch a simulated robot drive the path to catch mistakes before touching hardware.
3. **Export:** Generate a complete, self-contained `LinearOpMode` and send it straight into your Android Studio `TeamCode` folder.

It also generates a full **driver TeleOp** (mecanum drive, shooter flywheel with impact recovery, intake, one-tap auto-drive to shooting spots and back to the start, and a wall tap that removes odometry drift), set up from a clickable **3D robot model** where you assign every motor to a hub and port.

**How it works under the hood:** The generated OpMode reads the robot's pose (X, Y, heading) and velocity from a **goBILDA Pinpoint** odometry computer on every loop. It rotates the field-frame error into the robot frame and runs three independent PID controllers (forward, strafe, turn). Their outputs are mixed into four mecanum wheel powers, which are then normalized. The D term uses Pinpoint's measured velocity, so the robot actively brakes into each target. Integral terms only build up within a few inches of the target and are clamped, which corrects the last fraction of an inch without windup.

The control loop was tuned and verified on a physical competition robot (see [`teamcode/DirekAutoPath.java`](teamcode/DirekAutoPath.java)).

<p align="center"><img src="docs/media/robot-run.gif" alt="Robot following a generated 24-inch box path" width="600"></p>

---

## Key Features

### Planner
- **Four modes** (top mode bar):
  - **🗺️ Path Mode (`Dot 1 → 2 → 3 → 4`):** Plan a sequential multi-waypoint autonomous routine (`@Autonomous` or `@TeleOp`).
  - **🎮 4-Button Mode (`A / B / X / Y → Start`):** Assign each Gamepad 1 face button (`A`, `B`, `X`, `Y`) its own multi-dot route (`A1, A2, ...`) with optional **Auto-Return to Start `(0, 0, 0°)`**, per-button simulation (**▶ Test A/B/X/Y**), and `@TeleOp` export (`DirekFourButtonMacros.java`).
  - **🤖 3D Robot Config:** An orbitable 3D model of the robot (Control Hub, Expansion Hub, Pinpoint, mecanum wheels, shooter flywheel, intake roller). Click any of the 6 motors to set its hub, port, config name and direction (live 3D wiring), set the Pinpoint pod directions and **pod offsets**, preview spin tests, and export the **TeleOp** (`DirekTeleOp5.java`).
  - **⚙️ Motor Tester:** Bench-test one motor on any hub/port with a 1-click gamepad preset and export a standalone tester OpMode.
- **Arena presets:** a **144″ × 144″ season field replica** (tiles `A1`–`F6`, central structure, perimeter elements, loading zones), a 96″ × 96″ practice mat, or a custom size, plus a movable **start spot**, robot footprint and turn-sweep **collision check**, a ruler, and an auto score estimate.
- **Shooting spots:** place any number of shoot spots (`S1`, `S2`, …) with an aim heading; the TeleOp drives to the nearest one.
- **💾 Auto-save:** the arena, start spot, shooting spots, L2 speed and the whole robot config are remembered between launches (browser `localStorage`, also inside the macOS app).
- **Click-to-place waypoints** with a drag-to-edit and numeric inspector.
- **Grid point snapping** (1″, 3″, 6″, 12″ intervals) with visible snap pegs and a live target reticle.
- **Magnetic straight-line lock:** When a dot is within 3″ of the previous dot, the next dot, or the origin, its X or Y locks to match so segments are perfectly horizontal or vertical. Hold <kbd>Shift</kbd> to force axis lock. **Align All Dots** snaps an existing path in one click.
- **Per-waypoint behavior:**
  | Action | Behavior |
  | :--- | :--- |
  | `STOP_AND_WAIT` | PID + velocity brake to ±0.20″ / ±1.0°, wait *n* seconds, continue |
  | `PASS_THROUGH` | Cruise through at full speed and hand off to the next dot within 3.5″ (no deceleration) |
  | `STOP_AND_HOLD` | Final pose lock: actively drives back if the robot is pushed |
- **Built-in simulator** animates translation and rotation using each waypoint's speed and wait settings.
- **Fully offline, zero dependencies:** A single HTML file with embedded WOFF2 pixel fonts. It works on the competition-field Wi-Fi with no internet.

### Generated OpMode
- Complete, compile-ready Java: `@TeleOp` (test mode) or `@Autonomous` (competition).
- Field-to-robot frame rotation, so strafing and turning can happen at the same time.
- Static-friction power floors per axis, so the robot doesn't stall a few inches short of a target.
- **Live gamepad tuning** with no recompiling: flip the forward/strafe/turn direction signs, reset the origin, replay the path, or float the wheels so you can push the robot by hand.

### Generated TeleOp (`DirekTeleOp5`)
<p align="center"><img src="docs/media/robot-config-3d.png" alt="3D Robot Config: click motors to assign hub and port, then export the TeleOp" width="800"></p>

| Gamepad 1 | Action |
| :--- | :--- |
| Sticks / hold <kbd>LB</kbd> | Mecanum drive / slow mode (deadband + gentle curve for fine control) |
| Tap <kbd>L2</kbd> | Auto-drive to the **nearest shooting spot** and hold it (routes around the central structure) |
| Tap <kbd>R3</kbd> | Auto-drive **back to the start spot** and hold it |
| Tap <kbd>L3</kbd> | **Wall Fix:** robot flat against a field wall → snaps that X/Y and the heading to the wall (removes odometry drift); refuses if not near a wall |
| <kbd>A</kbd> / <kbd>X</kbd> / hold <kbd>R2</kbd> | Shooter long / close preset / hold to spin |
| <kbd>D-pad</kbd> | Shooter speed ±1 % / recovery `KP` ±0.25 |
| <kbd>Y</kbd> / hold <kbd>B</kbd> | Intake on-off / spit |
| <kbd>RB</kbd> / <kbd>Back</kbd> | Shooter PID ↔ open loop / re-zero at the start spot |

- **Shooter:** `Base + Boost − Damp` speed recovery after each shot, with **battery-voltage compensation** so shots don't change as the battery drains.
- **Faster loop:** hub bulk caching, Driver Hub redraw every 100 ms, live battery and loop-time readout, rumble when the shooter is up to speed or a spot is locked.
- **Live HTML/ASCII field radar** on the Driver Hub with distance and aim gauges.
- **Auto → TeleOp pose hand-off** through [`teamcode/PoseStorage.java`](teamcode/PoseStorage.java) (copy it into your `TeamCode` folder; the generated Auto and TeleOp both use it).

### Odometry calibration (`DirekOdoCalibrate`)
[`teamcode/DirekOdoCalibrate.java`](teamcode/DirekOdoCalibrate.java) measures the Pinpoint **pod offsets** for you: the robot spins slowly in place, works out where each pod is from how far it rolled, then spins again to verify (X/Y should stay still while turning). It also has a 10-turn **heading test** and a 96″ **push test** for the distance scale. Type the results into **3D Robot Config → ODO** and re-export.

### Native macOS App
- A ~200-line Swift `WKWebView` wrapper with a JS↔native bridge.
- **Send to TeamCode** writes the `.java` file directly into your project. The folder is chosen once and remembered, and **existing files are never overwritten without confirmation.**
- Native Save dialog, clipboard integration, and standard Edit menu shortcuts.

<p align="center"><img src="docs/media/snapping.gif" alt="Grid snapping and straight-line lock in action" width="700"></p>

---

## Tech Stack & Architecture

| Layer | Technology |
| :--- | :--- |
| Planner UI | HTML5 Canvas, vanilla JavaScript, CSS (Ore-UI-inspired block theme) |
| Desktop wrapper | Swift, Cocoa, WebKit (`WKWebView`, `WKScriptMessageHandler`) |
| Robot code | Java, FTC SDK 12.0 (`LinearOpMode`, `DcMotorEx`, `GoBildaPinpointDriver`) |
| Hardware | REV Control Hub · goBILDA Pinpoint Odometry Computer · 2× goBILDA 4-Bar odometry pods · 4-motor mecanum drivetrain |
| Build | `swiftc` + `codesign` via a shell script (no Xcode project needed) |

```mermaid
flowchart LR
    subgraph Planner["Planner (app/web/index.html)"]
        UI["Canvas field map<br/>+ waypoint inspector"] --> Snap["Grid snap +<br/>straight-line lock"]
        Snap --> Model["Waypoint model<br/>(x, y, heading, action, wait, speed)"]
        Model --> Sim["Simulator"]
        Model --> Gen["Java code generator"]
    end
    Gen -->|"browser: download"| File[".java file"]
    Gen -->|"macOS: autoPathBridge"| Swift["Swift WKWebView host"]
    Swift -->|"Send to TeamCode"| TC["Android Studio<br/>TeamCode/"]
    TC -->|"Gradle build + install"| Hub["REV Control Hub"]
    Hub --> Loop["OpMode loop:<br/>Pinpoint pose → robot-frame error →<br/>3× PID → mecanum mixing"]
```

**Coordinate convention** (matches Pinpoint defaults once the pods are configured):

| Axis | Positive direction | On the planner map |
| :--- | :--- | :--- |
| `X` | Robot forward | Up |
| `Y` | Robot left | Left |
| Heading | Counter-clockwise | Counter-clockwise |

---

## Getting Started

### Prerequisites
| Requirement | Version | Needed for |
| :--- | :--- | :--- |
| Any modern browser | Chrome / Safari / Firefox / Edge | Web planner |
| macOS | 12 Monterey or later | Native app |
| Xcode Command Line Tools (`swiftc`) | Swift 5.7+ | Building the native app |
| Android Studio + FTC SDK | Tested on SDK 12.0 | Running generated OpModes |
| goBILDA Pinpoint + 2 dead-wheel pods | — | Odometry on the robot |

### Installation

```bash
# 1. Clone
git clone https://github.com/noproblemerr-web/autopathing-ftc.git
cd autopathing-ftc

# 2a. Web version: nothing to install
open app/web/index.html            # or: make serve → http://localhost:8000

# 2b. Native macOS app
xcode-select --install             # skip if swiftc is already available
cp .env.example .env               # optional: customize bundle ID / signing / install dir
make install                       # builds build/AutoPathingFTC.app and copies it to /Applications
```

> **Gatekeeper note:** Locally built apps are ad-hoc signed. If macOS blocks the first launch, right-click the app → **Open**, or set `SIGN_IDENTITY` in `.env` to your Developer ID.

---

## Usage

1. **Configure the robot once.** Open the generated code (or [`teamcode/DirekAutoPath.java`](teamcode/DirekAutoPath.java)) and match the hardware names and directions to your Robot Controller configuration (see [Configuration](#configuration)).
2. **Plan.** Click the map to add dots, then set `Heading`, `Action`, `Wait`, and `Max Spd` for each one. Use the presets (**Baseline**, **24″ Box**, **S-Curve**, **Out & Back**) as starting points.
3. **Simulate.** Press **▶ Simulate** to preview.
4. **Export.** Enter a unique **OpMode Class Name**, then:
   - **⚡ Send to TeamCode** (macOS app) writes `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/<ClassName>.java`
   - **⬇ Save .java File** or **📋 Copy Code** works in any browser
5. **Deploy.** Build and run from Android Studio, select `<ClassName> (Visual Planner)` on the Driver Hub, and keep the robot still for about 1 s during INIT so the Pinpoint IMU can calibrate.
6. **TeleOp.** In **🤖 3D Robot Config**, match each motor's hub/port/name to your Robot Controller config, place your start spot and shooting spots on the arena map, then export. Copy [`teamcode/PoseStorage.java`](teamcode/PoseStorage.java) into `TeamCode` once.
7. **Calibrate odometry.** Run [`DirekOdoCalibrate`](teamcode/DirekOdoCalibrate.java) → **A**, enter the pod offsets in **3D Robot Config → ODO**, and re-export your OpModes.

**Input → Output**

| Input | Output |
| :--- | :--- |
| Waypoints: `x`, `y` (in), `heading` (°), `action`, `wait` (s), `maxSpeed` (0.15–1.0) | A single `<ClassName>.java` `LinearOpMode` with the path embedded as a `Waypoint[] PATH` array |

**Gamepad 1 controls (generated OpMode)**

| Button | Action |
| :--- | :--- |
| <kbd>RB</kbd> / <kbd>D-pad ↑</kbd> | Replay path from waypoint 1 |
| <kbd>A</kbd> | Reset origin `(0, 0, 0°)` at the current pose and restart |
| Hold <kbd>LB</kbd> | Pause and float the wheels (push the robot by hand) |
| <kbd>X</kbd> / <kbd>Y</kbd> / <kbd>B</kbd> | Flip forward / strafe / turn direction sign |

**Gamepad 1 controls (`DirekFourButtonMacros` — 4-Button Macros)**

| Button | Action |
| :--- | :--- |
| <kbd>A</kbd> / <kbd>B</kbd> / <kbd>X</kbd> / <kbd>Y</kbd> | Run that button's multi-dot `Waypoint[]` macro (and auto-return to Start if enabled) |
| <kbd>Left Stick</kbd> / <kbd>Right Stick</kbd> / <kbd>RB</kbd> | Cancel any running macro and return immediately to manual mecanum drive |
| <kbd>D-pad ↑</kbd> | Return directly to Starting Origin `(0, 0, 0°)` |
| <kbd>D-pad ↓</kbd> | Re-zero Starting Origin `(0, 0, 0°)` at current robot pose |
| Hold <kbd>LB</kbd> | Float wheels (`ZeroPowerBehavior.FLOAT`) to push robot freely by hand |

---

## Configuration

### Environment (`.env`)
No secrets or API keys are required. `.env` only customizes the local build:

| Variable | Default | Purpose |
| :--- | :--- | :--- |
| `APP_NAME` | `AutoPathingFTC` | App bundle and executable name |
| `BUNDLE_ID` | from `Info.plist` | Reverse-DNS identifier |
| `SIGN_IDENTITY` | `-` (ad-hoc) | `codesign` identity |
| `INSTALL_DIR` | `/Applications` | Target folder for `make install` |
| `AUTOPATHING_TEAMCODE_DIR` | *(unset)* | Overrides the TeamCode folder when the app is launched from a terminal |

Inside the app, you can change the TeamCode folder at any time with **File ▸ Set TeamCode Folder…** (<kbd>⌘T</kbd>).

### Robot constants (in the generated OpMode)
```java
// Hardware names: must match your Robot Controller configuration
private static final String PINPOINT_NAME    = "odo";
private static final String FRONT_RIGHT_NAME = "motor1";
private static final String BACK_RIGHT_NAME  = "motor2";
private static final String FRONT_LEFT_NAME  = "motor3";
private static final String BACK_LEFT_NAME   = "motor4";

// Pod directions + sign multipliers: verify with the gamepad X/Y/B toggles, then hardcode
odo.setEncoderDirections(EncoderDirection.FORWARD, EncoderDirection.REVERSED);
// Pod offsets (mm) from the turning center: X pod left (+) / right (-), Y pod forward (+) / back (-)
// Measure with DirekOdoCalibrate, then set them in 3D Robot Config → ODO
odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
private double forwardSign = -1.0, strafeSign = 1.0, turnSign = 1.0;
```

| Gain | Forward | Strafe | Heading |
| :--- | :--- | :--- | :--- |
| `KP` | 0.085 | 0.130 | 1.05 |
| `KI` | 0.025 | 0.045 | 0.15 |
| `KD` | 0.012 | 0.015 | 0.04 |
| Min power | 0.075 | 0.135 | 0.09 |

> These gains were tuned for one specific robot. Start with low `maxSpeed` (≈0.4) on a new drivetrain and adjust `KP` first.

---

## Project Structure

```text
autopathing-ftc/
├── app/
│   ├── web/
│   │   └── index.html            # Planner: UI, snapping, simulator, Java generator (single file, offline)
│   └── macos/
│       ├── main.swift            # WKWebView host + JS bridge (copy / save / send to TeamCode)
│       └── Info.plist
├── teamcode/
│   ├── DirekAutoPath.java           # Reference follower: verified on hardware (STOP_AND_WAIT path)
│   ├── DirekAutoPathV2.java         # Experimental: full-speed PASS_THROUGH cruise mode
│   ├── DirekFourButtonMacros.java   # TeleOp 4-button (A/B/X/Y) multi-dot macro follower
│   ├── DirekTeleOp5.java            # Generated driver TeleOp (drive, shooter, intake, L2/R3 auto-drive, L3 wall fix)
│   ├── DirekOdoCalibrate.java       # Pinpoint pod-offset / heading / push-test calibration tool
│   └── PoseStorage.java             # Shares the end-of-Auto pose with TeleOp (needed by generated OpModes)
├── assets/
│   └── fonts/                    # Source WOFF2 fonts (embedded in index.html) + OFL licenses
├── scripts/
│   └── build-macos-app.sh        # swiftc → .app bundle → codesign → optional install
├── docs/
│   └── media/                    # Screenshots / GIFs referenced by this README
├── .env.example
├── .gitignore
├── Makefile                      # make app | install | serve | clean
├── LICENSE
├── THIRD_PARTY_NOTICES.md
└── README.md
```

---

## Roadmap

- [x] **Remember the setup:** arena, start spot, shooting spots and robot config are auto-saved between launches.
- [x] **Full-field mode:** 144″ season field replica with absolute start poses and a robot-footprint collision check.
- [ ] **Path files:** Save and load paths as JSON, with undo/redo, so routines can be versioned and shared between team members.
- [ ] **Alliance mirroring:** One-click red/blue mirroring of paths, start spots and shooting spots.
- [ ] **Camera relocalization:** Correct odometry drift automatically from AprilTags.
- [ ] **Smoother motion:** Trapezoidal velocity profiling and Bézier/spline segments with heading interpolation, plus live telemetry playback overlaid on the planned path (via FTC Dashboard).

---

## License & Author

Distributed under the **MIT License**. See [`LICENSE`](LICENSE).
Bundled fonts (Silkscreen, Pixelify Sans) are under the SIL Open Font License 1.1. See [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).

**Author:** [@noproblemerr-web](https://github.com/noproblemerr-web)

<sub>FIRST® and FIRST® Tech Challenge are registered trademarks of FIRST®, which is not affiliated with this project. The visual style is inspired by community "Ore UI" designs; this project is not affiliated with or endorsed by Mojang Studios or Microsoft.</sub>
