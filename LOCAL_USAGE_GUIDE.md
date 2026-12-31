# Local usage guide

This guide covers the Windows setup used in this workspace, a hardware-free
preview, and the next steps for trying the example on a robot. Docker is not
needed.

## What this project does

- **Firmware** runs on the robot's controller and handles sensors and motors.
  This repository's firmware targets the legacy NyBoard Bittle and Nybble.
  Bittle X and Nybble Q use the separate
  [OpenCatESP32 repository](https://github.com/PetoiCamp/OpenCatEsp32-Quadruped-Robot).
- **Petoi Desktop App** is a Python desktop application for firmware upload,
  calibration, and composing skills. It is not a browser application.
- **Python API** lets a computer send commands to a connected robot. A skill
  is a named posture or movement provided by the robot's firmware.

The desktop app has already been opened in this workspace. Opening it does not
establish that a robot is connected or calibrated.

## Reopen the desktop app

In VS Code, choose **Terminal > Run Task > Run Petoi Desktop App**. The task
was created locally for this workspace. Alternatively, open PowerShell in the
repository root and run:

```powershell
Set-Location .\pyUI
& ..\.venv\Scripts\python.exe UI.py
```

The working directory must be `pyUI` because the app uses relative paths for
its resources. To return to the repository root in the same terminal, run
`Set-Location ..`.

### Set up a fresh Windows checkout

Install Python 3 with Tkinter and Git, then open PowerShell in the repository
root. Create an isolated environment and install the app and API dependencies:

```powershell
py -3 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install pyserial pillow
& .\.venv\Scripts\python.exe -m pip install -r .\OpenCatPythonAPI\requirements.txt
```

The API requirements install `petoi-robot` from a Git repository, so Git and
internet access are needed. The API dependency is only needed for examples
that control a real robot; the desktop app uses `pyserial` and `pillow`. If
Tkinter is missing, install it with your Python distribution. You can check it
with `& .\.venv\Scripts\python.exe -m tkinter`.

## Exercise 1: preview a routine without a robot

From the repository root:

```powershell
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\demos\previewExample.py
```

This runs [petoiRobotExample.py](OpenCatPythonAPI/demos/petoiRobotExample.py)
with a mock robot API. It prints the calls instead of connecting to a device:

```text
Preview only: no robot connection or physical simulation.
SIMULATED autoConnect()
SIMULATED sendSkillStr('ksit', 3)
SIMULATED sendSkillStr('kup', 3)
SIMULATED rotateJoints('M', [0, 60], 1)
SIMULATED play(...)
SIMULATED closePort()
```

The actual melody output contains its complete list of notes and durations.
This preview checks the sequence of calls; it does **not** simulate the robot,
test the real API, confirm firmware compatibility, or verify a serial connection.

Read the example alongside its output:

1. `autoConnect()` looks for a robot connection in a real run.
2. `sendSkillStr('ksit', 3)` requests the sit skill and waits 3 seconds.
   `kup` requests another named posture.
3. `rotateJoints('M', absValList(0, 60), 1)` requests joint 0 at 60 degrees
   and waits 1 second.
4. `play(...)` sends a sequence of note/duration pairs.
5. `closePort()` closes the connection.

Try changing a wait time in the example and rerunning the preview. Restore it
or choose appropriate values before using a real robot.

## Exercise 2: run on a compatible robot

**The commands below move a physical robot.** First identify the robot model,
board version, and installed firmware. Follow the manufacturer's assembly and
calibration instructions for that exact model. A preassembled robot may
already have compatible firmware; do not reflash it merely to run an example.
See the [desktop app documentation](https://docs.petoi.com/desktop-app) and
[calibration guide](https://docs.petoi.com/desktop-app/calibrator).

1. Charge and power the robot, and connect it using its compatible USB adapter
   or supported Bluetooth connection. Check Windows **Device Manager > Ports
   (COM & LPT)** for the appropriate port; install the adapter's driver if
   necessary.
2. Select the correct model in the desktop app and calibrate if needed.
   Calibration can move servos, so follow the model-specific instructions.
3. Put the robot on a clear, stable surface. Keep hands and obstacles away
   from its joints and be ready to switch power off. Confirm the head or joint
   can safely move to the example's requested angle.
4. Disconnect other robots and close the desktop app's connection and any
   serial monitor. The example uses automatic port detection; do not use it
   when you cannot identify which device it will control.
5. From the repository root, run:

   ```powershell
   & .\.venv\Scripts\python.exe .\OpenCatPythonAPI\demos\petoiRobotExample.py
   ```

Expected behavior is a sit posture, an up posture, a joint movement, and a
melody. Hardware execution has not been verified in this workspace. If a
movement is unexpected or a servo strains, switch off the robot and check
calibration and model compatibility before continuing.

## Can I use a phone or another laptop instead?

- **Laptop without a robot:** yes. Run the desktop app, read the source, and
  use the preview above. The laptop does not replace the robot controller,
  sensors, or servos, and the preview is not a physics simulator.
- **Laptop with a compatible robot:** yes. The laptop can send commands over
  a supported USB or Bluetooth connection after the robot is set up.
- **Phone with a compatible robot:** Petoi offers a
  [mobile app](https://docs.petoi.com/mobile-app/app-guide) for supported
  robot/Bluetooth configurations. The phone acts as a controller; it does not
  replace the robot hardware or run this desktop application.
- **Phone or laptop without a robot:** Petoi links to an
  [online Bittle X simulator](https://www.petoi.com/pages/bittle-x-robot-dog-simulator)
  for exploration. It is a separate online product experience, not this
  repository's firmware or the Python preview, and compatibility depends on
  the device/browser.

## Customer demo: from a code example to a virtual posture

This is a **manual, side-by-side demonstration**, not an automated integration.
The local Python preview and the browser simulator do not communicate with one
another. The simulator runs its own Bittle X / ESP32 project; the firmware in
this repository targets the older NyBoard. Matching command names illustrate
the concept, but do not prove identical behavior across firmware or hardware.

1. Open the [Bittle X simulator](https://www.petoi.com/pages/bittle-x-robot-dog-simulator)
   on a laptop. Wait for the robot scene to load. Close any promotional popup
   that covers the controls.
2. Click **Mode** to show the editor and serial input. Click **STAND** to put
   the virtual robot in a known posture. If it has fallen, use **RECOVER**,
   then **STAND**.
3. In VS Code, open
   [petoiRobotExample.py](OpenCatPythonAPI/demos/petoiRobotExample.py) and
   point out `sendSkillStr('ksit', 3)`. From the repository root, run:

   ```powershell
   & .\.venv\Scripts\python.exe .\OpenCatPythonAPI\demos\previewExample.py
   ```

   Point out the `SIMULATED sendSkillStr('ksit', 3)` line. Explain that this
   is a mock call: it has not sent anything to the simulator.
4. In the simulator's **serial monitor input**, type `ksit` and click **Send**.
   The virtual robot should sit. This is the manual handoff from the command
   shown in the code to a separate simulator.
5. Type `kbalance` and click **Send** to return to a balanced standing posture.
   Wait for each action to finish before sending the next. If the scene becomes
   unstable, use **RECOVER** or **Reset**.

Suggested narration: “The Python example expresses a sit command. We first
preview the API call locally, then manually send the matching command to a
virtual Bittle X to see the posture. This is not yet a live connection between
the two systems.” The simulator also lets you experiment with its own code in
the browser, but that is a separate ESP32 project.

The simulator's `ksit` and `kbalance` inputs were tried manually in the
browser; the robot changed posture. Performance depends on the browser and
computer. No physical robot or automated Python-to-simulator connection was
tested. A genuine automated end-to-end demo requires a documented simulator
control interface or a separately implemented and verified integration.

## Automated Simulator Adapter & Robotic Use Cases

This repository includes a Playwright-backed adapter in
[OpenCatPythonAPI/simulator/](OpenCatPythonAPI/simulator) that connects Python
directly to the hosted [Bittle X simulator](https://bittlex-sim.petoi.com/),
dispatches OpenCat serial commands, samples physics telemetry (joint angles,
upright alignment `up.z`, roll/pitch/yaw, 3D displacement, and simulated vs.
wall-clock timing), and produces customer-ready Markdown/JSON scorecards.

### Install simulator dependencies

```powershell
& .\.venv\Scripts\python.exe -m pip install -r .\OpenCatPythonAPI\simulator\requirements-sim.txt
```

The adapter uses locally installed Chrome or Microsoft Edge by default
(`--channel chrome` with automatic fallback to `msedge`), so no extra browser
download or Docker container is required.

### Run measurable customer demos

From the repository root:

```powershell
# Run the customer-facing Autonomous Patrol & Inspection Mission (live browser window)
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite mission --headed --md-out .\simulator-report.md --json-out .\simulator-report.json

# Run this repository's unmodified petoiRobotExample.py directly on the live simulator
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite repo-example --headed

# Run all 4 advanced real-world robotic use cases (live browser window)
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite advanced --headed --md-out .\simulator-report.md --json-out .\simulator-report.json

# Run all 10 robotic use-case suites (baseline + advanced)
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite all --md-out .\simulator-report.md
```

Available suites:

- `repo-example`: Runs `OpenCatPythonAPI/demos/petoiRobotExample.py` via `PetoiRobotSimulatorProxy`.
- `posture`: Balance, sit, buttUp, stretch, up, and balance stability checks.
- `joints`: Head-pan scan (`m 0 -45`, `m 0 45`, `m 0 0`) and simultaneous multi-joint (`i`) sweep.
- `gait`: Forward walk (`kwkF`), trot (`ktrF`), and spin turns (`kvtL`, `kvtR`) with displacement and yaw metrics.
- `recovery`: Expressive/dynamic behaviors (`khi`, `kpu`) plus recovery (`krc`) and upright validation.
- `mission`: End-to-end patrol, halt, left/right head inspection scan, greet, sit standby, and rest.
- `nav`: Closed-loop L-shaped corridor navigation using live yaw telemetry feedback (`kwkF`, `kvtL`/`kvtR`).
- `confined`: Low-clearance crawl entry (`kcrF`), ground/panoramic inspection (`ksnf`, `kck`, head scan), and reverse extraction (`kbk`).
- `fault-recovery`: Roll disturbance injection (`krl`), attitude-loss verification, closed-loop self-righting (`krc`), and post-fault walk verification.
- `terrain`: Multi-gait terrain adaptation (`kcrF`, `kwkF`, `kwkL`, `kwkR`, `ktrF`), braced payload table stance (`ktbl`), audio status tone, and rest.
- `advanced`: Runs all 4 advanced real-world suites (`nav`, `confined`, `fault-recovery`, `terrain`).

Run the unit test suite (no browser required):

```powershell
& .\.venv\Scripts\python.exe -m pytest -v .\tests\test_simulator_adapter.py
```

## Troubleshooting

- **No COM port:** check the adapter, USB data cable, driver, and robot power.
  Use the connection instructions for the exact board.
- **Port busy:** close other tools using the port before trying again.
- **Missing Python module:** use the repository's `.venv` interpreter and
  repeat the relevant installation command under the fresh-checkout section.
- **Wrong resource or image errors:** start the desktop app from `pyUI`.
- **Robot does not respond:** check model, firmware, connection, battery, and
  calibration. A successful preview does not test any of these.
