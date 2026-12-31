# SKILLS.md

Reusable agent skills for developing robotic use cases, running them in sync with the hosted Bittle X browser simulator, and transitioning them onto physical Petoi hardware for live customer demonstrations.

See [AGENTS.md](./AGENTS.md) for repository architecture, environment commands, and safety guardrails.

---

## Skill Index

1. [`create-robotic-usecase`](#skill-1-create-robotic-usecase) — Design, implement, wire into CLI, and test a new measurable robotic use case.
2. [`run-simulator-sync`](#skill-2-run-simulator-sync) — Operate the hosted Bittle X browser simulator in sync with Python code and telemetry sampling.
3. [`sim-to-real-demo`](#skill-3-sim-to-real-demo) — Bring a simulator-verified use case into the real world on a physical robot for a customer demo.
4. [`generate-customer-demo-report`](#skill-4-generate-customer-demo-report) — Generate and present customer-ready Markdown/JSON KPI scorecards.

---

## Skill 1: `create-robotic-usecase`

**When to use:** The user asks to add a new robotic behavior, mission, benchmark, or customer demo scenario (e.g., obstacle-avoidance routine, greeting workflow, gait comparison, endurance cycle, or joint calibration verification).

### Inputs to Gather or Infer
- **Use-case name & customer story** (what real-world scenario it demonstrates).
- **OpenCat command sequence** (skills like `kbalance`, `ksit`, `kwkF`, `ktrF`, `kvtL`, `kvtR`, `khi`, `kpu`, `krc`, `d`; direct joints `m <idx> <deg>` or `i <idx> <deg> ...`; buzzer `b <note> <dur> ...`).
- **Quantitative pass/fail KPIs** (acknowledgments, `min_up_z`, `max_abs_roll_deg`, `max_joint_swing_deg`, `displacement_m`, `yaw_change_deg`, zero falls/drops).

### Step-by-Step Procedure

1. **Inspect existing patterns** in `OpenCatPythonAPI/simulator/usecases.py` and `OpenCatPythonAPI/simulator/adapter.py`.
2. **Design the sequence with safe transitions**:
   - Start from a known upright pose (`kbalance` or `kup`).
   - Give gaits longer observation windows (`observe_s=4.5..5.0`) than static postures (`observe_s=2.5..3.5`), because the browser WASM physics runs below 1.0x real time.
   - End with a controlled pose (`kbalance`, `ksit`, or `d`).
3. **Implement the use-case function** in `OpenCatPythonAPI/simulator/usecases.py` following this contract:
   ```python
   def run_<name>_usecase(
       adapter: BittleXSimulatorAdapter,
       *,
       observe_s: float = 3.0,
   ) -> UseCaseResult:
       plan = [
           ("kbalance", observe_s),
           # ... commands ...
       ]
       steps = [adapter.send_command(cmd, observe_s=obs) for cmd, obs in plan]

       all_acked = all(s.acknowledged for s in steps)
       no_falls = not any(s.fall_detected or s.drop_detected for s in steps)
       min_up_z = min(s.min_up_z for s in steps)
       peak_swing = max(s.max_joint_swing_deg for s in steps)

       checks = [
           _check("all_commands_acknowledged", all_acked, f"{sum(s.acknowledged for s in steps)}/{len(steps)} acked"),
           _check("zero_falls", no_falls, "no IMU fall-over or drop detected"),
           _check("upright_maintained", min_up_z > 0.65, f"min up.z = {min_up_z:.2f} (threshold > 0.65)"),
           _check("motion_observed", peak_swing > 10.0, f"peak swing = {peak_swing:.1f} deg (threshold > 10.0 deg)"),
       ]
       return UseCaseResult(
           name="Human-Readable Use Case Name",
           description="One-sentence description of what this validates.",
           passed=all(c["passed"] for c in checks),
           summary=f"min up.z={min_up_z:.2f}, peak swing={peak_swing:.1f} deg",
           metrics={
               "min_up_z": min_up_z,
               "peak_swing_deg": peak_swing,
               "total_displacement_m": sum(s.displacement_m for s in steps),
           },
           checks=checks,
           steps=steps,
       )
   ```
   - Use **ASCII-only** units (`deg`, `m`, `s`, `Delta`) so Windows `cp1252` consoles never fail.
4. **Export and wire into CLI**:
   - Export the function in `OpenCatPythonAPI/simulator/__init__.py`.
   - Add it to `run_all_usecases()` in `OpenCatPythonAPI/simulator/usecases.py` (if part of the full suite).
   - Add a `--suite <slug>` choice and dispatch branch in `OpenCatPythonAPI/simulator/run_demo.py`.
5. **Add unit tests** in `tests/test_simulator_adapter.py`:
   - Test both the happy path (with `FakePage`) and at least one failure condition (e.g., `inject_fall=True` or unacknowledged command).
   - Run `& .\.venv\Scripts\python.exe -m pytest -v .\tests\test_simulator_adapter.py`.
6. **Verify live against the simulator** (using [`run-simulator-sync`](#skill-2-run-simulator-sync)) and update `LOCAL_USAGE_GUIDE.md` if a new CLI suite was added.

---

## Skill 2: `run-simulator-sync`

**When to use:** You need to drive the hosted Bittle X browser simulator (`https://bittlex-sim.petoi.com/`) in lockstep with Python scripts, inspect live physics telemetry, or debug command timing/acknowledgment issues.

### How Synchronization Works

The adapter (`OpenCatPythonAPI/simulator/adapter.py`) synchronizes Python with the WebAssembly ESP32 simulator across four stages:

1. **Browser & WASM Ready**: Launches Chrome (falling back to Edge, then bundled Chromium) and waits for `window.bittleTestSimulator.hybrid`.
2. **Firmware Boot Sync**: Opens the serial input (clicks **Mode** if hidden) and polls `#serialMonitor` until `Ready!` appears (typically 20–35s wall time).
3. **Command-Ack Sync**: Records the current `#serialMonitor` offset (`mark`), sends the command via `#serialInput` + `Enter`, and polls until `_serial_acknowledges(delta, expected_ack)` succeeds (up to `command_timeout_s`, default `25.0s`).
4. **Telemetry Sampling Window**: Continues polling `hybrid.joint_q()`, `hybrid.time()`, and `sim.realtimeRatio` for `observe_s` seconds to capture:
   - `q[0..3]`: body quaternion `(qx, qy, qz, qw)` -> `up_z`, `roll_deg`, `pitch_deg`, `yaw_deg`
   - `q[4..6]`: body 3D position `(x, y, z)` -> planar `displacement_m`
   - `q[7..15]`: 9 servo joint angles (head + 8 legs) -> `joint_ranges_deg`, `max_joint_swing_deg`

### Operating Modes

- **Headed live demo mode (visible browser window):**
  ```powershell
  & .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite mission --headed
  ```
- **Headless CI / benchmark mode:**
  ```powershell
  & .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite all --fast --md-out .\simulator-report.md --json-out .\simulator-report.json
  ```
- **Run an existing `PetoiRobot` script unmodified on the simulator:**
  Use `PetoiRobotSimulatorProxy` (see `run_repo_example_on_simulator()` in `usecases.py`) or run:
  ```powershell
  & .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite repo-example --headed
  ```

### Troubleshooting Sync Issues

| Symptom | Cause | Fix |
| --- | --- | --- |
| `TimeoutError` waiting for `Ready!` | Slow network or WASM load > 90s | Check connectivity to `https://bittlex-sim.petoi.com/`, or increase `SimulatorConfig(boot_timeout_s=120.0)`. |
| `acknowledged=False` on a valid command | Previous skill still executing on ~0.3x realtime ESP32 | Increase `observe_s` on the prior step or increase `command_timeout_s`. |
| Unexpected ack token mismatch | Firmware echoes mapped name (`d` -> `rest`, `kvtR` -> `vtL`) | Pass explicit `expected_ack="..."` to `send_command()` or update `expected_ack_token()`. |
| Robot tips over during rapid sequence | Commands sent back-to-back without settling | Insert `kbalance` or `krc` between dynamic maneuvers and allow `observe_s >= 3.0`. |

---

## Skill 3: `sim-to-real-demo`

**When to use:** The user wants to take a use case that passed in the Bittle X simulator and execute it on a **physical Petoi robot** (Bittle / Nybble on NyBoard, or Bittle X / Nybble Q on BiBoard) for a live real-world demo.

### Phase 1: Simulator Baseline (Before Touching Hardware)
1. Run the target use case in headed mode (`--headed`) and save a baseline scorecard (`--md-out`, `--json-out`).
2. Confirm:
   - 100% of commands acknowledged.
   - Zero IMU fall-overs or drops (`fall_detected=False`).
   - All joint angles stay within safe mechanical limits (e.g., head pan within `[-60, 60]` deg; no extreme angles without verifying servo clearance).

### Phase 2: Hardware & Firmware Parity Check
1. **Identify exact hardware**:
   - **NyBoard (ATmega328P — Bittle / Nybble)**: Firmware is in this repo (`OpenCat.ino`). Some ESP32-only skills or voice/Wi-Fi commands may differ or be unavailable.
   - **BiBoard (ESP32 — Bittle X / Nybble Q)**: Firmware is in `PetoiCamp/OpenCatEsp32-Quadruped-Robot` and closely matches the Bittle X simulator's command set.
2. **Verify command parity**:
   - Core OpenCat serial tokens (`kbalance`, `ksit`, `kup`, `kwkF`, `ktrF`, `kvtL`, `kvtR`, `khi`, `d`, `m <idx> <deg>`, `i ...`, `b ...`) are shared across NyBoard and BiBoard.
   - Check that every custom skill name used in the simulator exists in the physical robot's installed firmware before running the demo.
   - Note that buzzer melodies (`b ...`) are silent in the browser simulator but audible on physical hardware.

### Phase 3: Physical Pre-Flight Checklist (Mandatory)
1. **Power & Connection**: Charge the robot battery, power it on, and connect via USB adapter or paired Bluetooth dongle. Confirm the COM port appears in Windows **Device Manager > Ports (COM & LPT)**.
2. **Port Exclusivity**: Close the Petoi Desktop App (`pyUI/UI.py`) connection and any Arduino Serial Monitor so Python can open the COM port exclusively.
3. **Model & Calibration**: If the robot is newly assembled or walking unevenly, open `pyUI/UI.py` (or the Petoi mobile app), select the exact **Model**, and calibrate joints per [Petoi Joint Calibrator docs](https://docs.petoi.com/desktop-app/calibrator). Do **not** reflash firmware unnecessarily on an already-working robot.
4. **Physical Workspace Safety**: Place the robot on a flat, clear, high-friction surface away from table edges. Keep hands clear of joints and keep the battery power switch within immediate reach.

### Phase 4: Translate Simulator Use Case to Real Hardware
1. **Map API calls**:
   - Simulator: `adapter.send_command("ksit", observe_s=3.0)` / `adapter.send_command("m 0 -45", observe_s=2.0)`
   - Physical robot (`PetoiRobot` API, as in `OpenCatPythonAPI/demos/petoiRobotExample.py`):
     ```python
     from PetoiRobot import autoConnect, closePort, sendSkillStr, rotateJoints, absValList, play

     autoConnect()
     try:
         sendSkillStr("kbalance", 2)
         sendSkillStr("kwkF", 4)
         sendSkillStr("kbalance", 2)
         rotateJoints("M", absValList(0, -45), 1.5)
         rotateJoints("M", absValList(0, 45), 1.5)
         rotateJoints("M", absValList(0, 0), 1.0)
         sendSkillStr("khi", 3)
         sendSkillStr("ksit", 2)
         sendSkillStr("d", 1)
     finally:
         closePort()
     ```
2. **Staged physical bring-up**:
   - **Stage A (Static only)**: Run `kbalance` -> `ksit` -> `kbalance` -> `d`. Verify smooth motion and no servo buzzing/straining.
   - **Stage B (Head/Joints)**: Add `m 0 -45` -> `m 0 45` -> `m 0 0`. Verify cable clearance.
   - **Stage C (Full Mission)**: Enable forward gait (`kwkF`) and expressive skills (`khi`). Tune real-world `delay_s` (real hardware executes at 1.0x real time, faster than the ~0.3x browser simulator).

### Phase 5: Live Customer Demo Runbook
1. **Tell the Sim-to-Real story**:
   - Show the **virtual Bittle X** running the mission via `run_demo.py --suite mission --headed` and display the generated Markdown KPI scorecard.
   - Explain clearly what was validated in simulation (logic, command sequence, posture stability, gait kinematics) vs. what is validated on hardware (surface friction, real servo torque, battery voltage, audio).
   - Run the equivalent `PetoiRobot` script on the physical robot right beside it.
2. **Graceful fallback**: If the physical robot has low battery, COM port contention, or Bluetooth interference during a customer meeting, immediately fall back to `--suite mission --headed` + the pre-generated scorecard so the demo never stalls.

---

## Skill 4: `generate-customer-demo-report`

**When to use:** Preparing executive or customer-facing evidence of repeatable robot behavior and KPIs.

### Procedure
1. Run the desired suite(s) with report export flags:
   ```powershell
   & .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite all --md-out .\simulator-report.md --json-out .\simulator-report.json
   ```
2. Review the generated scorecard (`OpenCatPythonAPI/simulator/report.py` format):
   - **Executive Summary**: Pass/fail count, acknowledged commands, wall-clock vs. simulated time.
   - **Per-Command Metrics**: Ack latency, max joint swing (`deg`), planar displacement (`m`), yaw delta (`deg`), min upright alignment (`up.z`), max roll (`deg`), and fall detection.
3. **Present findings honestly**:
   - Highlight the `realtime_ratio` caveat (wall time != sim time).
   - Distinguish virtual Bittle X (ESP32) simulation metrics from physical NyBoard/BiBoard measurements.
   - Keep generated report files out of git commits unless the user explicitly asks to version-control a benchmark snapshot.
