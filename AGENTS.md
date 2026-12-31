# AGENTS.md

Instructions and repository conventions for AI coding agents working in `OpenCat-Quadruped-Robot`.

For reusable, step-by-step operational playbooks (creating new robotic use cases, synchronizing with the Bittle X browser simulator, and promoting use cases to physical hardware demos), see [SKILLS.md](./SKILLS.md).

---

## 1. Repository Architecture & Platform Boundaries

| Area | Path | Purpose & Platform Notes |
| --- | --- | --- |
| **Firmware (Legacy NyBoard)** | `OpenCat.ino`, `src/`, `SkillLibrary/` | Arduino C++ firmware for ATmega328P **NyBoard** (original Bittle / Nybble). Current-gen **Bittle X / Nybble Q** (BiBoard/ESP32) live in the separate `PetoiCamp/OpenCatEsp32-Quadruped-Robot` repo. |
| **Petoi Desktop App** | `pyUI/UI.py` | Tkinter desktop app (Firmware Uploader, Joint Calibrator, Skill Composer, Debugger). Must be launched with working directory `pyUI/` due to relative resource paths. |
| **Serial Master** | `serialMaster/ardSerial.py`, `SerialCommunication.py` | Low-level USB/Bluetooth serial protocol client (`pyserial`). |
| **Python API & Demos** | `OpenCatPythonAPI/demos/` | High-level `PetoiRobot` demos (`petoiRobotExample.py`) and hardware-free mock preview (`previewExample.py`). |
| **Simulator Adapter & Use Cases** | `OpenCatPythonAPI/simulator/` | Playwright-backed adapter (`adapter.py`), 6 measurable robotic use cases (`usecases.py`), Markdown/JSON scorecard reporting (`report.py`), and CLI runner (`run_demo.py`) targeting `https://bittlex-sim.petoi.com/`. |
| **Unit Tests** | `tests/test_simulator_adapter.py` | Deterministic `pytest` suite using an in-memory `FakePage` mock (no browser required). |
| **Local Setup & Demo Guide** | `LOCAL_USAGE_GUIDE.md` | Human-facing Windows setup, simulator demo runbook, and hardware instructions. |

---

## 2. Local Environment & Commands (Windows)

Docker is **not** required. Playwright reuses locally installed Chrome or Microsoft Edge (`--channel chrome` with automatic fallback to `msedge`).

```powershell
# Create venv and install dependencies (fresh checkout)
py -3 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install pyserial pillow
& .\.venv\Scripts\python.exe -m pip install -r .\OpenCatPythonAPI\requirements.txt
& .\.venv\Scripts\python.exe -m pip install -r .\OpenCatPythonAPI\simulator\requirements-sim.txt

# Run unit tests (fast, offline)
& .\.venv\Scripts\python.exe -m pytest -v .\tests\test_simulator_adapter.py

# Run hardware-free API preview
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\demos\previewExample.py

# Run a live simulator use-case suite (headless or headed for customer demos)
& .\.venv\Scripts\python.exe .\OpenCatPythonAPI\simulator\run_demo.py --suite mission --headed --md-out .\simulator-report.md --json-out .\simulator-report.json

# Launch Petoi Desktop App (cwd MUST be pyUI)
Set-Location .\pyUI
& ..\.venv\Scripts\python.exe UI.py
```

---

## 3. Coding, Protocol & Simulator Conventions

Follow these invariants whenever editing `OpenCatPythonAPI/simulator/` or adding use cases:

1. **ASCII-Only Console & Report Output**
   - Windows PowerShell consoles often default to `cp1252`. Never emit non-ASCII symbols such as `°`, `Δ`, or em-dashes in `report.py`, `usecases.py`, or CLI stdout. Use `deg`, `Delta`, and `-`.
2. **Firmware Boot & Command Synchronization**
   - Always wait for `Ready!` in `#serialMonitor` before sending commands (do **not** stop at `Hello robot!`, which prints before I2C/IMU initialization completes).
   - `d` (rest/servos off) echoes `rest`, not `d`.
   - Right-hand mirrored gaits (`kvtR`, `kwkR`, `ktrR`, etc.) echo their left-hand base name (`vtL`, `wkL`, `trL`) on ESP32 firmware.
   - Single-character tokens (`m`, `i`, `b`, `c`, `g`) must be matched as **standalone lines** via `_serial_acknowledges()`, never as arbitrary substrings (otherwise `m` false-matches inside `Skill Name: sit`).
3. **Browser & Driver Lifecycle Safety**
   - Always use `with BittleXSimulatorAdapter(config) as adapter:` so Playwright and browser processes are closed cleanly.
   - Any failure inside `connect()` (launch, page navigation, `wait_for_function`, or boot timeout) must call `self.close()` before re-raising.
4. **Honest Telemetry & Timing**
   - Always distinguish **wall-clock duration** (`duration_wall_s`) from **simulated physics time** (`duration_sim_s`) and report `realtime_ratio_avg`. The WebAssembly simulator typically runs slower than 1.0x real time.
   - Never claim that passing simulator checks proves physical NyBoard/BiBoard hardware behavior or calibration.
5. **Clean Git Hygiene**
   - Never commit `.venv/`, `.pytest_cache/`, `__pycache__/`, or generated demo reports (`simulator-report.md`, `simulator-report.json`).

---

## 4. Hardware Safety Guardrails

- **Never run hardware-controlling scripts** (`petoiRobotExample.py`, `ardSerial.py`, `testSkills.py`) automatically unless the user explicitly confirms a compatible, calibrated robot is connected on a clear, stable surface.
- **Never flash firmware** (`OpenCat.ino` or `FirmwareUploader.py`) unless explicitly requested and the exact robot model + board version (`NyBoard_V1_x` vs `BiBoard_V1_0`) is confirmed.
- Before running a Python serial script on real hardware, remind the user to close the Petoi Desktop App connection and any Arduino Serial Monitor so the COM port is not locked.

---

## 5. Skill Routing

Use the playbooks in [SKILLS.md](./SKILLS.md) based on the user's request:

| Task | Skill in `SKILLS.md` |
| --- | --- |
| Build a new measurable robotic use case / demo scenario | `create-robotic-usecase` |
| Run, debug, or synchronize Python code with the live Bittle X simulator | `run-simulator-sync` |
| Transition a simulator-verified use case to physical robot hardware for a customer demo | `sim-to-real-demo` |
| Produce repeatable KPI scorecards (Markdown/JSON) for stakeholders | `generate-customer-demo-report` |

---

## 6. Verification Checklist Before Committing / Opening a PR

1. Run `& .\.venv\Scripts\python.exe -m pytest -v .\tests\test_simulator_adapter.py` and confirm 100% pass.
2. When changing `adapter.py`, `usecases.py`, or `report.py`, run at least one live headless check against `https://bittlex-sim.petoi.com/` to verify real firmware boot, command acknowledgments, and telemetry.
3. Update `LOCAL_USAGE_GUIDE.md` and `SKILLS.md` if CLI flags, suites, or protocol behavior changed.
4. Check `git status --short` to ensure no stray artifacts or caches are staged.
