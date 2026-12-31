"""Playwright-backed adapter for the hosted Petoi Bittle X browser simulator.

Connects Python code in this repository to the Bittle X WebAssembly/ESP32
simulator (https://bittlex-sim.petoi.com/) by sending OpenCat serial protocol
commands and sampling physics telemetry through the simulator's test hook.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional, Sequence

DEFAULT_SIMULATOR_URL = "https://bittlex-sim.petoi.com/"
FIRST_SERVO_Q_INDEX = 7
SERVO_COUNT = 9

# Power-on joint angles (degrees) matching bittle-x-sim/www/src/sim.ts
POWER_ON_JOINT_DEGREES = (135, 190, 190, 80, 80, 190, 80, 80, 190)


@dataclass(frozen=True)
class SimulatorConfig:
    """Configuration for launching and interacting with the Bittle X simulator."""

    url: str = DEFAULT_SIMULATOR_URL
    headless: bool = True
    browser_channel: Optional[str] = "chrome"
    viewport_width: int = 1280
    viewport_height: int = 800
    boot_timeout_s: float = 90.0
    command_timeout_s: float = 25.0
    poll_interval_s: float = 0.25


@dataclass(frozen=True)
class PoseMetrics:
    """Body orientation and 3D position derived from the floating-joint state."""

    x: float
    y: float
    z: float
    up_z: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float


@dataclass(frozen=True)
class TelemetrySample:
    """Point-in-time snapshot of the simulated robot state."""

    wall_time_s: float
    sim_time_s: float
    realtime_ratio: float
    pose: PoseMetrics
    joint_angles_deg: tuple[float, ...]


@dataclass
class CommandResult:
    """Measured outcome of dispatching a single serial command to the simulator."""

    command: str
    acknowledged: bool
    ack_token: Optional[str]
    ack_wall_time_s: Optional[float]
    duration_wall_s: float
    duration_sim_s: float
    realtime_ratio_avg: float
    serial_output: str
    fall_detected: bool
    drop_detected: bool
    min_up_z: float
    max_abs_roll_deg: float
    max_joint_swing_deg: float
    joint_ranges_deg: list[tuple[float, float]] = field(default_factory=list)
    displacement_m: float = 0.0
    yaw_change_deg: float = 0.0
    start_sample: Optional[TelemetrySample] = None
    end_sample: Optional[TelemetrySample] = None


def compute_pose_metrics(q: Sequence[float]) -> PoseMetrics:
    """Compute body position and orientation from the 7-DOF floating base in q.

    The simulator stores the floating joint as [qx, qy, qz, qw, x, y, z].
    """
    if len(q) < 7:
        raise ValueError(f"Expected at least 7 state values in q, got {len(q)}")

    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm > 0.0:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    x, y, z = float(q[4]), float(q[5]), float(q[6])

    # World Z component of body up-axis (body +z): 1 upright, 0 sideways, -1 inverted
    up_z = 1.0 - 2.0 * (qx * qx + qy * qy)

    # Roll about longitudinal axis (matches bittle-x-sim upstream.spec.ts)
    sin_roll = max(-1.0, min(1.0, 2.0 * (qx * qz - qw * qy)))
    roll_deg = math.degrees(math.asin(sin_roll))

    # Pitch (nose up/down)
    sin_pitch = max(-1.0, min(1.0, 2.0 * (qw * qx + qy * qz)))
    pitch_deg = math.degrees(math.asin(sin_pitch))

    # Yaw about world Z
    yaw_deg = math.degrees(
        math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    )

    return PoseMetrics(
        x=x,
        y=y,
        z=z,
        up_z=up_z,
        roll_deg=roll_deg,
        pitch_deg=pitch_deg,
        yaw_deg=yaw_deg,
    )


def normalize_angle_delta_deg(delta: float) -> float:
    """Wrap an angle difference into [-180, 180]."""
    while delta > 180.0:
        delta -= 360.0
    while delta < -180.0:
        delta += 360.0
    return delta


_normalize_angle_delta_deg = normalize_angle_delta_deg


def expected_ack_tokens(command: str) -> tuple[str, ...]:
    """Return acceptable serial acknowledgment tokens for an OpenCat command."""
    cmd = command.strip()
    if not cmd:
        return ()
    if cmd.startswith("k") and len(cmd) > 1:
        skill = cmd[1:]
        # Right-hand mirrored gaits may echo either the left-hand base name
        # (e.g. kvtR -> vtL) or their own skill name (e.g. kwkR -> Skill Name: wkR).
        if len(skill) > 1 and skill.endswith("R"):
            return (skill[:-1] + "L", skill)
        return (skill,)
    if cmd == "d":
        return ("rest",)
    if cmd[0] in ("m", "i", "b", "c", "g"):
        return (cmd[0],)
    return (cmd[0],)


def expected_ack_token(command: str) -> Optional[str]:
    """Infer the primary expected serial acknowledgment token for an OpenCat command."""
    tokens = expected_ack_tokens(command)
    return tokens[0] if tokens else None


def _serial_acknowledges(raw_delta: str, ack_target: str | Sequence[str]) -> bool:
    """Return True if raw_delta contains any target token as a standalone line or word."""
    targets = (ack_target,) if isinstance(ack_target, str) else tuple(ack_target)
    normalized = [t.strip().lower() for t in targets if t and t.strip()]
    if not normalized:
        return True
    for line in _clean_serial_lines(raw_delta):
        lower = line.lower()
        words = lower.split()
        for target in normalized:
            if lower == target:
                return True
            if len(target) > 1 and target in words:
                return True
    return False


def _clean_serial_lines(raw: str) -> list[str]:
    """Strip CR characters and verbose ESP32 [timestamp] system logs."""
    cleaned = raw.replace("\r", "")
    return [
        line.strip()
        for line in cleaned.split("\n")
        if line.strip() and not line.lstrip().startswith("[")
    ]


class BittleXSimulatorAdapter:
    """Controls the hosted Bittle X browser simulator and records telemetry.

    Can be used as a context manager:
        with BittleXSimulatorAdapter() as sim:
            res = sim.send_command("ksit", observe_s=3.0)
    """

    def __init__(
        self,
        config: Optional[SimulatorConfig] = None,
        *,
        page: Any = None,
        clock: Callable[[], float] = time.monotonic,
        sleeper: Callable[[float], None] = time.sleep,
    ) -> None:
        self.config = config or SimulatorConfig()
        self._external_page = page
        self._clock = clock
        self._sleep = sleeper

        self._playwright_cm: Any = None
        self._playwright: Any = None
        self._browser: Any = None
        self._page: Any = page
        self._connected: bool = False

    @property
    def connected(self) -> bool:
        return self._connected and self._page is not None

    def __enter__(self) -> "BittleXSimulatorAdapter":
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def connect(self) -> None:
        """Launch the browser (unless an external page was supplied) and wait for boot."""
        try:
            if self._external_page is None:
                from playwright.sync_api import sync_playwright

                self._playwright_cm = sync_playwright()
                self._playwright = self._playwright_cm.__enter__()
                launch_kwargs: dict[str, Any] = {"headless": self.config.headless}
                if self.config.browser_channel:
                    launch_kwargs["channel"] = self.config.browser_channel
                try:
                    self._browser = self._playwright.chromium.launch(**launch_kwargs)
                except Exception:
                    # Fall back to msedge if chrome is unavailable, then default bundled chromium
                    if self.config.browser_channel == "chrome":
                        launch_kwargs["channel"] = "msedge"
                        try:
                            self._browser = self._playwright.chromium.launch(**launch_kwargs)
                        except Exception:
                            launch_kwargs.pop("channel", None)
                            self._browser = self._playwright.chromium.launch(**launch_kwargs)
                    else:
                        raise

                self._page = self._browser.new_page(
                    viewport={
                        "width": self.config.viewport_width,
                        "height": self.config.viewport_height,
                    }
                )
                self._page.goto(
                    self.config.url,
                    wait_until="domcontentloaded",
                    timeout=int(self.config.boot_timeout_s * 1000),
                )

            self._page.wait_for_function(
                "() => Boolean(window.bittleTestSimulator && window.bittleTestSimulator.hybrid)",
                timeout=int(self.config.boot_timeout_s * 1000),
            )
            self._ensure_serial_input_visible()
            self.wait_until_ready(timeout_s=self.config.boot_timeout_s)
            self._connected = True
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Close the browser session if owned by this adapter."""
        self._connected = False
        if self._external_page is None:
            if self._browser is not None:
                try:
                    self._browser.close()
                finally:
                    self._browser = None
            if self._playwright_cm is not None:
                try:
                    self._playwright_cm.__exit__(None, None, None)
                finally:
                    self._playwright_cm = None
                    self._playwright = None
            self._page = None

    def _require_page(self) -> Any:
        if self._page is None:
            raise RuntimeError("Simulator adapter is not connected. Call connect() first.")
        return self._page

    def _ensure_serial_input_visible(self) -> None:
        page = self._require_page()
        serial_input = page.locator("#serialInput")
        if not serial_input.is_visible():
            page.locator("button:has-text('Mode')").click()
            page.wait_for_timeout(400)

    def read_serial_log(self) -> str:
        """Return the full text currently shown in the simulator serial monitor."""
        page = self._require_page()
        return page.locator("#serialMonitor").text_content() or ""

    def wait_until_ready(self, timeout_s: Optional[float] = None) -> str:
        """Wait until the simulated ESP32 firmware finishes booting and prints 'Ready!'."""
        limit = timeout_s if timeout_s is not None else self.config.boot_timeout_s
        deadline = self._clock() + limit
        last_text = ""
        while self._clock() < deadline:
            last_text = self.read_serial_log()
            if "Ready!" in last_text:
                return last_text
            self._sleep(self.config.poll_interval_s)
        raise TimeoutError(
            f"Simulator firmware did not print 'Ready!' within {limit:.1f}s. "
            f"Last serial output: {last_text[-200:]!r}"
        )

    def sample_telemetry(self) -> TelemetrySample:
        """Read a single physics & joint-angle telemetry sample from the simulator."""
        page = self._require_page()
        raw = page.evaluate(
            """() => {
                const sim = window.bittleTestSimulator;
                const hybrid = sim.hybrid;
                const q = Array.from(hybrid.joint_q());
                const simTime = typeof hybrid.time === 'function' ? Number(hybrid.time()) : 0.0;
                const rt = typeof sim.realtimeRatio === 'number' ? Number(sim.realtimeRatio) : 0.0;
                return { q, simTime, rt };
            }"""
        )
        q = raw["q"]
        pose = compute_pose_metrics(q)
        joints_rad = q[FIRST_SERVO_Q_INDEX : FIRST_SERVO_Q_INDEX + SERVO_COUNT]
        joints_deg = tuple(math.degrees(float(a)) for a in joints_rad)
        return TelemetrySample(
            wall_time_s=self._clock(),
            sim_time_s=float(raw["simTime"]),
            realtime_ratio=float(raw["rt"]),
            pose=pose,
            joint_angles_deg=joints_deg,
        )

    def reset(self, *, wait_ready_s: float = 3.0) -> TelemetrySample:
        """Reset the robot pose using the simulator Reset control."""
        page = self._require_page()
        page.locator("button:has-text('Reset')").click()
        self._sleep(min(1.0, wait_ready_s))
        return self.sample_telemetry()

    def send_command(
        self,
        command: str,
        *,
        observe_s: float = 3.0,
        expected_ack: Optional[str] = None,
        timeout_s: Optional[float] = None,
        sample_interval_s: float = 0.2,
        stop_when: Optional[Callable[[TelemetrySample], bool]] = None,
    ) -> CommandResult:
        """Send an OpenCat serial command and measure ack latency, motion, and stability."""
        page = self._require_page()
        cmd = command.strip()
        if not cmd:
            raise ValueError("Command must be a non-empty string.")

        ack_targets = (
            (expected_ack,) if expected_ack is not None else expected_ack_tokens(cmd)
        )
        ack_target = ack_targets[0] if ack_targets else None
        ack_timeout = timeout_s if timeout_s is not None else self.config.command_timeout_s

        serial_before = self.read_serial_log()
        mark = len(serial_before)
        start_sample = self.sample_telemetry()
        t0 = self._clock()

        serial_input = page.locator("#serialInput")
        serial_input.fill(cmd)
        serial_input.press("Enter")

        samples: list[TelemetrySample] = [start_sample]
        acknowledged = not ack_targets
        ack_wall_time_s: Optional[float] = None

        # Phase 1: wait for serial acknowledgment (while sampling telemetry)
        ack_deadline = t0 + ack_timeout
        while not acknowledged and self._clock() < ack_deadline:
            self._sleep(min(sample_interval_s, self.config.poll_interval_s))
            samples.append(self.sample_telemetry())
            delta_serial = self.read_serial_log()[mark:]
            if ack_targets and _serial_acknowledges(delta_serial, ack_targets):
                acknowledged = True
                ack_wall_time_s = self._clock() - t0
                break

        # Phase 2: observe motion for observe_s seconds (or until stop_when triggers)
        observe_deadline = self._clock() + max(0.0, observe_s)
        while self._clock() < observe_deadline:
            if stop_when is not None and stop_when(samples[-1]):
                break
            self._sleep(sample_interval_s)
            sample = self.sample_telemetry()
            samples.append(sample)
            if stop_when is not None and stop_when(sample):
                break

        end_sample = self.sample_telemetry()
        samples.append(end_sample)
        total_wall_s = self._clock() - t0
        total_sim_s = max(0.0, end_sample.sim_time_s - start_sample.sim_time_s)

        raw_delta = self.read_serial_log()[mark:]
        cleaned_lines = _clean_serial_lines(raw_delta)
        serial_summary = " | ".join(cleaned_lines)

        lower_delta = raw_delta.lower()
        fall_detected = "fall over" in lower_delta
        drop_detected = any(line.lower().startswith("dropped") for line in cleaned_lines)

        min_up_z = min(s.pose.up_z for s in samples)
        max_abs_roll = max(abs(s.pose.roll_deg) for s in samples)
        rt_values = [s.realtime_ratio for s in samples if s.realtime_ratio > 0.0]
        rt_avg = sum(rt_values) / len(rt_values) if rt_values else 0.0

        num_joints = len(start_sample.joint_angles_deg)
        joint_ranges: list[tuple[float, float]] = []
        for idx in range(num_joints):
            vals = [s.joint_angles_deg[idx] for s in samples if idx < len(s.joint_angles_deg)]
            joint_ranges.append((min(vals), max(vals)) if vals else (0.0, 0.0))
        max_swing = max((hi - lo for lo, hi in joint_ranges), default=0.0)

        dx = end_sample.pose.x - start_sample.pose.x
        dy = end_sample.pose.y - start_sample.pose.y
        displacement_m = math.hypot(dx, dy)
        yaw_change_deg = _normalize_angle_delta_deg(
            end_sample.pose.yaw_deg - start_sample.pose.yaw_deg
        )

        return CommandResult(
            command=cmd,
            acknowledged=acknowledged,
            ack_token=ack_target,
            ack_wall_time_s=ack_wall_time_s,
            duration_wall_s=total_wall_s,
            duration_sim_s=total_sim_s,
            realtime_ratio_avg=rt_avg,
            serial_output=serial_summary,
            fall_detected=fall_detected,
            drop_detected=drop_detected,
            min_up_z=min_up_z,
            max_abs_roll_deg=max_abs_roll,
            max_joint_swing_deg=max_swing,
            joint_ranges_deg=joint_ranges,
            displacement_m=displacement_m,
            yaw_change_deg=yaw_change_deg,
            start_sample=start_sample,
            end_sample=end_sample,
        )


class PetoiRobotSimulatorProxy:
    """Drop-in PetoiRobot-compatible facade backed by BittleXSimulatorAdapter.

    Allows existing OpenCatPythonAPI scripts (such as demos/petoiRobotExample.py)
    to run directly against the live Bittle X browser simulator without changes.
    """

    def __init__(
        self,
        adapter: BittleXSimulatorAdapter,
        *,
        manage_lifecycle: bool = False,
        observe_scale: float = 1.0,
    ) -> None:
        self.adapter = adapter
        self.manage_lifecycle = manage_lifecycle
        self.observe_scale = observe_scale
        self.history: list[CommandResult] = []

    def autoConnect(self) -> None:
        if self.manage_lifecycle and not self.adapter.connected:
            self.adapter.connect()

    def closePort(self) -> None:
        if self.manage_lifecycle and self.adapter.connected:
            self.adapter.close()

    def absValList(self, *values: int) -> list[int]:
        return list(values)

    def sendSkillStr(self, skill: str, delay_s: float = 2.0) -> CommandResult:
        cmd = skill if skill.startswith("k") else f"k{skill}"
        res = self.adapter.send_command(cmd, observe_s=max(0.5, float(delay_s) * self.observe_scale))
        self.history.append(res)
        return res

    def rotateJoints(
        self, token: str, angle_pairs: Sequence[int], delay_s: float = 1.0
    ) -> CommandResult:
        # Use ASCII 'm' (sequential) or 'i' (simultaneous) joint command on serial monitor
        ascii_token = "m" if token.lower() == "m" else "i"
        payload = " ".join(str(int(v)) for v in angle_pairs)
        cmd = f"{ascii_token} {payload}".strip()
        res = self.adapter.send_command(cmd, observe_s=max(0.5, float(delay_s) * self.observe_scale))
        self.history.append(res)
        return res

    def play(
        self, token: str, melody: Sequence[int], delay_s: float = 1.0
    ) -> CommandResult:
        payload = " ".join(str(int(v)) for v in melody)
        cmd = f"b {payload}".strip()
        res = self.adapter.send_command(
            cmd,
            observe_s=max(0.5, float(delay_s) * self.observe_scale),
            expected_ack="b",
        )
        self.history.append(res)
        return res
