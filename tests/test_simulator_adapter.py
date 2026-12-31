"""Unit tests for the Bittle X browser simulator adapter, use cases, and reporting."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "OpenCatPythonAPI"))

from simulator.adapter import (  # noqa: E402
    BittleXSimulatorAdapter,
    PetoiRobotSimulatorProxy,
    SimulatorConfig,
    _serial_acknowledges,
    compute_pose_metrics,
    expected_ack_token,
    expected_ack_tokens,
)
from simulator.report import format_markdown_report, save_reports  # noqa: E402
from simulator.usecases import (  # noqa: E402
    run_acrobatics_and_recovery,
    run_advanced_usecases,
    run_all_usecases,
    run_closed_loop_navigation,
    run_confined_space_inspection,
    run_fault_injection_and_self_righting,
    run_gait_benchmark,
    run_joint_articulation_sweep,
    run_patrol_inspection_mission,
    run_posture_stability_suite,
    run_repo_example_on_simulator,
    run_terrain_adaptation_and_payload_stance,
)


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def monotonic(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += max(0.0, seconds)


class FakeLocator:
    def __init__(self, page: "FakePage", selector: str) -> None:
        self._page = page
        self._selector = selector

    def is_visible(self) -> bool:
        return self._page.serial_visible if self._selector == "#serialInput" else True

    def click(self) -> None:
        if "Mode" in self._selector:
            self._page.serial_visible = True
        elif "Reset" in self._selector:
            self._page.reset_count += 1

    def fill(self, value: str) -> None:
        self._page.pending_input = value

    def press(self, key: str) -> None:
        if key == "Enter":
            self._page.on_command(self._page.pending_input)
            self._page.pending_input = ""

    def text_content(self) -> str:
        if self._selector == "#serialMonitor":
            return self._page.serial_text
        return ""


class FakePage:
    """In-memory mock of a Playwright Page for deterministic adapter testing."""

    def __init__(self, *, boot_ready: bool = True, inject_fall: bool = False) -> None:
        self.serial_visible = False
        self.pending_input = ""
        self.serial_text = "* Start *\nReady!\n" if boot_ready else "* Start *\n"
        self.reset_count = 0
        self.sent_commands: list[str] = []
        self.inject_fall = inject_fall

        self._sim_time = 0.0
        self._x = 0.0
        self._y = 0.0
        self._z = 0.01
        self._yaw = 0.0
        self._joints_deg = [0.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0]
        self._up_roll_rad = 0.0

    def wait_for_function(self, _expr: str, timeout: int = 0) -> None:
        return None

    def wait_for_timeout(self, _ms: int) -> None:
        return None

    def locator(self, selector: str) -> FakeLocator:
        return FakeLocator(self, selector)

    def on_command(self, cmd: str) -> None:
        self.sent_commands.append(cmd)
        self._sim_time += 1.2
        if self.inject_fall:
            self.serial_text += "Fall over!\n"
            self._up_roll_rad = math.radians(95.0)
            return

        # Simulate ESP32 kwkR echoing Skill Name: wkR (not wkL)
        if cmd == "kwkR":
            self.serial_text += "wkArmL\nSkill Name: wkR\n"
        else:
            ack = expected_ack_token(cmd) or cmd
            self.serial_text += f"{ack}\n"

        # Simulate realistic kinematic responses per command class
        if cmd.startswith("m "):
            parts = cmd.split()
            joint_idx = int(parts[1])
            angle = float(parts[2])
            if 0 <= joint_idx < len(self._joints_deg):
                self._joints_deg[joint_idx] = angle
        elif cmd.startswith("i "):
            self._joints_deg[1] += 25.0
            self._joints_deg[2] += 25.0
        elif cmd in ("kwkF", "ktrF", "kwkL", "kwkR"):
            self._x += 0.12 if cmd != "ktrF" else 0.18
            if cmd == "kwkL":
                self._yaw += math.radians(12.0)
            elif cmd == "kwkR":
                self._yaw -= math.radians(12.0)
            self._joints_deg[1] += 45.0
            self._joints_deg[2] -= 45.0
        elif cmd == "kcrF":
            self._x += 0.05
            self._z = -0.018
            self._joints_deg[1] += 50.0
            self._joints_deg[2] -= 30.0
        elif cmd == "kbk":
            self._x -= 0.10
            self._z = 0.01
            self._joints_deg[1] -= 45.0
            self._joints_deg[2] += 45.0
        elif cmd in ("kvtL", "kvtR"):
            self._yaw += math.radians(25.0 if cmd == "kvtL" else -25.0)
            self._joints_deg[3] += 35.0
        elif cmd == "krl":
            self._up_roll_rad = math.radians(65.0)
            self._joints_deg[1] += 60.0
        elif cmd == "krc":
            self._up_roll_rad = 0.0
            self._z = 0.01
            self._joints_deg[1] -= 60.0
        elif cmd == "ktbl":
            self._up_roll_rad = 0.0
            self._z = 0.02
            self._joints_deg[1] += 35.0
        elif cmd == "d":
            self._joints_deg[1] = 0.0
        elif cmd.startswith("k"):
            # Toggle posture angles so consecutive skills show measurable swing
            self._up_roll_rad = 0.0
            self._z = 0.01
            delta = 30.0 if self._joints_deg[1] <= 35.0 else -30.0
            self._joints_deg[1] += delta
            self._joints_deg[4] -= delta

    def evaluate(self, _expr: str) -> dict[str, Any]:
        self._sim_time += 0.15
        # Compose yaw (about Z) and optional roll (about Y) into quaternion [qx, qy, qz, qw]
        cy, sy = math.cos(self._yaw / 2.0), math.sin(self._yaw / 2.0)
        cr, sr = math.cos(self._up_roll_rad / 2.0), math.sin(self._up_roll_rad / 2.0)
        qx = -sy * sr
        qy = cy * sr
        qz = sy * cr
        qw = cy * cr
        q = [qx, qy, qz, qw, self._x, self._y, self._z] + [
            math.radians(a) for a in self._joints_deg
        ]
        return {"q": q, "simTime": self._sim_time, "rt": 0.5}


def test_compute_pose_metrics_upright_and_tilted() -> None:
    upright = compute_pose_metrics([0.0, 0.0, 0.0, 1.0, 1.5, -0.5, 0.1])
    assert upright.x == pytest.approx(1.5)
    assert upright.y == pytest.approx(-0.5)
    assert upright.up_z == pytest.approx(1.0)
    assert abs(upright.roll_deg) < 1e-6
    assert abs(upright.pitch_deg) < 1e-6
    assert abs(upright.yaw_deg) < 1e-6

    # 90-degree rotation around Y -> lying on side (up_z == 0, |roll| == 90)
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    sideways = compute_pose_metrics([0.0, s, 0.0, c, 0.0, 0.0, 0.05])
    assert sideways.up_z == pytest.approx(0.0, abs=1e-6)
    assert abs(sideways.roll_deg) == pytest.approx(90.0, abs=1e-4)

    with pytest.raises(ValueError):
        compute_pose_metrics([0.0, 0.0, 0.0])


def test_expected_ack_token_mapping() -> None:
    assert expected_ack_token("ksit") == "sit"
    assert expected_ack_token("kvtR") == "vtL"
    assert expected_ack_tokens("kwkR") == ("wkL", "wkR")
    assert expected_ack_token("kwkF") == "wkF"
    assert expected_ack_token("m 0 -45") == "m"
    assert expected_ack_token("i 8 40 9 40") == "i"
    assert expected_ack_token("b 14 4") == "b"
    assert expected_ack_token("d") == "rest"
    assert _serial_acknowledges("Skill Name: sit\n", "m") is False
    assert _serial_acknowledges("Skill Name: sit\nm\n", "m") is True
    assert _serial_acknowledges("Skill Name: sit\n", "sit") is True
    assert _serial_acknowledges("wkArmL\nSkill Name: wkR\n", expected_ack_tokens("kwkR")) is True


def test_adapter_boot_timeout() -> None:
    clock = FakeClock()
    page = FakePage(boot_ready=False)
    adapter = BittleXSimulatorAdapter(
        SimulatorConfig(boot_timeout_s=1.0, poll_interval_s=0.25),
        page=page,
        clock=clock.monotonic,
        sleeper=clock.sleep,
    )
    closed = []
    orig_close = adapter.close

    def tracked_close() -> None:
        closed.append(True)
        orig_close()

    adapter.close = tracked_close  # type: ignore[method-assign]
    with pytest.raises(TimeoutError, match="Ready!"):
        adapter.connect()
    assert closed == [True]
    assert adapter.connected is False


def test_adapter_send_command_and_fall_detection() -> None:
    clock = FakeClock()
    page = FakePage(inject_fall=True)
    adapter = BittleXSimulatorAdapter(
        SimulatorConfig(command_timeout_s=1.0, poll_interval_s=0.2),
        page=page,
        clock=clock.monotonic,
        sleeper=clock.sleep,
    )
    adapter.connect()
    res = adapter.send_command("ksit", observe_s=0.4, sample_interval_s=0.2)
    assert res.fall_detected is True
    assert res.acknowledged is False
    assert res.min_up_z < 0.0


def test_all_usecases_and_reports(tmp_path: Path) -> None:
    clock = FakeClock()
    page = FakePage()
    adapter = BittleXSimulatorAdapter(
        SimulatorConfig(command_timeout_s=5.0, poll_interval_s=0.1),
        page=page,
        clock=clock.monotonic,
        sleeper=clock.sleep,
    )
    adapter.connect()
    assert page.serial_visible is True

    report = run_all_usecases(adapter, fast=True)
    assert len(report.results) == 10
    assert report.all_passed is True

    md = format_markdown_report(report)
    assert "# Bittle X Simulator" in md
    assert "Autonomous Patrol & Inspection Mission" in md
    assert "Locomotion & Gait Benchmark" in md
    assert "Closed-Loop Heading Navigation & Waypoint Circuit" in md
    assert "Confined-Space Crawl, Inspection & Reverse Extraction" in md
    assert "Fault Injection & Autonomous Self-Righting Recovery" in md
    assert "Multi-Gait Terrain Adaptation & Payload-Safe Stance" in md

    written = save_reports(
        report,
        json_path=tmp_path / "report.json",
        md_path=tmp_path / "report.md",
    )
    parsed = json.loads(written["json"].read_text(encoding="utf-8"))
    assert parsed["all_passed"] is True
    assert parsed["total_count"] == 10
    assert written["markdown"].read_text(encoding="utf-8").startswith("# Bittle X Simulator")


def test_advanced_usecases_and_failure_detection() -> None:
    clock = FakeClock()
    page = FakePage()
    adapter = BittleXSimulatorAdapter(
        SimulatorConfig(command_timeout_s=5.0, poll_interval_s=0.1),
        page=page,
        clock=clock.monotonic,
        sleeper=clock.sleep,
    )
    adapter.connect()
    report = run_advanced_usecases(adapter, fast=True)
    assert len(report.results) == 4
    assert report.all_passed is True
    assert "kwkR" in page.sent_commands
    assert "kcrF" in page.sent_commands
    assert "kbk" in page.sent_commands
    assert "krl" in page.sent_commands
    assert "krc" in page.sent_commands
    assert "ktbl" in page.sent_commands

    # Verify failure path when a fall is injected during confined-space inspection
    fail_clock = FakeClock()
    fail_page = FakePage(inject_fall=True)
    fail_adapter = BittleXSimulatorAdapter(
        SimulatorConfig(command_timeout_s=0.5, poll_interval_s=0.1),
        page=fail_page,
        clock=fail_clock.monotonic,
        sleeper=fail_clock.sleep,
    )
    fail_adapter.connect()
    failed = run_confined_space_inspection(
        fail_adapter,
        crawl_observe_s=0.2,
        back_observe_s=0.2,
        inspect_observe_s=0.2,
        settle_observe_s=0.2,
    )
    assert failed.passed is False


def test_send_command_stop_when_exits_early() -> None:
    clock = FakeClock()
    page = FakePage()
    adapter = BittleXSimulatorAdapter(
        SimulatorConfig(command_timeout_s=5.0, poll_interval_s=0.1),
        page=page,
        clock=clock.monotonic,
        sleeper=clock.sleep,
    )
    adapter.connect()
    res = adapter.send_command(
        "kvtL",
        observe_s=20.0,
        sample_interval_s=0.2,
        stop_when=lambda s: abs(s.pose.yaw_deg) >= 20.0,
    )
    assert res.acknowledged is True
    assert res.duration_wall_s < 2.0


def test_petoi_robot_proxy_runs_repo_example() -> None:
    clock = FakeClock()
    page = FakePage()
    adapter = BittleXSimulatorAdapter(
        SimulatorConfig(command_timeout_s=5.0, poll_interval_s=0.1),
        page=page,
        clock=clock.monotonic,
        sleeper=clock.sleep,
    )
    adapter.connect()
    result = run_repo_example_on_simulator(adapter, observe_scale=0.1)
    assert result.passed is True
    assert page.sent_commands[:3] == ["ksit", "kup", "m 0 60"]
    assert page.sent_commands[3].startswith("b ")

    proxy = PetoiRobotSimulatorProxy(adapter, observe_scale=0.1)
    assert proxy.absValList(0, 60) == [0, 60]
