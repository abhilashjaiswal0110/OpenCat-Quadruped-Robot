"""Measurable robotic use cases driven against the Bittle X browser simulator.

Each use case sends OpenCat serial commands via BittleXSimulatorAdapter,
records physics telemetry (joint angles, upright alignment, roll, planar
displacement, yaw change, and simulated vs. wall-clock timing), and evaluates
explicit pass/fail criteria suitable for customer demos and regressions.
"""

from __future__ import annotations

import runpy
import sys
import types
from pathlib import Path
from unittest.mock import patch

from .adapter import BittleXSimulatorAdapter, CommandResult, PetoiRobotSimulatorProxy
from .report import SuiteReport, UseCaseResult, make_suite_report


def _check(name: str, passed: bool, detail: str) -> dict[str, object]:
    return {"name": name, "passed": bool(passed), "detail": detail}


def run_posture_stability_suite(
    adapter: BittleXSimulatorAdapter,
    *,
    observe_s: float = 3.5,
) -> UseCaseResult:
    """Validate static posture transitions and balance stability."""
    sequence = ["kbalance", "ksit", "kbuttUp", "kstr", "kup", "kbalance"]
    steps: list[CommandResult] = [
        adapter.send_command(cmd, observe_s=observe_s) for cmd in sequence
    ]

    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected or s.drop_detected for s in steps)
    min_up_z = min(s.min_up_z for s in steps)
    max_roll = max(s.max_abs_roll_deg for s in steps)
    # Transitions after initial balance should move joints
    transition_swings = [s.max_joint_swing_deg for s in steps[1:]]
    max_transition_swing = max(transition_swings, default=0.0)

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls_or_drops", no_falls, "no IMU fall-over or drop detected"),
        _check(
            "upright_throughout",
            min_up_z > 0.65,
            f"min up.z = {min_up_z:.2f} (threshold > 0.65)",
        ),
        _check(
            "postures_articulated",
            max_transition_swing > 5.0,
            f"max posture joint swing = {max_transition_swing:.1f} deg (threshold > 5.0 deg)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Posture & Balance Stability",
        description=(
            "Executes a sequence of static postures (balance, sit, buttUp, stretch, up, balance) "
            "and validates serial acknowledgment, joint articulation, and body uprightness."
        ),
        passed=passed,
        summary=(
            f"min up.z={min_up_z:.2f}, max roll={max_roll:.1f} deg, "
            f"peak swing={max_transition_swing:.1f} deg"
        ),
        metrics={
            "min_up_z": min_up_z,
            "max_abs_roll_deg": max_roll,
            "max_transition_swing_deg": max_transition_swing,
            "fall_count": sum(1 for s in steps if s.fall_detected),
        },
        checks=checks,
        steps=steps,
    )


def run_gait_benchmark(
    adapter: BittleXSimulatorAdapter,
    *,
    gait_observe_s: float = 5.0,
    settle_observe_s: float = 2.5,
) -> UseCaseResult:
    """Benchmark forward gaits and turning maneuvers with displacement and yaw metrics."""
    steps: list[CommandResult] = []
    steps.append(adapter.send_command("kbalance", observe_s=settle_observe_s))
    walk_res = adapter.send_command("kwkF", observe_s=gait_observe_s)
    steps.append(walk_res)
    trot_res = adapter.send_command("ktrF", observe_s=gait_observe_s)
    steps.append(trot_res)
    turn_left = adapter.send_command("kvtL", observe_s=gait_observe_s)
    steps.append(turn_left)
    turn_right = adapter.send_command("kvtR", observe_s=gait_observe_s)
    steps.append(turn_right)
    steps.append(adapter.send_command("kbalance", observe_s=settle_observe_s))

    gait_steps = [walk_res, trot_res, turn_left, turn_right]
    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected for s in steps)
    peak_gait_swing = max(s.max_joint_swing_deg for s in gait_steps)
    total_forward_disp = walk_res.displacement_m + trot_res.displacement_m
    walk_speed_sim = (
        walk_res.displacement_m / walk_res.duration_sim_s
        if walk_res.duration_sim_s > 0
        else 0.0
    )
    trot_speed_sim = (
        trot_res.displacement_m / trot_res.duration_sim_s
        if trot_res.duration_sim_s > 0
        else 0.0
    )
    max_yaw_turn = max(abs(turn_left.yaw_change_deg), abs(turn_right.yaw_change_deg))
    min_up_z = min(s.min_up_z for s in steps)

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls", no_falls, "no fall-over reported during gaits"),
        _check(
            "active_gait_leg_swing",
            peak_gait_swing > 20.0,
            f"peak gait leg swing = {peak_gait_swing:.1f} deg (threshold > 20.0 deg)",
        ),
        _check(
            "upright_during_locomotion",
            min_up_z > 0.6,
            f"min up.z = {min_up_z:.2f} (threshold > 0.60)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Locomotion & Gait Benchmark",
        description=(
            "Benchmarks forward walk (kwkF), trot (ktrF), and left/right spin turns (kvtL, kvtR), "
            "measuring planar displacement, simulated speed, heading yaw delta, and leg swing."
        ),
        passed=passed,
        summary=(
            f"fwd disp={total_forward_disp:.3f}m, max yaw={max_yaw_turn:.1f} deg, "
            f"peak swing={peak_gait_swing:.1f} deg"
        ),
        metrics={
            "walk_displacement_m": walk_res.displacement_m,
            "trot_displacement_m": trot_res.displacement_m,
            "total_forward_displacement_m": total_forward_disp,
            "walk_speed_sim_mps": walk_speed_sim,
            "trot_speed_sim_mps": trot_speed_sim,
            "turn_left_yaw_deg": turn_left.yaw_change_deg,
            "turn_right_yaw_deg": turn_right.yaw_change_deg,
            "peak_gait_swing_deg": peak_gait_swing,
            "min_up_z": min_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_joint_articulation_sweep(
    adapter: BittleXSimulatorAdapter,
    *,
    observe_s: float = 2.5,
) -> UseCaseResult:
    """Test individual head-pan ('m') and simultaneous multi-joint ('i') articulation."""
    commands = [
        ("kbalance", observe_s),
        ("m 0 -45", observe_s),
        ("m 0 45", observe_s),
        ("m 0 0", observe_s),
        ("i 8 40 9 40", observe_s),
        ("kbalance", observe_s),
    ]
    steps = [adapter.send_command(cmd, observe_s=obs) for cmd, obs in commands]

    head_steps = steps[1:4]
    head_swings = [
        (s.joint_ranges_deg[0][1] - s.joint_ranges_deg[0][0]) if s.joint_ranges_deg else 0.0
        for s in head_steps
    ]
    peak_head_swing = max(head_swings, default=0.0)
    multi_joint_swing = steps[4].max_joint_swing_deg
    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected for s in steps)
    min_up_z = min(s.min_up_z for s in steps)

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls", no_falls, "robot remained stable during joint sweep"),
        _check(
            "head_joint_articulated",
            peak_head_swing > 10.0,
            f"peak head joint (joint 0) swing = {peak_head_swing:.1f} deg (threshold > 10.0 deg)",
        ),
        _check(
            "upright_maintained",
            min_up_z > 0.7,
            f"min up.z = {min_up_z:.2f} (threshold > 0.70)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Precision Joint Articulation",
        description=(
            "Exercises direct joint commands (head scan m 0 -45 / m 0 45 / m 0 0 and "
            "simultaneous multi-joint i 8 40 9 40) to verify actuator responsiveness."
        ),
        passed=passed,
        summary=(
            f"head swing={peak_head_swing:.1f} deg, multi-joint swing={multi_joint_swing:.1f} deg, "
            f"min up.z={min_up_z:.2f}"
        ),
        metrics={
            "peak_head_swing_deg": peak_head_swing,
            "multi_joint_swing_deg": multi_joint_swing,
            "min_up_z": min_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_acrobatics_and_recovery(
    adapter: BittleXSimulatorAdapter,
    *,
    observe_s: float = 4.0,
) -> UseCaseResult:
    """Run expressive/dynamic behaviors and confirm clean upright recovery."""
    sequence = ["kbalance", "khi", "kpu", "krc", "kbalance"]
    steps = [adapter.send_command(cmd, observe_s=observe_s) for cmd in sequence]

    all_acked = all(s.acknowledged for s in steps)
    final_up_z = steps[-1].end_sample.pose.up_z if steps[-1].end_sample else 0.0
    peak_swing = max(s.max_joint_swing_deg for s in steps[1:3])

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check(
            "dynamic_motion_observed",
            peak_swing > 10.0,
            f"peak dynamic skill swing = {peak_swing:.1f} deg (threshold > 10.0 deg)",
        ),
        _check(
            "ends_upright",
            final_up_z > 0.85,
            f"final up.z = {final_up_z:.2f} (threshold > 0.85)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Dynamic Behaviors & Recovery",
        description=(
            "Runs expressive behaviors (hi wave, push-up) followed by explicit recovery (krc) "
            "and balance return, verifying dynamic motion and upright final state."
        ),
        passed=passed,
        summary=f"peak swing={peak_swing:.1f} deg, final up.z={final_up_z:.2f}",
        metrics={
            "peak_dynamic_swing_deg": peak_swing,
            "final_up_z": final_up_z,
            "min_up_z": min(s.min_up_z for s in steps),
        },
        checks=checks,
        steps=steps,
    )


def run_patrol_inspection_mission(
    adapter: BittleXSimulatorAdapter,
    *,
    patrol_observe_s: float = 4.5,
    step_observe_s: float = 2.5,
) -> UseCaseResult:
    """End-to-end customer demo mission: stand, patrol, scan left/right, greet, standby, rest."""
    mission_plan = [
        ("kbalance", step_observe_s),
        ("kwkF", patrol_observe_s),
        ("kbalance", step_observe_s),
        ("m 0 -45", step_observe_s),
        ("m 0 45", step_observe_s),
        ("m 0 0", step_observe_s),
        ("khi", step_observe_s + 1.0),
        ("ksit", step_observe_s),
        ("d", step_observe_s),
    ]
    steps = [adapter.send_command(cmd, observe_s=obs) for cmd, obs in mission_plan]

    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected for s in steps)
    patrol_step = steps[1]
    scan_steps = steps[3:6]
    scan_head_swing = max(
        ((s.joint_ranges_deg[0][1] - s.joint_ranges_deg[0][0]) if s.joint_ranges_deg else 0.0)
        for s in scan_steps
    )
    # Exclude final 'd' (servos off) when evaluating active-mission uprightness
    active_min_up_z = min(s.min_up_z for s in steps[:-1])

    checks = [
        _check(
            "all_mission_stages_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls", no_falls, "no fall-over during patrol mission"),
        _check(
            "patrol_gait_active",
            patrol_step.max_joint_swing_deg > 15.0,
            f"patrol gait swing = {patrol_step.max_joint_swing_deg:.1f} deg (threshold > 15.0 deg)",
        ),
        _check(
            "inspection_head_scan_active",
            scan_head_swing > 10.0,
            f"head scan swing = {scan_head_swing:.1f} deg (threshold > 10.0 deg)",
        ),
        _check(
            "active_mission_upright",
            active_min_up_z > 0.65,
            f"active min up.z = {active_min_up_z:.2f} (threshold > 0.65)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Autonomous Patrol & Inspection Mission",
        description=(
            "Customer-facing end-to-end mission: balance ready -> patrol forward -> halt -> "
            "pan head left/right to inspect -> greet with wave -> sit standby -> rest."
        ),
        passed=passed,
        summary=(
            f"patrol disp={patrol_step.displacement_m:.3f}m, "
            f"scan swing={scan_head_swing:.1f} deg, active min up.z={active_min_up_z:.2f}"
        ),
        metrics={
            "patrol_displacement_m": patrol_step.displacement_m,
            "patrol_gait_swing_deg": patrol_step.max_joint_swing_deg,
            "inspection_head_swing_deg": scan_head_swing,
            "active_min_up_z": active_min_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_repo_example_on_simulator(
    adapter: BittleXSimulatorAdapter,
    *,
    example_path: Path | None = None,
    observe_scale: float = 0.8,
) -> UseCaseResult:
    """Run this repository's unmodified demos/petoiRobotExample.py on the live simulator."""
    target = example_path or (
        Path(__file__).resolve().parent.parent / "demos" / "petoiRobotExample.py"
    )
    proxy = PetoiRobotSimulatorProxy(
        adapter,
        manage_lifecycle=False,
        observe_scale=observe_scale,
    )
    fake_module = types.ModuleType("PetoiRobot")
    for attr in (
        "autoConnect",
        "closePort",
        "absValList",
        "sendSkillStr",
        "rotateJoints",
        "play",
    ):
        setattr(fake_module, attr, getattr(proxy, attr))

    with patch.dict(sys.modules, {"PetoiRobot": fake_module}):
        runpy.run_path(str(target), run_name="__main__")

    steps = proxy.history
    all_acked = bool(steps) and all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected for s in steps)
    peak_swing = max((s.max_joint_swing_deg for s in steps), default=0.0)

    checks = [
        _check(
            "example_dispatched_commands",
            len(steps) >= 4,
            f"dispatched {len(steps)} commands from {target.name}",
        ),
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls", no_falls, "no fall-over during repo example execution"),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Repository Example (petoiRobotExample.py)",
        description=(
            "Executes OpenCatPythonAPI/demos/petoiRobotExample.py directly against the live "
            "Bittle X simulator via PetoiRobotSimulatorProxy (sit -> up -> head rotate -> melody)."
        ),
        passed=passed,
        summary=f"{len(steps)} repo API calls executed live, peak swing={peak_swing:.1f} deg",
        metrics={
            "command_count": len(steps),
            "peak_swing_deg": peak_swing,
        },
        checks=checks,
        steps=steps,
    )


def run_all_usecases(
    adapter: BittleXSimulatorAdapter,
    *,
    fast: bool = False,
) -> SuiteReport:
    """Run the full robotic use-case suite and return an aggregate SuiteReport."""
    scale = 0.65 if fast else 1.0
    results = [
        run_repo_example_on_simulator(adapter, observe_scale=0.8 * scale),
        run_posture_stability_suite(adapter, observe_s=3.5 * scale),
        run_joint_articulation_sweep(adapter, observe_s=2.5 * scale),
        run_gait_benchmark(
            adapter,
            gait_observe_s=5.0 * scale,
            settle_observe_s=2.5 * scale,
        ),
        run_acrobatics_and_recovery(adapter, observe_s=4.0 * scale),
        run_patrol_inspection_mission(
            adapter,
            patrol_observe_s=4.5 * scale,
            step_observe_s=2.5 * scale,
        ),
    ]
    return make_suite_report(adapter.config.url, results)
