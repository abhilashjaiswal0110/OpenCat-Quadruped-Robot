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

from .adapter import (
    BittleXSimulatorAdapter,
    CommandResult,
    PetoiRobotSimulatorProxy,
    normalize_angle_delta_deg,
)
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


def run_closed_loop_navigation(
    adapter: BittleXSimulatorAdapter,
    *,
    target_turn_deg: float = 35.0,
    yaw_tolerance_deg: float = 8.0,
    max_turn_wall_s: float = 20.0,
    leg_observe_s: float = 5.0,
    turn_observe_s: float = 4.5,
    settle_observe_s: float = 2.5,
) -> UseCaseResult:
    """Closed-loop L-shaped corridor navigation using continuous live yaw feedback."""
    steps: list[CommandResult] = []
    turn_budget_s = max(max_turn_wall_s, turn_observe_s)

    # 1. Establish reference heading and origin
    start_bal = adapter.send_command("kbalance", observe_s=settle_observe_s)
    steps.append(start_bal)
    ref_yaw = start_bal.end_sample.pose.yaw_deg if start_bal.end_sample else 0.0

    # 2. Leg 1: forward corridor advance
    leg1 = adapter.send_command("kwkF", observe_s=leg_observe_s)
    steps.append(leg1)

    # 3. Closed-loop continuous turn toward ref_yaw + target_turn_deg
    target_yaw = normalize_angle_delta_deg(ref_yaw + target_turn_deg)
    current_yaw = leg1.end_sample.pose.yaw_deg if leg1.end_sample else ref_yaw
    initial_err = normalize_angle_delta_deg(target_yaw - current_yaw)
    turn_cmd = "kvtL" if initial_err >= 0 else "kvtR"
    turn_step = adapter.send_command(
        turn_cmd,
        observe_s=turn_budget_s,
        stop_when=lambda s: abs(normalize_angle_delta_deg(target_yaw - s.pose.yaw_deg))
        <= yaw_tolerance_deg,
    )
    steps.append(turn_step)

    # Arrest turn with kbalance so heading stabilizes before Leg 2
    mid_bal = adapter.send_command("kbalance", observe_s=settle_observe_s)
    steps.append(mid_bal)
    post_turn_yaw = mid_bal.end_sample.pose.yaw_deg if mid_bal.end_sample else ref_yaw
    turn_yaw_delta = normalize_angle_delta_deg(post_turn_yaw - ref_yaw)

    # 4. Leg 2: perpendicular aisle advance along new heading
    leg2 = adapter.send_command("kwkF", observe_s=leg_observe_s)
    steps.append(leg2)

    # 5. Closed-loop continuous return toward initial reference heading
    pre_return_yaw = leg2.end_sample.pose.yaw_deg if leg2.end_sample else post_turn_yaw
    return_err = normalize_angle_delta_deg(ref_yaw - pre_return_yaw)
    return_cmd = "kvtL" if return_err >= 0 else "kvtR"
    return_step = adapter.send_command(
        return_cmd,
        observe_s=turn_budget_s,
        stop_when=lambda s: abs(normalize_angle_delta_deg(ref_yaw - s.pose.yaw_deg))
        <= yaw_tolerance_deg,
    )
    steps.append(return_step)

    end_bal = adapter.send_command("kbalance", observe_s=settle_observe_s)
    steps.append(end_bal)

    final_yaw = end_bal.end_sample.pose.yaw_deg if end_bal.end_sample else post_turn_yaw
    final_heading_err = normalize_angle_delta_deg(final_yaw - ref_yaw)
    total_path_m = sum(s.displacement_m for s in steps)
    leg_path_m = leg1.displacement_m + leg2.displacement_m
    peak_gait_swing = max(leg1.max_joint_swing_deg, leg2.max_joint_swing_deg)
    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected or s.drop_detected for s in steps)
    min_up_z = min(s.min_up_z for s in steps)

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls_or_drops", no_falls, "no IMU fall-over or drop detected"),
        _check(
            "upright_throughout",
            min_up_z > 0.60,
            f"min up.z = {min_up_z:.2f} (threshold > 0.60)",
        ),
        _check(
            "corridor_traverse_active",
            peak_gait_swing > 20.0 and total_path_m > 0.04,
            f"path = {total_path_m:.3f} m, leg swing = {peak_gait_swing:.1f} deg",
        ),
        _check(
            "closed_loop_turn_achieved",
            abs(turn_yaw_delta) >= 15.0,
            f"achieved turn delta = {turn_yaw_delta:.1f} deg (target {target_turn_deg:.1f} deg)",
        ),
        _check(
            "heading_return_reduced_error",
            abs(final_heading_err) < abs(turn_yaw_delta),
            f"final heading error = {final_heading_err:.1f} deg vs turn peak {turn_yaw_delta:.1f} deg",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Closed-Loop Heading Navigation & Waypoint Circuit",
        description=(
            "Uses continuous live yaw telemetry feedback (stop_when) to execute a 2-leg L-shaped "
            "corridor traverse (walk -> closed-loop turn -> perpendicular walk -> return to heading)."
        ),
        passed=passed,
        summary=(
            f"path={total_path_m:.3f}m, turn={turn_yaw_delta:.1f} deg, "
            f"final err={final_heading_err:.1f} deg, min up.z={min_up_z:.2f}"
        ),
        metrics={
            "total_path_m": total_path_m,
            "leg_path_m": leg_path_m,
            "target_turn_deg": target_turn_deg,
            "achieved_turn_yaw_deg": turn_yaw_delta,
            "final_heading_error_deg": final_heading_err,
            "turn_wall_s": turn_step.duration_wall_s,
            "return_wall_s": return_step.duration_wall_s,
            "peak_gait_swing_deg": peak_gait_swing,
            "min_up_z": min_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_confined_space_inspection(
    adapter: BittleXSimulatorAdapter,
    *,
    crawl_observe_s: float = 5.5,
    back_observe_s: float = 4.5,
    inspect_observe_s: float = 3.0,
    settle_observe_s: float = 2.5,
) -> UseCaseResult:
    """Low-clearance crawl entry, multi-angle sensor inspection, and reverse extraction."""
    plan = [
        ("kbalance", settle_observe_s),
        ("kcrF", crawl_observe_s),
        ("ksnf", inspect_observe_s),
        ("kck", inspect_observe_s),
        ("m 0 -55", settle_observe_s),
        ("m 0 55", settle_observe_s),
        ("m 0 0", settle_observe_s),
        ("kbk", back_observe_s),
        ("kbalance", settle_observe_s),
    ]
    steps = [adapter.send_command(cmd, observe_s=obs) for cmd, obs in plan]

    stand_step = steps[0]
    crawl_step = steps[1]
    head_steps = steps[4:7]
    back_step = steps[7]
    final_step = steps[8]

    stand_z = stand_step.end_sample.pose.z if stand_step.end_sample else 0.0
    crawl_end_z = crawl_step.end_sample.pose.z if crawl_step.end_sample else stand_z
    com_drop_m = stand_z - crawl_end_z

    head_swing = max(
        ((s.joint_ranges_deg[0][1] - s.joint_ranges_deg[0][0]) if s.joint_ranges_deg else 0.0)
        for s in head_steps
    )
    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected or s.drop_detected for s in steps)
    min_up_z = min(s.min_up_z for s in steps)
    final_up_z = final_step.end_sample.pose.up_z if final_step.end_sample else 0.0

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls_or_drops", no_falls, "no IMU fall-over or drop detected"),
        _check(
            "upright_maintained",
            min_up_z > 0.55,
            f"min up.z = {min_up_z:.2f} (threshold > 0.55)",
        ),
        _check(
            "crawl_entry_active",
            crawl_step.max_joint_swing_deg > 20.0,
            f"crawl swing = {crawl_step.max_joint_swing_deg:.1f} deg, CoM drop = {com_drop_m * 1000:.1f} mm",
        ),
        _check(
            "inspection_head_sweep_active",
            head_swing > 15.0,
            f"head sweep swing = {head_swing:.1f} deg (threshold > 15.0 deg)",
        ),
        _check(
            "reverse_extraction_active",
            back_step.max_joint_swing_deg > 20.0,
            f"reverse gait swing = {back_step.max_joint_swing_deg:.1f} deg, disp = {back_step.displacement_m:.3f} m",
        ),
        _check(
            "final_stance_restored",
            final_up_z > 0.85,
            f"final up.z = {final_up_z:.2f} (threshold > 0.85)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Confined-Space Crawl, Inspection & Reverse Extraction",
        description=(
            "Simulates under-equipment / search-and-rescue inspection: lower CoM into crawl "
            "(kcrF), run low sniff/check + panoramic head scan, reverse out (kbk) without U-turn, "
            "and restore standing balance."
        ),
        passed=passed,
        summary=(
            f"CoM drop={com_drop_m * 1000:.1f}mm, crawl swing={crawl_step.max_joint_swing_deg:.1f} deg, "
            f"back disp={back_step.displacement_m:.3f}m, final up.z={final_up_z:.2f}"
        ),
        metrics={
            "stand_z_m": stand_z,
            "crawl_end_z_m": crawl_end_z,
            "com_drop_mm": com_drop_m * 1000.0,
            "crawl_swing_deg": crawl_step.max_joint_swing_deg,
            "head_sweep_swing_deg": head_swing,
            "reverse_swing_deg": back_step.max_joint_swing_deg,
            "reverse_displacement_m": back_step.displacement_m,
            "min_up_z": min_up_z,
            "final_up_z": final_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_fault_injection_and_self_righting(
    adapter: BittleXSimulatorAdapter,
    *,
    fault_observe_s: float = 7.0,
    recover_observe_s: float = 8.0,
    walk_observe_s: float = 5.0,
    settle_observe_s: float = 3.0,
    max_recovery_attempts: int = 2,
) -> UseCaseResult:
    """Inject a roll/tip-over disturbance, self-right via closed-loop krc, and prove post-fault walk."""
    steps: list[CommandResult] = []

    # 1. Baseline upright stance
    steps.append(adapter.send_command("kbalance", observe_s=settle_observe_s))

    # 2. Intentional roll/tip-over fault injection
    fault_step = adapter.send_command("krl", observe_s=fault_observe_s)
    steps.append(fault_step)

    # 3. Closed-loop autonomous self-righting with telemetry verification
    recovery_steps: list[CommandResult] = []
    for _ in range(max_recovery_attempts):
        rec = adapter.send_command("krc", observe_s=recover_observe_s, timeout_s=30.0)
        steps.append(rec)
        recovery_steps.append(rec)
        if rec.end_sample and rec.end_sample.pose.up_z > 0.80:
            break

    # 4. Re-establish balance (allow extra timeout for multi-frame krc completion)
    post_rec_bal = adapter.send_command("kbalance", observe_s=settle_observe_s, timeout_s=35.0)
    steps.append(post_rec_bal)

    # 5. Post-recovery mission readiness walk + final balance
    post_walk = adapter.send_command("kwkF", observe_s=walk_observe_s)
    steps.append(post_walk)
    final_bal = adapter.send_command("kbalance", observe_s=settle_observe_s)
    steps.append(final_bal)

    all_acked = all(s.acknowledged for s in steps)
    disturbance_steps = [fault_step] + recovery_steps
    peak_fault_roll = max(s.max_abs_roll_deg for s in disturbance_steps)
    min_fault_up_z = min(s.min_up_z for s in disturbance_steps)
    post_recover_up_z = post_rec_bal.end_sample.pose.up_z if post_rec_bal.end_sample else 0.0
    final_up_z = final_bal.end_sample.pose.up_z if final_bal.end_sample else 0.0
    post_walk_ok = (
        post_walk.max_joint_swing_deg > 15.0
        and not post_walk.fall_detected
        and post_walk.min_up_z > 0.65
    )

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check(
            "attitude_disturbance_observed",
            peak_fault_roll > 25.0 or min_fault_up_z < 0.85,
            f"peak roll = {peak_fault_roll:.1f} deg, min up.z = {min_fault_up_z:.2f}",
        ),
        _check(
            "autonomous_self_righting_succeeded",
            post_recover_up_z > 0.80,
            f"post-recovery up.z = {post_recover_up_z:.2f} in {len(recovery_steps)} attempt(s)",
        ),
        _check(
            "post_recovery_locomotion_ready",
            post_walk_ok,
            f"post-recovery walk swing = {post_walk.max_joint_swing_deg:.1f} deg, "
            f"disp = {post_walk.displacement_m:.3f} m, min up.z = {post_walk.min_up_z:.2f}",
        ),
        _check(
            "ends_upright_and_stable",
            final_up_z > 0.85,
            f"final up.z = {final_up_z:.2f} (threshold > 0.85)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Fault Injection & Autonomous Self-Righting Recovery",
        description=(
            "Injects a severe roll disturbance (krl), verifies attitude loss via telemetry, "
            "executes closed-loop self-righting (krc), and proves post-fault walking readiness."
        ),
        passed=passed,
        summary=(
            f"fault roll={peak_fault_roll:.1f} deg (min up.z={min_fault_up_z:.2f}) -> "
            f"recovered up.z={post_recover_up_z:.2f}, post-walk disp={post_walk.displacement_m:.3f}m"
        ),
        metrics={
            "peak_fault_roll_deg": peak_fault_roll,
            "min_fault_up_z": min_fault_up_z,
            "recovery_attempts": len(recovery_steps),
            "post_recover_up_z": post_recover_up_z,
            "post_walk_displacement_m": post_walk.displacement_m,
            "post_walk_swing_deg": post_walk.max_joint_swing_deg,
            "final_up_z": final_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_terrain_adaptation_and_payload_stance(
    adapter: BittleXSimulatorAdapter,
    *,
    gait_observe_s: float = 4.5,
    stance_observe_s: float = 3.0,
    settle_observe_s: float = 2.5,
) -> UseCaseResult:
    """Adaptive multi-gait transit (crawl, walk, curved steer, trot) + level payload stance."""
    plan = [
        ("kbalance", settle_observe_s),
        ("kcrF", gait_observe_s),
        ("kwkF", gait_observe_s),
        ("kwkL", gait_observe_s),
        ("kwkR", gait_observe_s),
        ("ktrF", gait_observe_s),
        ("ktbl", stance_observe_s),
        ("b 14 8 16 8 18 4", 1.5),
        ("kbalance", settle_observe_s),
        ("d", settle_observe_s),
    ]
    steps = [adapter.send_command(cmd, observe_s=obs) for cmd, obs in plan]

    crawl_step = steps[1]
    walk_step = steps[2]
    walk_left_step = steps[3]
    walk_right_step = steps[4]
    trot_step = steps[5]
    table_step = steps[6]
    gait_steps = [crawl_step, walk_step, walk_left_step, walk_right_step, trot_step]

    all_acked = all(s.acknowledged for s in steps)
    no_falls = not any(s.fall_detected or s.drop_detected for s in steps)
    # Exclude final 'd' (servos off) from active uprightness check
    active_min_up_z = min(s.min_up_z for s in steps[:-1])
    min_gait_swing = min(s.max_joint_swing_deg for s in gait_steps)
    table_end_up_z = table_step.end_sample.pose.up_z if table_step.end_sample else 0.0
    total_disp_m = sum(s.displacement_m for s in gait_steps)

    checks = [
        _check(
            "all_commands_acknowledged",
            all_acked,
            f"{sum(1 for s in steps if s.acknowledged)}/{len(steps)} acknowledged",
        ),
        _check("zero_falls_or_drops", no_falls, "no fall-over across all gait transitions"),
        _check(
            "all_gait_regimes_active",
            min_gait_swing > 15.0,
            f"min gait swing across crawl/walk/curve/trot = {min_gait_swing:.1f} deg (> 15.0 deg)",
        ),
        _check(
            "payload_table_stance_level",
            table_end_up_z > 0.85 and table_step.max_abs_roll_deg < 25.0,
            f"ktbl end up.z = {table_end_up_z:.2f}, max roll = {table_step.max_abs_roll_deg:.1f} deg",
        ),
        _check(
            "active_mission_upright",
            active_min_up_z > 0.60,
            f"active min up.z = {active_min_up_z:.2f} (threshold > 0.60)",
        ),
    ]
    passed = all(c["passed"] for c in checks)
    return UseCaseResult(
        name="Multi-Gait Terrain Adaptation & Payload-Safe Stance",
        description=(
            "Transitions across crawl (kcrF), walk (kwkF), curved steering (kwkL/kwkR), and "
            "trot (ktrF), then holds a level braced table stance (ktbl) with status tone and rest."
        ),
        passed=passed,
        summary=(
            f"total disp={total_disp_m:.3f}m, min gait swing={min_gait_swing:.1f} deg, "
            f"ktbl up.z={table_end_up_z:.2f}"
        ),
        metrics={
            "total_gait_displacement_m": total_disp_m,
            "crawl_swing_deg": crawl_step.max_joint_swing_deg,
            "walk_swing_deg": walk_step.max_joint_swing_deg,
            "walk_left_yaw_deg": walk_left_step.yaw_change_deg,
            "walk_right_yaw_deg": walk_right_step.yaw_change_deg,
            "trot_swing_deg": trot_step.max_joint_swing_deg,
            "table_end_up_z": table_end_up_z,
            "table_max_roll_deg": table_step.max_abs_roll_deg,
            "active_min_up_z": active_min_up_z,
        },
        checks=checks,
        steps=steps,
    )


def run_advanced_usecases(
    adapter: BittleXSimulatorAdapter,
    *,
    fast: bool = False,
) -> SuiteReport:
    """Run the 4 advanced real-world robotic use cases and return a SuiteReport."""
    scale = 0.7 if fast else 1.0
    results = [
        run_closed_loop_navigation(
            adapter,
            leg_observe_s=5.0 * scale,
            turn_observe_s=4.5 * scale,
            settle_observe_s=2.5 * scale,
        ),
        run_confined_space_inspection(
            adapter,
            crawl_observe_s=5.5 * scale,
            back_observe_s=4.5 * scale,
            inspect_observe_s=3.0 * scale,
            settle_observe_s=2.5 * scale,
        ),
        run_fault_injection_and_self_righting(
            adapter,
            fault_observe_s=7.0 * scale,
            recover_observe_s=8.0 * scale,
            walk_observe_s=5.0 * scale,
            settle_observe_s=3.0 * scale,
        ),
        run_terrain_adaptation_and_payload_stance(
            adapter,
            gait_observe_s=4.5 * scale,
            stance_observe_s=3.0 * scale,
            settle_observe_s=2.5 * scale,
        ),
    ]
    return make_suite_report(adapter.config.url, results)


def run_all_usecases(
    adapter: BittleXSimulatorAdapter,
    *,
    fast: bool = False,
) -> SuiteReport:
    """Run the full robotic use-case suite (baseline + advanced) and return a SuiteReport."""
    scale = 0.65 if fast else 1.0
    adv_scale = 0.7 if fast else 1.0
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
        run_closed_loop_navigation(
            adapter,
            leg_observe_s=5.0 * adv_scale,
            turn_observe_s=4.5 * adv_scale,
            settle_observe_s=2.5 * adv_scale,
        ),
        run_confined_space_inspection(
            adapter,
            crawl_observe_s=5.5 * adv_scale,
            back_observe_s=4.5 * adv_scale,
            inspect_observe_s=3.0 * adv_scale,
            settle_observe_s=2.5 * adv_scale,
        ),
        run_fault_injection_and_self_righting(
            adapter,
            fault_observe_s=7.0 * adv_scale,
            recover_observe_s=8.0 * adv_scale,
            walk_observe_s=5.0 * adv_scale,
            settle_observe_s=3.0 * adv_scale,
        ),
        run_terrain_adaptation_and_payload_stance(
            adapter,
            gait_observe_s=4.5 * adv_scale,
            stance_observe_s=3.0 * adv_scale,
            settle_observe_s=2.5 * adv_scale,
        ),
    ]
    return make_suite_report(adapter.config.url, results)
