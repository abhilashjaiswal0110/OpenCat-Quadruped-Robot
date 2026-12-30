"""Bittle X browser simulator adapter and measurable robotic use cases."""

from .adapter import (
    BittleXSimulatorAdapter,
    CommandResult,
    PetoiRobotSimulatorProxy,
    PoseMetrics,
    SimulatorConfig,
    TelemetrySample,
    compute_pose_metrics,
)
from .report import SuiteReport, UseCaseResult, format_markdown_report, save_reports
from .usecases import (
    run_acrobatics_and_recovery,
    run_all_usecases,
    run_gait_benchmark,
    run_joint_articulation_sweep,
    run_patrol_inspection_mission,
    run_posture_stability_suite,
    run_repo_example_on_simulator,
)

__all__ = [
    "BittleXSimulatorAdapter",
    "CommandResult",
    "PetoiRobotSimulatorProxy",
    "PoseMetrics",
    "SimulatorConfig",
    "SuiteReport",
    "TelemetrySample",
    "UseCaseResult",
    "compute_pose_metrics",
    "format_markdown_report",
    "run_acrobatics_and_recovery",
    "run_all_usecases",
    "run_gait_benchmark",
    "run_joint_articulation_sweep",
    "run_patrol_inspection_mission",
    "run_posture_stability_suite",
    "run_repo_example_on_simulator",
    "save_reports",
]
