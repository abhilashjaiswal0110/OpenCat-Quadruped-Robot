"""CLI runner for Bittle X browser simulator robotic use cases and customer demos."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Sequence

if __package__ in (None, ""):
    # Allow running directly as `python OpenCatPythonAPI/simulator/run_demo.py`
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from simulator.adapter import DEFAULT_SIMULATOR_URL, BittleXSimulatorAdapter, SimulatorConfig
    from simulator.report import format_markdown_report, make_suite_report, save_reports
    from simulator.usecases import (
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
else:
    from .adapter import DEFAULT_SIMULATOR_URL, BittleXSimulatorAdapter, SimulatorConfig
    from .report import format_markdown_report, make_suite_report, save_reports
    from .usecases import (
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


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run measurable Bittle X robotic use cases in the browser simulator."
    )
    parser.add_argument(
        "--suite",
        choices=(
            "all",
            "advanced",
            "repo-example",
            "posture",
            "joints",
            "gait",
            "recovery",
            "mission",
            "nav",
            "confined",
            "fault-recovery",
            "terrain",
        ),
        default="mission",
        help="Use-case suite to execute (default: mission).",
    )
    parser.add_argument(
        "--headed",
        action="store_true",
        help="Show the browser window live (recommended for customer demos).",
    )
    parser.add_argument(
        "--channel",
        default="chrome",
        help="Playwright browser channel (chrome, msedge, or empty for bundled chromium).",
    )
    parser.add_argument(
        "--url",
        default=DEFAULT_SIMULATOR_URL,
        help=f"Simulator URL (default: {DEFAULT_SIMULATOR_URL}).",
    )
    parser.add_argument(
        "--fast",
        action="store_true",
        help="Use shorter per-command observation windows for quicker runs.",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Optional path to write the JSON metrics report.",
    )
    parser.add_argument(
        "--md-out",
        type=Path,
        default=None,
        help="Optional path to write the Markdown customer report.",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    config = SimulatorConfig(
        url=args.url,
        headless=not args.headed,
        browser_channel=args.channel or None,
    )
    scale = 0.65 if args.fast else 1.0

    with BittleXSimulatorAdapter(config) as adapter:
        if args.suite == "all":
            report = run_all_usecases(adapter, fast=args.fast)
        elif args.suite == "advanced":
            report = run_advanced_usecases(adapter, fast=args.fast)
        elif args.suite == "repo-example":
            report = make_suite_report(
                config.url, [run_repo_example_on_simulator(adapter, observe_scale=0.8 * scale)]
            )
        elif args.suite == "posture":
            report = make_suite_report(
                config.url, [run_posture_stability_suite(adapter, observe_s=3.5 * scale)]
            )
        elif args.suite == "joints":
            report = make_suite_report(
                config.url, [run_joint_articulation_sweep(adapter, observe_s=2.5 * scale)]
            )
        elif args.suite == "gait":
            report = make_suite_report(
                config.url,
                [
                    run_gait_benchmark(
                        adapter,
                        gait_observe_s=5.0 * scale,
                        settle_observe_s=2.5 * scale,
                    )
                ],
            )
        elif args.suite == "recovery":
            report = make_suite_report(
                config.url, [run_acrobatics_and_recovery(adapter, observe_s=4.0 * scale)]
            )
        elif args.suite == "nav":
            adv_scale = 0.7 if args.fast else 1.0
            report = make_suite_report(
                config.url,
                [
                    run_closed_loop_navigation(
                        adapter,
                        leg_observe_s=5.0 * adv_scale,
                        turn_observe_s=4.5 * adv_scale,
                        settle_observe_s=2.5 * adv_scale,
                    )
                ],
            )
        elif args.suite == "confined":
            adv_scale = 0.7 if args.fast else 1.0
            report = make_suite_report(
                config.url,
                [
                    run_confined_space_inspection(
                        adapter,
                        crawl_observe_s=5.5 * adv_scale,
                        back_observe_s=4.5 * adv_scale,
                        inspect_observe_s=3.0 * adv_scale,
                        settle_observe_s=2.5 * adv_scale,
                    )
                ],
            )
        elif args.suite == "fault-recovery":
            adv_scale = 0.7 if args.fast else 1.0
            report = make_suite_report(
                config.url,
                [
                    run_fault_injection_and_self_righting(
                        adapter,
                        fault_observe_s=7.0 * adv_scale,
                        recover_observe_s=8.0 * adv_scale,
                        walk_observe_s=5.0 * adv_scale,
                        settle_observe_s=3.0 * adv_scale,
                    )
                ],
            )
        elif args.suite == "terrain":
            adv_scale = 0.7 if args.fast else 1.0
            report = make_suite_report(
                config.url,
                [
                    run_terrain_adaptation_and_payload_stance(
                        adapter,
                        gait_observe_s=4.5 * adv_scale,
                        stance_observe_s=3.0 * adv_scale,
                        settle_observe_s=2.5 * adv_scale,
                    )
                ],
            )
        else:
            report = make_suite_report(
                config.url,
                [
                    run_patrol_inspection_mission(
                        adapter,
                        patrol_observe_s=4.5 * scale,
                        step_observe_s=2.5 * scale,
                    )
                ],
            )

    markdown = format_markdown_report(report)
    print(markdown)

    written = save_reports(report, json_path=args.json_out, md_path=args.md_out)
    for kind, path in written.items():
        print(f"Saved {kind} report to {path}")

    return 0 if report.all_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
