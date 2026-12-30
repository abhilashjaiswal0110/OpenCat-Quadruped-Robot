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
        run_all_usecases,
        run_gait_benchmark,
        run_joint_articulation_sweep,
        run_patrol_inspection_mission,
        run_posture_stability_suite,
        run_repo_example_on_simulator,
    )
else:
    from .adapter import DEFAULT_SIMULATOR_URL, BittleXSimulatorAdapter, SimulatorConfig
    from .report import format_markdown_report, make_suite_report, save_reports
    from .usecases import (
        run_acrobatics_and_recovery,
        run_all_usecases,
        run_gait_benchmark,
        run_joint_articulation_sweep,
        run_patrol_inspection_mission,
        run_posture_stability_suite,
        run_repo_example_on_simulator,
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run measurable Bittle X robotic use cases in the browser simulator."
    )
    parser.add_argument(
        "--suite",
        choices=("all", "repo-example", "posture", "joints", "gait", "recovery", "mission"),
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
