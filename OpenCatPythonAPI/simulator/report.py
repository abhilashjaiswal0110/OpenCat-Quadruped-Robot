"""Structured JSON and Markdown reporting for simulator use-case runs."""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .adapter import CommandResult


@dataclass
class UseCaseResult:
    """Measured outcome of a single robotic use case."""

    name: str
    description: str
    passed: bool
    summary: str
    metrics: dict[str, Any] = field(default_factory=dict)
    checks: list[dict[str, Any]] = field(default_factory=list)
    steps: list[CommandResult] = field(default_factory=list)

    @property
    def total_wall_s(self) -> float:
        return sum(step.duration_wall_s for step in self.steps)

    @property
    def total_sim_s(self) -> float:
        return sum(step.duration_sim_s for step in self.steps)


@dataclass
class SuiteReport:
    """Aggregate report across one or more simulator use cases."""

    simulator_url: str
    generated_at_utc: str
    results: list[UseCaseResult] = field(default_factory=list)

    @property
    def all_passed(self) -> bool:
        return bool(self.results) and all(r.passed for r in self.results)

    def to_dict(self) -> dict[str, Any]:
        return {
            "simulator_url": self.simulator_url,
            "generated_at_utc": self.generated_at_utc,
            "all_passed": self.all_passed,
            "passed_count": sum(1 for r in self.results if r.passed),
            "total_count": len(self.results),
            "results": [
                {
                    "name": r.name,
                    "description": r.description,
                    "passed": r.passed,
                    "summary": r.summary,
                    "total_wall_s": round(r.total_wall_s, 3),
                    "total_sim_s": round(r.total_sim_s, 3),
                    "metrics": r.metrics,
                    "checks": r.checks,
                    "steps": [asdict(step) for step in r.steps],
                }
                for r in self.results
            ],
        }


def make_suite_report(simulator_url: str, results: list[UseCaseResult]) -> SuiteReport:
    return SuiteReport(
        simulator_url=simulator_url,
        generated_at_utc=datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        results=results,
    )


def format_markdown_report(report: SuiteReport) -> str:
    """Render a customer-ready Markdown scorecard for a simulator suite run."""
    lines: list[str] = [
        "# Bittle X Simulator - Robotic Use-Case Report",
        "",
        f"- **Simulator URL:** `{report.simulator_url}`",
        f"- **Generated (UTC):** `{report.generated_at_utc}`",
        f"- **Overall Status:** `{'PASS' if report.all_passed else 'FAIL'}` "
        f"({sum(1 for r in report.results if r.passed)}/{len(report.results)} passed)",
        "",
        "> **Note:** Measurements reflect the hosted virtual Bittle X (ESP32) simulator. "
        "Browser wall-clock time differs from simulated physics time according to each step's "
        "realtime ratio. Physical NyBoard/BiBoard hardware must still be validated separately.",
        "",
        "## Executive Summary",
        "",
        "| Use Case | Status | Commands | Acked | Wall (s) | Sim (s) | Summary |",
        "| --- | :---: | :---: | :---: | :---: | :---: | --- |",
    ]

    for r in report.results:
        acked = sum(1 for s in r.steps if s.acknowledged)
        status = "PASS" if r.passed else "FAIL"
        lines.append(
            f"| {r.name} | **{status}** | {len(r.steps)} | {acked}/{len(r.steps)} | "
            f"{r.total_wall_s:.2f} | {r.total_sim_s:.2f} | {r.summary} |"
        )

    for r in report.results:
        lines.extend(
            [
                "",
                f"## {r.name} ({'PASS' if r.passed else 'FAIL'})",
                "",
                r.description,
                "",
            ]
        )

        if r.metrics:
            lines.append("**Key Metrics:**")
            lines.append("")
            for k, v in r.metrics.items():
                if isinstance(v, float):
                    lines.append(f"- `{k}`: `{v:.3f}`")
                else:
                    lines.append(f"- `{k}`: `{v}`")
            lines.append("")

        if r.checks:
            lines.append("**Validation Checks:**")
            lines.append("")
            for chk in r.checks:
                mark = "PASS" if chk.get("passed") else "FAIL"
                lines.append(f"- [{mark}] {chk.get('name')}: {chk.get('detail', '')}")
            lines.append("")

        if r.steps:
            lines.extend(
                [
                    "| # | Command | Ack | Ack (s) | Wall (s) | Sim (s) | Max Swing (deg) | "
                    "Disp (m) | Yaw Delta (deg) | Min up.z | Max Roll (deg) | Fall |",
                    "| :---: | --- | :---: | :---: | :---: | :---: | :---: | "
                    ":---: | :---: | :---: | :---: | :---: |",
                ]
            )
            for idx, step in enumerate(r.steps, start=1):
                ack_s = f"{step.ack_wall_time_s:.2f}" if step.ack_wall_time_s is not None else "-"
                lines.append(
                    f"| {idx} | `{step.command}` | {'yes' if step.acknowledged else 'no'} | "
                    f"{ack_s} | {step.duration_wall_s:.2f} | {step.duration_sim_s:.2f} | "
                    f"{step.max_joint_swing_deg:.1f} | {step.displacement_m:.3f} | "
                    f"{step.yaw_change_deg:.1f} | {step.min_up_z:.2f} | "
                    f"{step.max_abs_roll_deg:.1f} | {'YES' if step.fall_detected else 'no'} |"
                )

    lines.append("")
    return "\n".join(lines)


def save_reports(
    report: SuiteReport,
    *,
    json_path: Path | None = None,
    md_path: Path | None = None,
) -> dict[str, Path]:
    """Write JSON and/or Markdown report files to disk."""
    written: dict[str, Path] = {}
    if json_path is not None:
        json_path.parent.mkdir(parents=True, exist_ok=True)
        json_path.write_text(json.dumps(report.to_dict(), indent=2), encoding="utf-8")
        written["json"] = json_path
    if md_path is not None:
        md_path.parent.mkdir(parents=True, exist_ok=True)
        md_path.write_text(format_markdown_report(report), encoding="utf-8")
        written["markdown"] = md_path
    return written
