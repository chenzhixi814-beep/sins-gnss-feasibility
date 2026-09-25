"""Versioned, configuration-derived study inventory shared by all consumers."""

from __future__ import annotations

from typing import Any

VERSION = "study-output-v2"
NAVIGATION_INTERFACE_VERSION = "navigation-interface-v2"
FIXED_CONTINUOUS_VERSION = "fixed-continuous-v1"
MONTE_CARLO_CONDITION_FILES = [
    "aggregate/time_statistics.tsv",
    "aggregate/trial_statistics.csv",
    "aggregate/endpoint_statistics.csv",
    "aggregate/bias_endpoint_errors.csv",
    "aggregate/summary.json",
    "aggregate/plot_manifest.json",
    "manual_review.yaml",
]
MONTE_CARLO_TRIAL_FILES = [
    "navigation_1hz.tsv",
    "trial.json",
    "run.log",
]
FIXED_CONTINUOUS_FILES = [
    "driver.conf",
    "manifest.json",
    "manual_review.yaml",
    "call_audit.json",
    "phase_transitions.json",
    "outputs/navigation.tsv",
    "outputs/call_trace.tsv",
    "analysis/errors.tsv",
    "analysis/statistics.json",
    "analysis/checkpoints.json",
    "analysis/alignment_endpoint.json",
    "analysis/avp_errors_9panel.png",
    "analysis/avp_estimate_truth.png",
    "analysis/filter_states_15.png",
    "analysis/covariance_15_log.png",
    "analysis/bias_estimates.png",
]
FIXED_CONTINUOUS_TRUTH_FILES = [
    "truth_imu.tsv",
    "truth_avp.tsv",
    "truth_gnss.tsv",
    "truth_master.tsv",
    "metadata.json",
]
NAVIGATION_INTERFACE_FILES = [
    "README.md",
    "resolved_case.json",
    "config_snapshot.yaml",
    "driver.conf",
    "manifest.json",
    "run.log",
    "phase_transitions.json",
    "input_mapping.json",
    "call_audit.json",
    "outputs/navigation.tsv",
    "outputs/call_trace.tsv",
    "analysis/alignment_endpoint.json",
    "analysis/navigation_errors.tsv",
    "analysis/internal_compensation.json",
    "analysis/alignment_attitude_comparison.png",
    "analysis/attitude_errors.png",
    "analysis/velocity_errors.png",
    "analysis/position_errors.png",
    "analysis/avp_errors_9panel.png",
]
TRANSFER_RANDOM = {
    "inertial_errors": {"use_inertial": True},
    "random_delay": {"use_inertial": True, "random_delay": True},
    "fixed_35ms_delay": {"use_inertial": True, "fixed_delay": True},
    "dynamic_flexure": {"use_inertial": True, "flexure": True},
    "random_delay_dynamic_flexure": {"use_inertial": True, "random_delay": True, "flexure": True},
}
RUN_FILES = [
    "driver.conf",
    "config_snapshot.yaml",
    "manifest.json",
    "run.log",
    "outputs/navigation.tsv",
    "errors.tsv",
    "state_diagnostics.json",
]
INPUT_FILES = [
    f"{kind}_{sensor}.tsv"
    for kind, sensors in (
        ("truth", ("imu", "avp", "gnss", "master")),
        ("input", ("imu", "gnss", "master")),
    )
    for sensor in sensors
]


def conditions(cfg: dict[str, Any], count: int) -> list[dict[str, Any]]:
    result = []
    alignment = float(cfg["transfer_alignment"]["duration_s"])
    end = alignment + float(cfg["ballistic"]["duration_s"])

    def add(path, phase, mode, options, switch=None, maneuver="accel_decel_wing_rock"):
        random = mode == "random"
        trials = count if random else 1
        result.append(
            {
                "path": path,
                "phase": phase,
                "mode": mode,
                "options": options,
                "switch_s": switch,
                "maneuver": maneuver,
                "count": trials,
                "seeds": [cfg["study"]["base_seed"] + i for i in range(trials)],
                "checkpoints": (
                    [alignment]
                    if phase == "transfer"
                    else [alignment + switch, end]
                    if switch is not None
                    else [end]
                ),
            }
        )

    for maneuver in cfg["transfer_alignment"]["maneuvers"]:
        add(
            f"observability/{maneuver}",
            "transfer",
            "zero",
            {"use_inertial": False},
            maneuver=maneuver,
        )
    for name in ("zero", "fixed"):
        add(
            f"transfer_alignment/{name}",
            "transfer",
            name,
            {"use_inertial": name == "fixed", "fixed_delay": name == "fixed"},
        )
    for name, options in TRANSFER_RANDOM.items():
        add(f"transfer_alignment/{name}", "transfer", "random", options)
    add("navigation/zero_integrated", "continuous", "zero", {"use_inertial": False})
    for switch in [None, *cfg["ballistic"]["pure_sins_switches_s"]]:
        label = "fixed_integrated" if switch is None else f"fixed_switch_{switch:g}s"
        add(
            f"navigation/{label}",
            "continuous",
            "fixed",
            {"use_inertial": True, "fixed_delay": True},
            switch,
        )
    for switch in cfg["ballistic"]["pure_sins_switches_s"]:
        add(
            f"navigation/switch_{switch:g}s",
            "continuous",
            "random",
            {"use_inertial": True, "gnss_errors": True, "random_delay": True, "flexure": True},
            switch,
        )
    return result


def trial_paths(case: dict[str, Any]) -> list[str]:
    return (
        [f"{case['path']}/trial_{i + 1:02d}" for i in range(case["count"])]
        if case["mode"] == "random"
        else [case["path"]]
    )


def figure_paths(case: dict[str, Any]) -> list[str]:
    if case["path"].startswith("observability/"):
        names = ["gramian.png", "attitude_estimate_vs_truth.png", "attitude_error_convergence.png"]
    elif case["mode"] == "random":
        names = ["all_trials_9panel.png"]
        if case["phase"] == "transfer":
            names.append("mounting_estimates.png")
    else:
        names = ["all_inputs_outputs_errors.png"]
    return [f"{case['path']}/{name}" for name in names]
