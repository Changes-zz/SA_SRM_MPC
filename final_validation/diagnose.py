"""Offline explanation of the saved comparisons; never reruns/tunes a solver."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from tools.verify_stage3_results import reference_loss
from risk.spectral_risk import spectral_weights
from .audit import write_json


def diagnose(output):
    output = Path(output)
    result = {}
    for scene in ("crossing", "moving_ahead"):
        case = output/"comparisons"/scene/"full"
        cfg = json.loads((case/"config_snapshot.json").read_text())
        records = json.loads((case/"records.json").read_text())
        with np.load(case/"closed_loop.npz") as stored:
            d = {key: stored[key] for key in stored}
        states, samples = d["robot_plans"][:, 1:], d["samples"]
        velocity = states[..., 3, None]*np.stack([np.cos(states[..., 2]), np.sin(states[..., 2])], axis=-1)
        loss = reference_loss(states[:, None, :, None, :2], velocity[:, None, :, None, :], samples[..., :2], samples[..., 2:], cfg["loss"])
        ordered = np.sort(loss, axis=-1)
        adaptive = np.sum(ordered*d["weights"], axis=(1, 2, 3))
        fixed = np.sum(ordered*spectral_weights(2.5, d["samples"].shape[-2]), axis=(1, 2, 3))
        delta = fixed-adaptive
        near = d["segment_gaps"].min(axis=1) <= cfg["loss"]["d_safe"]
        index = int(np.argmin(d["segment_gaps"].min(axis=1)))
        result[scene] = {
            "closest_interval_start_s": index*float(d["dt"]),
            "theta_at_closest_interval_range": [float(d["theta"][index].min()), float(d["theta"][index].max())],
            "near_interaction_definition": "executed interval surface gap <= existing loss.d_safe (0.5m)",
            "near_interaction_cycles": int(near.sum()),
            "near_interaction_theta_range": [float(d["theta"][near].min()), float(d["theta"][near].max())],
            "near_interaction_sigma_range_m": [float(d["sigma"][near].min()), float(d["sigma"][near].max())],
            "near_interaction_mean_sample_loss_std": float(np.std(loss[near], axis=-1).mean()),
            "full_plan_counterfactual_risk_abs_difference_mean": float(np.abs(delta).mean()),
            "full_plan_counterfactual_risk_abs_difference_max": float(np.abs(delta).max()),
            "near_interaction_full_plan_risk_abs_difference_mean": float(np.abs(delta[near]).mean()),
            "near_interaction_full_plan_mean_adaptive_risk": float(adaptive[near].mean()),
            "near_interaction_fixed_risk_relative_increase": float(np.sum(delta[near])/np.sum(adaptive[near])),
            "all_objectives_aggregate_weighted_risk_share": float(cfg["risk"]["weight"]*adaptive.sum()/sum(r["objective"] for r in records)),
            "near_objectives_aggregate_weighted_risk_share": float(cfg["risk"]["weight"]*adaptive[near].sum()/sum(r["objective"] for r, mask in zip(records, near) if mask)),
            "max_slack": float(d["slack"].max()),
            "max_accepted_first_step_slack": float(d["slack"][[r["accepted"] for r in records], :, 0].max()),
            "failures": [{key: r[key] for key in ("step", "status", "solver_success", "fallback_reason", "message")} for r in records if not r["accepted"]],
            "scope": "offline rescore of identical full-arm plans and identical samples; not a new closed-loop run or superiority test"}
    write_json(output/"mechanism_diagnostics.json", result)
    source = Path(__file__)
    write_json(output/"diagnostic_provenance.json", {"source": "final_validation/diagnose.py", "sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
              "inputs": "comparisons/<scene>/full/{closed_loop.npz,config_snapshot.json,records.json}"})
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    print(json.dumps(diagnose(parser.parse_args().output), ensure_ascii=False, indent=2))
