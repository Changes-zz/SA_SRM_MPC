"""Independent checks of saved Stage 3 formulas/data and prior-stage files."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.integrate import quad


def reference_loss(position, velocity, positions, velocities, parameters):
    delta = position - positions
    distance = np.sqrt(np.sum(delta*delta, axis=-1))
    direction = delta / np.maximum(distance[..., None], parameters["direction_epsilon"])
    closing = np.maximum(0, -np.sum(direction*(velocity-velocities), axis=-1))
    z = (distance-parameters["robot_radius"]-parameters["obstacle_radius"]-parameters["d_safe"])/parameters["h"]
    proximity = np.exp(-np.maximum(z, 0))/(1+np.exp(-np.abs(z)))
    return proximity*(1+parameters["kappa"]*closing**2/(closing**2+parameters["v_ref"]**2))


def verify(directory):
    root = Path(__file__).resolve().parents[1]
    cfg = json.loads((directory / "config_snapshot.json").read_text())
    summary = json.loads((directory / "summary.json").read_text())
    with np.load(directory / "risk_data.npz") as saved:
        data = {key: saved[key] for key in saved}
    assert all(np.isfinite(value).all() for value in data.values())
    tolerance = cfg["validation"]["algebra_tolerance"]
    p = cfg["loss"]
    no, n, m, state_dimension = data["obstacle_samples"].shape
    assert state_dimension == 4 and n == cfg["model"]["horizon"] and m == cfg["model"]["sample_count"]
    np.testing.assert_allclose(data["sigma"], np.sqrt(np.maximum(np.linalg.eigvalsh(data["cov_states"][..., :2, :2])[..., -1], 0)), atol=tolerance)
    a = cfg["adaptive"]
    theta = a["theta_min"]+(a["theta_max"]-a["theta_min"])*np.minimum(data["sigma"]/a["sigma_ref"], 1)
    np.testing.assert_allclose(data["theta"], theta, atol=tolerance, rtol=0)
    ranks = np.arange(1, m+1)
    expected_weights = np.empty_like(data["weights"])
    for j in range(no):
        for k in range(n):
            t = theta[j, k]
            expected_weights[j, k] = ((np.exp(t*ranks/m)-np.exp(t*(ranks-1)/m))/np.expm1(t)
                                       if t > np.finfo(float).eps else np.full(m, 1/m))
    np.testing.assert_allclose(data["weights"], expected_weights, atol=tolerance, rtol=0)
    assert np.all(data["weights"] >= 0) and np.all(np.diff(data["weights"], axis=-1) >= -tolerance)
    np.testing.assert_allclose(data["weights"].sum(axis=-1), 1, atol=tolerance, rtol=0)
    random_reference = reference_loss(np.array(cfg["experiment"]["curve_robot_position"]),
                                     np.array(cfg["experiment"]["curve_robot_velocity"]),
                                     data["range_positions"], data["range_velocities"], p)
    np.testing.assert_allclose(data["range_losses"], random_reference, atol=tolerance, rtol=0)
    loss_error, risk_error = 0., 0.
    for i, name in enumerate(cfg["experiment"]["candidates"]):
        for j in range(no):
            samples = data["obstacle_samples"][j]
            reference = reference_loss(data["candidate_positions"][i, :, None, :],
                                       data["candidate_velocities"][i, :, None, :], samples[..., :2], samples[..., 2:], p)
            loss_error = max(loss_error, float(np.max(np.abs(reference-data["candidate_losses"][i, j]))))
            risk = np.sum(np.sort(reference, axis=-1)*expected_weights[j], axis=-1)
            risk_error = max(risk_error, float(np.max(np.abs(risk-data["candidate_risks"][i, j]))))
        assert abs(data["candidate_risks"][i].sum()-summary["candidate_total_risks"][name]) <= tolerance
    assert max(loss_error, risk_error) <= tolerance
    fixture_error = 0.
    sorted_losses = np.sort(data["fixture_losses"])
    for t, weights, risk in zip(data["theta_grid"], data["fixture_weights"], data["fixture_risks"]):
        # Independently integrate phi over each bin, instead of using exp differences.
        size = len(sorted_losses)
        integrated = [quad(lambda u: t*np.exp(t*u)/np.expm1(t) if t else 1., i/size, (i+1)/size)[0] for i in range(size)]
        np.testing.assert_allclose(weights, integrated, atol=tolerance, rtol=0)
        fixture_error = max(fixture_error, abs(float(np.dot(sorted_losses, integrated))-risk))
    assert fixture_error <= tolerance and np.all(np.diff(data["fixture_risks"]) >= -tolerance)
    assert abs(data["fixture_risks"][0]-np.mean(data["fixture_losses"])) <= tolerance
    np.testing.assert_allclose(data["joint_empirical_covariance"], np.cov(data["joint_samples"].T), atol=tolerance)
    np.testing.assert_allclose(data["joint_empirical_covariance"], cfg["experiment"]["joint_covariance"], atol=cfg["validation"]["joint_covariance_atol"], rtol=0)
    for filename, expected in json.loads((directory / "provenance.json").read_text())["sources_sha256"].items():
        assert hashlib.sha256((root / filename).read_bytes()).hexdigest() == expected, filename
    preservation = directory / "prior_stage_preservation.json"
    old_count = 0
    if preservation.exists():
        manifest = json.loads(preservation.read_text())
        for filename, expected in manifest.items():
            assert hashlib.sha256((root / filename).read_bytes()).hexdigest() == expected, filename
        old_count = len(manifest)
    assert summary["passed"] and all(summary["checks"].values())
    result = {"passed": True, "independent_loss_max_error": loss_error, "independent_risk_max_error": risk_error,
              "quadrature_fixture_max_error": fixture_error, "prior_files_unchanged": old_count,
              "samples_shape": list(data["obstacle_samples"].shape)}
    (directory / "independent_verification.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    verify(parser.parse_args().directory)
