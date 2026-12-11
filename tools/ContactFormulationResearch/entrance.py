"""Verify sufficient bounds for the two frozen Beta entrance systems.

The proof uses exact ratios of the saved binary64 inputs. NumPy is needed
only for the optional, separate singular-value diagnostic.
"""

import argparse
import hashlib
import json
from fractions import Fraction
from math import isqrt
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
CAPTURES = ROOT / "artifacts/beta-gates/entrance-final"
MANIFEST = ROOT / "docs/qualification/beta-checkpoint/retained.sha256"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def load_capture(name):
    path = CAPTURES / f"{name}.json"
    relative = path.relative_to(ROOT).as_posix()
    expected = {key: digest for digest, key in
                (line.split(maxsplit=1) for line in MANIFEST.read_text().splitlines())}
    data = path.read_bytes()
    require(hashlib.sha256(data).hexdigest() == expected[relative],
            f"Capture differs from preserved evidence: {relative}")
    # Preserve the binary64 zero sign for bitwise replay of the input rows.
    return json.loads(data, parse_int=lambda token: -0.0 if token == "-0" else int(token))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def difference(a, b):
    return [x - y for x, y in zip(a, b, strict=True)]


def sqrt_upper(value):
    """Enclose a nonnegative rational square root from above on a dyadic grid."""
    value = Fraction(value)
    require(value >= 0, "Square root requires a nonnegative input")
    scale = 1 << 128
    lattice_floor = isqrt(value.numerator * scale**2 // value.denominator)
    upper = Fraction(lattice_floor, scale)
    if upper**2 < value:
        upper += Fraction(1, scale)
    return upper


def enforce_equalities(rows, targets, seed):
    """Solve for exact pivot coordinates while retaining the seed's free coordinates."""
    echelon, pivots = equality_echelon(rows, targets, len(seed))
    center = substitute_equalities(echelon, pivots, seed)
    require([dot(row, center) for row in rows] == targets,
            "The exact corrected center fails a bilateral equation")
    return center, len(pivots)


def equality_echelon(rows, targets, width):
    echelon = [{i: x for i, x in enumerate([*row, rhs]) if x}
               for row, rhs in zip(rows, targets, strict=True)]
    pivots = []
    for col in range(width):
        first = len(pivots)
        best = max(range(first, len(echelon)),
                   key=lambda i: abs(echelon[i].get(col, 0)), default=None)
        if best is None or not echelon[best].get(col):
            continue
        echelon[first], echelon[best] = echelon[best], echelon[first]
        pivot = echelon[first]
        pivots.append(col)
        for row in echelon[first + 1:]:
            if col not in row:
                continue
            ratio = row.pop(col) / pivot[col]
            for i, x in pivot.items():
                if i != col:
                    result = row.get(i, 0) - ratio * x
                    if result:
                        row[i] = result
                    else:
                        row.pop(i, None)

    return echelon, pivots


def substitute_equalities(echelon, pivots, seed):
    width = len(seed)
    center = list(seed)
    for col, row in reversed(list(zip(pivots, echelon[:len(pivots)], strict=True))):
        center[col] = (row.get(width, 0) - sum(
            x * center[i] for i, x in row.items() if col < i < width)) / row[col]
    return center


def mass_blocks(capture):
    blocks = []
    for body in capture["MassBlocks"]:
        mass = Fraction(body["LinearDiagonal"])
        blocks.extend([
            [[mass, 0, 0], [0, mass, 0], [0, 0, mass]],
            [[Fraction(x) for x in row] for row in body["Angular"]],
        ])
    return blocks


def lower_eigenvalue(block):
    require(all(block[i][j] == block[j][i] for i in range(3) for j in range(3)),
            "The proof requires a symmetric mass metric")
    lower = min(row[i] - sum(abs(row[j]) for j in range(3) if i != j)
                for i, row in enumerate(block))
    require(lower > 0, "The mass block has no positive Gershgorin lower bound")
    return lower


def apply_mass(blocks, velocity):
    return [dot(row, velocity[3 * i:3 * i + 3])
            for i, block in enumerate(blocks) for row in block]


def cone_deficits(normals, tangents, targets, velocity, mu):
    slacks = [dot(row, velocity) - rhs
              for row, rhs in zip(normals, targets, strict=True)]
    speeds = [dot(row, velocity) for row in tangents]
    slip = [sqrt_upper(x**2 + y**2)
            for x, y in zip(speeds[::2], speeds[1::2], strict=True)]
    return slacks, [mu * s - g for s, g in zip(slip, slacks, strict=True)]


def prove_bounds(capture, *, include_proof_data=False):
    free = list(map(Fraction, capture["Free"]))
    mu = Fraction(capture["Friction"])
    require(mu >= 0, "Friction must be nonnegative")
    eq = capture["Equalities"]
    rows = [list(map(Fraction, row)) for row in capture["Rows"]]
    tangents = [list(map(Fraction, row)) for row in capture["Tangents"]]
    lower = list(map(Fraction, capture["Lower"]))
    multipliers = list(map(Fraction, capture["NumericRowImpulses"]))
    blocks = mass_blocks(capture)
    weights = [lower_eigenvalue(block) for block in blocks]
    seed = list(map(Fraction, capture["NumericVelocity"]))
    center, rank = enforce_equalities(rows[:eq], lower[:eq], seed)
    require(rank == eq, "The frozen bilateral rows must have full row rank")
    axes = [[int(i % 6 == axis) for i in range(len(free))] for axis in range(3)]
    require(all(dot(row, axis) == 0 for row in rows[:eq] for axis in axes),
            "A bilateral row fails exact cancellation under common translation")

    strict = [value + translation * Fraction(1, 128)
              for value, translation in zip(center, axes[2], strict=True)]
    _, strict_deficits = cone_deficits(rows[eq:], tangents, lower[eq:], strict, mu)
    margin = -max(strict_deficits)
    require(margin > 0, "The strict comparison velocity does not certify existence")
    offset = difference(strict, free)
    impulse_bound = dot(offset, apply_mass(blocks, offset)) / (4 * margin)

    center_mass_change = apply_mass(blocks, difference(center, free))
    require(all(p >= 0 for p in multipliers[eq:]), "Center has a negative normal impulse")
    residual = difference(center_mass_change, [dot(col, multipliers) for col in zip(*rows)])
    residual_norm = sqrt_upper(sum(
        dot(residual[3 * i:3 * i + 3], residual[3 * i:3 * i + 3]) / weight
        for i, weight in enumerate(weights)))
    slacks, deficits = cone_deficits(rows[eq:], tangents, lower[eq:], center, mu)
    constant = max(0, max(deficits)) * impulse_bound + dot(multipliers[eq:], slacks)
    # Discard a negative constant for a safe upper bound without relying on cancellation.
    mass_radius = (residual_norm + sqrt_upper(residual_norm**2 + 4 * max(0, constant))) / 2
    linear_radius = mass_radius * sqrt_upper(1 / min(weights[::2]))
    angular_radius = mass_radius * sqrt_upper(1 / min(weights[1::2]))

    # A strictly positive slack throughout this ball excludes a contact from every solution.
    min_slacks = []
    for row, slack in zip(rows[eq:], slacks, strict=True):
        dual_norm = sqrt_upper(sum(dot(row[3 * i:3 * i + 3], row[3 * i:3 * i + 3]) / w
                                   for i, w in enumerate(weights)))
        min_slacks.append(slack - mass_radius * dual_norm)

    center_impulse = [dot(axis, center_mass_change) for axis in axes]
    total_mass = sum(block[0][0] for block in blocks[::2])
    running = [rows[eq + i] for i, contact in enumerate(capture["Contacts"])
               if contact["WheelId"].endswith("/running")]
    combined = rows[:eq] + running
    _, combined_rank = enforce_equalities(combined, [0] * len(combined), [0] * len(free))
    proof = {
        "bilateral_rank": rank,
        "exact_reduced_running_rank": combined_rank - rank,
        "center_max_coordinate_correction": max(map(abs, difference(center, seed))),
        "strict_margin_m_per_s": margin,
        "sum_normal_impulse_upper_N_s": impulse_bound,
        "center_max_cone_deficit_m_per_s": max(deficits),
        "center_momentum_residual_dual_norm": residual_norm,
        "mass_metric_radius": mass_radius,
        "max_body_linear_velocity_radius_m_per_s": linear_radius,
        "max_body_angular_velocity_radius_rad_per_s": angular_radius,
        "resultant_linear_center_N_s": center_impulse,
        "resultant_linear_radius_N_s": mass_radius * sqrt_upper(total_mass),
        "min_guide_upstop_slack_m_per_s": min(
            (slack for slack, contact in zip(min_slacks, capture["Contacts"], strict=True)
             if not contact["WheelId"].endswith("/running")), default=None),
    }
    if include_proof_data:
        proof.update(center=center, original_slack_lower=min_slacks, original_momentum_residual=residual)
    return proof


def spectrum(capture):
    import numpy as np

    blocks = mass_blocks(capture)
    n = 3 * len(blocks)
    mass = np.zeros((n, n))
    for i, block in enumerate(blocks):
        mass[3 * i:3 * i + 3, 3 * i:3 * i + 3] = np.asarray(block, dtype=float)
    scaled = np.linalg.solve(np.linalg.cholesky(mass), np.asarray(capture["Rows"]).T).T
    eq = capture["Equalities"]
    _, joints, right = np.linalg.svd(scaled[:eq], full_matrices=True)
    running = [eq + i for i, contact in enumerate(capture["Contacts"])
               if contact["WheelId"].endswith("/running")]
    normals = np.linalg.svd(scaled[running] @ right[eq:].T, compute_uv=False)
    return joints[0] / joints[-1], normals.tolist()


def display(value):
    if isinstance(value, list):
        return [display(item) for item in value]
    # Decimal display is for reading only; checks use the exact rational bounds.
    return float(value) if isinstance(value, Fraction) else value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spectrum", action="store_true", help="also show the NumPy SVD")
    args = parser.parse_args()
    for name in ("symmetric", "eccentric"):
        capture = load_capture(name)
        print(name)
        for key, value in prove_bounds(capture).items():
            print(f"  {key}: {display(value)}")
        if args.spectrum:
            condition, singular_values = spectrum(capture)
            print(f"  bilateral_condition_2: {condition}")
            print(f"  reduced_running_singular_values: {singular_values}")


if __name__ == "__main__":
    main()
