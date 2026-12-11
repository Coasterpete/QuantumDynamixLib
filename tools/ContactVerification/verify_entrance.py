"""All-solutions bounds for the two archived 1 ms entrances.

Use the B1 ball and exact bilateral nullspace. Nearly dependent reduced rows
are represented with explicit force and slip errors, including all tiny tails.
Refine the linear impulse with shared axle intervals and momentum projections.
"""

import argparse
import hashlib
import json
import struct
import sys
from dataclasses import dataclass
from fractions import Fraction as Q
from itertools import chain, combinations, product as cartesian_product
from pathlib import Path
from time import perf_counter

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ContactFormulationResearch"))
from entrance import (ROOT, apply_mass, difference, display, dot, equality_echelon,
                      load_capture, mass_blocks, prove_bounds, require, sqrt_upper,
                      substitute_equalities)


POSES = ROOT / "docs/qualification/contact-verification"
BASIS_BUDGET = 495  # 12 choose 8, before excluding structurally dependent sets
LONGITUDINAL_SWEEPS = 2


def transpose(rows):
    return list(zip(*rows, strict=True))


def matvec(rows, vector):
    return [dot(row, vector) for row in rows]


def add(a, b):
    return [x + y for x, y in zip(a, b, strict=True)]


def scale(a, factor):
    return [factor * x for x in a]


def product(left, right):
    columns = transpose(right)
    require(len(left[0]) == len(right), "Matrix product dimensions differ")
    nonzero = [[(i, value) for i, value in enumerate(row) if value] for row in left]
    return [[sum(value * col[i] for i, value in row if col[i]) for col in columns] for row in nonzero]


def axes(width):
    return [[Q(i == j) for i in range(width)] for j in range(width)]


def inverse(matrix):
    """Small exact solve, with all right-hand sides carried through elimination."""
    size = len(matrix)
    augmented = [[*row, *unit] for row, unit in zip(matrix, axes(size), strict=True)]
    for col in range(size):
        pivot = max(range(col, size), key=lambda index: abs(augmented[index][col]))
        require(augmented[pivot][col] != 0, "The comparison basis is dependent")
        augmented[col], augmented[pivot] = augmented[pivot], augmented[col]
        augmented[col] = scale(augmented[col], 1 / augmented[col][col])
        for row in range(size):
            if row != col and augmented[row][col]:
                augmented[row] = difference(augmented[row], scale(augmented[col], augmented[row][col]))
    return [row[size:] for row in augmented]


def gram(rows, metric):
    return product(product(rows, metric), transpose(rows))


def norm(row, metric):
    return sqrt_upper(dot(row, matvec(metric, row)))


def independent_indices(rows):
    _, pivots = equality_echelon(transpose(rows), [0] * len(rows[0]), len(rows))
    return pivots


def bilateral_lift(rows, width):
    # Chassis 0 translation, both chassis rotations and one spin per wheel.
    free = list(range(6)) + list(range(9, 12)) + list(range(15, width, 6))
    order = [i for i in range(width) if i not in free] + free
    reordered = [[row[i] for i in order] for row in rows]
    echelon, pivots = equality_echelon(reordered, [0] * len(rows), width)
    require(pivots == list(range(width - len(free))), "Unexpected bilateral coordinates")
    columns = []
    for unit in axes(len(free)):
        reordered_column = substitute_equalities(echelon, pivots, [0] * len(pivots) + unit)
        column = [Q(0)] * width
        for i, value in zip(order, reordered_column, strict=True):
            column[i] = value
        require(not any(matvec(rows, column)), "Bilateral nullspace residual")
        columns.append(column)
    return free, transpose(columns)


def running_coordinates(wheel_ids):
    """Integer coordinates for the straight entrance normal combinations."""
    normals, lateral = [], []
    for wheel_id in wheel_ids:
        car_id, axle_id, side_id, role = wheel_id.split("/")
        car = int(car_id.removeprefix("car-"))
        axle = int(axle_id.removeprefix("axle-"))
        side = int(side_id.removeprefix("side-"))
        require(car in (0, 1) and axle in (-1, 1) and side in (-1, 1) and role == "running",
                "Unexpected running wheel layout")
        # v_z + y*omega_x - x*omega_y relative to each car datum.
        # Car 1 heave follows the common pin at axle-coordinate +2 / -2.
        normals.append(list(map(Q, [1, side, axle, 0, 0] if car == 0
                               else [1, 0, 2, side, axle + 2])))
        lateral.append(2 * car + (axle == 1))
    require(len(set(map(tuple, normals))) == 8, "Expected all eight running rows")
    return normals, lateral


def equation_digest(capture):
    values = chain.from_iterable([body["LinearDiagonal"], *chain.from_iterable(body["Angular"])]
                                 for body in capture["MassBlocks"])
    data = struct.pack("<ddi", capture["Step"], capture["Friction"], capture["Equalities"])
    entries = chain(values, capture["Free"], capture["Lower"],
                    chain.from_iterable(capture["Rows"]), chain.from_iterable(capture["Tangents"]))
    data += b"".join(struct.pack("<d", value) for value in entries)
    return hashlib.sha256(data).hexdigest()


def load_pose(name, capture):
    pose = json.loads((POSES / f"{name}-pose.json").read_text())
    require(pose["EquationSha256"] == equation_digest(capture), "Pose equation hash differs from archive")
    require(len(pose["Bodies"]) == len(capture["MassBlocks"]), "Pose body count differs from archive")
    require([(a["WheelId"], a["PatchId"]) for a in pose["Contacts"]] ==
            [(a["WheelId"], a["PatchId"]) for a in capture["Contacts"]],
            "Pose contact ordering differs from archive")
    return pose


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def body_rotation(quaternion):
    w, x, y, z = map(Q, quaternion)
    require(w*w + x*x + y*y + z*z == 1, "Expected exactly unit entrance orientations")
    return [[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
            [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
            [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]


def vector_radius(values):
    return sqrt_upper(dot(values, values))


def observable_rows(pose, blocks, free, lift, normals, tangents, impulse_cap, mu, running):
    """Momentum observables and error to the geometric contact angular impulse."""
    width = len(lift)
    linear = [[Q(i % 6 == axis) for i in range(width)] for axis in range(3)]
    require(product([[row[i] for i in free] for row in linear], transpose(lift)) == linear,
            "Original bilateral equations do not cancel under common translation")

    angular, moment_errors = [], []
    datum = list(map(Q, pose["WorldMomentDatum"]))
    for axis in axes(3):
        twist = []
        for body in pose["Bodies"]:
            relative = difference(list(map(Q, body["Position"])), datum)
            twist.extend(cross(axis, relative))
            twist.extend(matvec(transpose(body_rotation(body["OrientationWxyz"])), axis))
        # Use an exactly bilateral-admissible virtual rotation. Its difference
        # from the geometric contact wrench is bounded on the original rows.
        adjusted = matvec(lift, [twist[i] for i in free])
        angular.append(adjusted)
        errors = []
        for i, contact in enumerate(pose["Contacts"]):
            index = contact["BodyIndex"]
            require(0 <= index < width // 6, "Invalid contact body index")
            arm = difference(list(map(Q, contact["WheelPoint"])), datum)
            row_errors = []
            for row in (normals[i], tangents[2*i], tangents[2*i+1]):
                require(not any(row[:6*index] + row[6*index+6:]), "Contact row body differs from pose")
                force = row[6*index:6*index+3]
                row_errors.append(dot(axis, cross(arm, force)) - dot(row, adjusted))
            if i in running:
                errors.append(abs(row_errors[0]) + mu * vector_radius(row_errors[1:]))
        moment_errors.append(max(errors) * impulse_cap)
    return [apply_mass(blocks, row) for row in linear + angular], moment_errors


def box_norm_upper(center, radii, quadratic):
    """Bound the norm of a box mapped by columns with the given Gram matrix."""
    shifts = matvec(quadratic, center)
    squared = dot(center, shifts)
    squared += 2 * sum(radius * abs(shift) for radius, shift in zip(radii, shifts, strict=True))
    squared += dot(radii, matvec([list(map(abs, row)) for row in quadratic], radii))
    return sqrt_upper(squared)


def check_publication(roundoff, radii):
    # The rational SDK path checks twice the radius and separately one quarter
    # of the tolerance for the rounded output. Also check twice the rounded radius.
    groups = ("linear_velocity", "angular_velocity", "linear_impulse")
    tolerances = list(map(Q, (1e-8, 1e-10, 1e-10)))
    return {name: 2 * radii[i] <= limit and 2 * (radii[i] + roundoff[i]) <= limit
            and roundoff[i] <= limit / 4
            for i, (name, limit) in enumerate(zip(groups, tolerances, strict=True))}


def range_norms(rows, dual):
    """Bound each XYZ map's operator norm using its exact 3 by 3 dual Gram."""
    result = []
    for i in range(0, len(rows), 3):
        quadratic = gram(rows[i:i+3], dual)
        result.append(sqrt_upper(max(sum(map(abs, row)) for row in quadratic)))
    return result


@dataclass(frozen=True)
class Interval:
    low: Q
    high: Q

    def __add__(self, other):
        return Interval(self.low + other.low, self.high + other.high)

    def __sub__(self, other):
        return Interval(self.low - other.high, self.high - other.low)

    def __rmul__(self, factor):
        ends = (factor * self.low, factor * self.high)
        return Interval(min(ends), max(ends))

    def hull(self, other):
        return Interval(min(self.low, other.low), max(self.high, other.high))

    def intersect(self, other):
        low, high = max(self.low, other.low), min(self.high, other.high)
        require(low <= high, "All-solutions intervals disagree")
        return Interval(low, high)

    def maximum(self, other):
        return Interval(max(self.low, other.low), max(self.high, other.high))

    @property
    def magnitude(self):
        return max(abs(self.low), abs(self.high))


def centered(value, radius):
    return Interval(value - radius, value + radius)


def interval_dot(row, intervals):
    return sum((a * w for a, w in zip(row, intervals, strict=True) if a), Interval(0, 0))


def running_row_errors(normal_tails, tangent_tails, test_directions):
    """Keep each contact's original normal and both tangent error projections together."""
    n = product(test_directions, transpose(normal_tails))
    t = product(test_directions, transpose(tangent_tails))
    return [list(zip(normal, tangent[::2], tangent[1::2], strict=True))
            for normal, tangent in zip(n, t, strict=True)]


def scalar_force_error(row_errors, impulse_cap, mu):
    return impulse_cap * max(abs(n) + mu * vector_radius([s, l])
                             for n, s, l in row_errors)


def comparison_coordinates(parameters):
    """Reconstruct the comparison coordinates from shared axle and slip variables."""
    axle0, axle3, axle1, roll0, roll1, lateral0, lateral3, lateral1, *spin = parameters
    axle2 = axle1 - (axle0 - axle3) / 3
    lateral2 = lateral1 + (lateral3 - lateral0 - Q(19, 10) * (roll0 - roll1)) / 3
    return [(axle0 + axle1) / 2, roll0, (axle1 - axle0) / 2, roll1, (axle3 - axle2) / 2,
            lateral0, lateral1, lateral2, *spin]


def axle_intervals(momentum, n_coefficients, lateral_rows, lateral, normal_targets,
                   normal_tails, n_errors, tangent_slips, t_errors, dual, mass_radius, mu):
    """Use every original slack and component slip to constrain shared axle coordinates."""
    pairs = [[i for i, group in enumerate(lateral) if group == g] for g in range(4)]
    require([[n_coefficients[i][:5] for i in pair] for pair in pairs] ==
            [[[1, -1, -1, 0, 0], [1, 1, -1, 0, 0]],
             [[1, -1, 1, 0, 0], [1, 1, 1, 0, 0]],
             [[1, 0, 2, -1, 1], [1, 0, 2, 1, 1]],
             [[1, 0, 2, -1, 3], [1, 0, 2, 1, 3]]], "Unexpected normal axle coordinates")
    require(lateral_rows[3] == [0, Q(19, 10), 0, Q(-19, 10), 0, 1, -3, 3] + [0]*8,
            "Unexpected lateral relation")
    total, roll_load0, pitch0, roll_load1, pitch1 = momentum[:5]
    lateral0_plus_3, lateral1_minus_3x3, lateral2_plus_3x3 = momentum[5:8]
    # Here P_g is the sum of the two actual normal impulses on axle g.
    load3 = Interval(max(0, (Q(3)*pitch1 - total - pitch0).low / 6), pitch1.high / 3)
    load0 = Q(1, 2) * (total - pitch0 + pitch1) - load3
    inner_load = Q(1, 2) * (total + pitch0 - pitch1)
    lateral_force3 = (mu * inner_load.high + (lateral1_minus_3x3 - lateral2_plus_3x3).magnitude) / 6
    lateral_force0 = lateral0_plus_3.magnitude + lateral_force3
    require(inner_load.low > 0 and min(load0.low, load3.low) > 0, "Required axle loads are not positive")
    require(roll_load0.magnitude + Q(19, 10)*lateral_force3 < load0.low
            and roll_load1.magnitude + Q(19, 10)*lateral_force3 < load3.low,
            "Could not prove positive load on both sides of each car")

    targets = [centered(target, mass_radius * error)
               for target, error in zip(normal_targets, n_errors, strict=True)]
    roll_thresholds = [centered((normal_targets[right] - normal_targets[left]) / 2,
                                mass_radius * norm(difference(normal_tails[right], normal_tails[left]), dual) / 2)
                       for left, right in pairs]
    rolls = [roll_thresholds[0].hull(roll_thresholds[1]), roll_thresholds[2].hull(roll_thresholds[3])]
    # All normals are feasible. On each loaded axle, at least one original normal slack is zero.
    minimum = [(targets[left] + rolls[g//2]).maximum(targets[right] - rolls[g//2])
               for g, (left, right) in enumerate(pairs)]
    axle0, axle3 = minimum[0], minimum[3]
    axle1_minus_2 = Q(1, 3) * (axle0 - axle3)
    # At least one inner axle is loaded, and articulation fixes their relative displacement.
    axle1 = minimum[1].maximum(minimum[2] + axle1_minus_2)

    zero_slips = [centered(-slip, mass_radius * error)
                  for slip, error in zip(tangent_slips, t_errors, strict=True)]
    lateral_zeros = [zero_slips[2*left].hull(zero_slips[2*right]) for left, right in pairs]
    long_forces = [interval.magnitude for interval in momentum[8:]]
    long_on_axle = [sum(long_forces[i] for i in pair) for pair in pairs]
    # Outside its zero band an axle has aligned lateral slip signs. Each disk
    # saturates under nonzero slip, giving |f_g| >= mu P_g - sum |t_long|.
    require(lateral_force0 < mu*load0.low - long_on_axle[0]
            and lateral_force3 < mu*load3.low - long_on_axle[3],
            "Outer axle lateral slip signs are inconclusive")
    require((lateral1_minus_3x3 + lateral2_plus_3x3).magnitude <
            mu*inner_load.low - long_on_axle[1] - long_on_axle[2],
            "Inner axle lateral slip signs are inconclusive")
    lateral0, lateral3 = lateral_zeros[0], lateral_zeros[3]
    lateral2_minus_1 = Q(1, 3) * (lateral3 - lateral0 - Q(19, 10)*(rolls[0] - rolls[1]))
    # Above/below this hull both inner axles would slide laterally in the
    # same direction, contradicting the bound on their summed lateral force.
    lateral1 = lateral_zeros[1].hull(lateral_zeros[2] - lateral2_minus_1)
    return [axle0, axle3, axle1, *rolls, lateral0, lateral3, lateral1], zero_slips[1::2]


def bound_longitudinal(parameters, zero_slips, model_gram, gram_inverse, coordinate_map,
                       momentum_center, force_errors, mass_radius):
    intervals = [centered(0, mass_radius * sqrt_upper(model_gram[i][i])) for i in range(8, 16)]
    coefficients = product(gram_inverse[8:], coordinate_map)
    for _ in range(LONGITUDINAL_SWEEPS):
        previous = parameters + intervals
        tightened = []
        for j, row in enumerate(coefficients):
            index = 8 + j
            diagonal = row[index]
            require(diagonal > 0, "Nonpositive longitudinal momentum coefficient")
            offset = centered(momentum_center[index], force_errors[index])
            offset += interval_dot(row[:index] + row[index+1:], previous[:index] + previous[index+1:])
            # t_long and the actual slip have opposite signs or a zero.
            # The shared coordinate lies between the zero-force and zero-slip intervals.
            zero_force = (-1 / diagonal) * offset
            tightened.append(intervals[j].intersect(zero_force.hull(zero_slips[j])))
        intervals = tightened
    return intervals


def refine_linear_impulse(mass_radius, cap, mu, dual, lift_model, model, model_gram, gram_inverse,
                          n_coefficients, lateral_rows, lateral, n_tails, t_tails, n_errors, t_errors,
                          normal_targets, tangent_slips, center_momentum, observations, observed_lift, center):
    momentum_center = matvec(lift_model, center_momentum)
    force_errors = [scalar_force_error(row, cap, mu)
                    for row in running_row_errors(n_tails, t_tails, lift_model)]
    momentum = [centered(value, error + mass_radius * sqrt_upper(gram_inverse[i][i]))
                for i, (value, error) in enumerate(zip(momentum_center, force_errors, strict=True))]
    parameters, zero_slips = axle_intervals(momentum, n_coefficients, lateral_rows, lateral, normal_targets,
                                           n_tails, n_errors, tangent_slips, t_errors, dual, mass_radius, mu)
    coordinate_map = transpose([comparison_coordinates(unit) for unit in axes(16)])
    parameters += bound_longitudinal(parameters, zero_slips, model_gram, gram_inverse, coordinate_map,
                                     momentum_center, force_errors, mass_radius)
    observable_map = product(observed_lift, coordinate_map)

    # Outside the comparison span, exact momentum reduces the observable
    # to its fixed center defect and the shared original contact-row tails.
    remainder = [difference(row, span) for row, span in zip(
        observations, product(observed_lift, model), strict=True)]
    directions = product(remainder, dual)
    require(not any(chain.from_iterable(product(model, transpose(directions)))),
            "The observable remainder is not orthogonal to the comparison rows")
    original_tail_projections = running_row_errors(n_tails, t_tails, directions)
    tail_axes = [scalar_force_error(row, cap, mu) for row in original_tail_projections]
    tails_by_contact = list(map(transpose, transpose(original_tail_projections)))
    tail_radius = cap * max(vector_radius(normal) + mu * vector_radius(lateral_tail + long_tail)
                            for normal, lateral_tail, long_tail in tails_by_contact)
    full_center = difference(center, matvec(directions, center_momentum))
    midpoint = [(bound.low + bound.high) / 2 for bound in parameters]
    half_width = [(bound.high - bound.low) / 2 for bound in parameters]
    refined_center = add(full_center, matvec(observable_map, midpoint))
    axis_radii = [dot(list(map(abs, row)), half_width) + error
                  for row, error in zip(observable_map, tail_axes, strict=True)]
    # One parameter box drives all axes. Bound the mapped vector using
    # its Gram matrix and the coupled disk error, as well as the component box.
    joint_radius = box_norm_upper([0]*16, half_width, gram(transpose(observable_map), axes(3))) + tail_radius
    radius = min(joint_radius, vector_radius(axis_radii))
    rounded_center = [float(value) for value in refined_center]
    rounding_shift = difference(refined_center, list(map(Q, rounded_center)))
    roundoff = vector_radius(rounding_shift)
    # The interval SDK path sums the rounded component errors. Separately,
    # directly enclose the L1 norm on the same shared coordinates and disks.
    rounded_component_sum = sum(axis_radii) + sum(map(abs, rounding_shift))
    columns = transpose(observable_map)
    rounded_l1 = Q(0)
    for signs in cartesian_product((-1, 1), repeat=3):
        projected_tails = [tuple(dot(signs, row) for row in contact) for contact in tails_by_contact]
        support = dot(list(map(abs, matvec(columns, signs))), half_width)
        support += scalar_force_error(projected_tails, cap, mu) + dot(signs, rounding_shift)
        rounded_l1 = max(rounded_l1, support)
    limit = Q(1e-10)
    return {
        "center_N_s": refined_center,
        "binary64_center_N_s": rounded_center,
        "axis_radii_N_s": axis_radii,
        "coupled_radius_N_s": joint_radius,
        "radius_N_s": radius,
        "rounding_N_s": roundoff,
        "twice_rounded_radius_N_s": 2 * (radius + roundoff),
        "rounded_component_sum_N_s": rounded_component_sum,
        "rounded_l1_radius_N_s": rounded_l1,
        "passes_publication_bound": (2 * (radius + roundoff) <= limit and roundoff <= limit / 4
                                     and rounded_component_sum <= limit),
        "longitudinal_sweeps": LONGITUDINAL_SWEEPS,
    }


def verify(capture, pose, budget=BASIS_BUDGET):
    require(0 <= budget <= BASIS_BUDGET, "Basis budget outside the frozen limit")
    require(capture["Step"] == 0.001 and len(capture["Free"]) == 156 and capture["Equalities"] == 123
            and len(capture["Contacts"]) == 24, "Expected a preserved 1 ms entrance")
    b1 = prove_bounds(capture, include_proof_data=True)
    center, preliminary, impulse_cap = (b1[key] for key in
        ("center", "mass_metric_radius", "sum_normal_impulse_upper_N_s"))
    mu = Q(capture["Friction"])
    eq = capture["Equalities"]
    rows = [list(map(Q, row)) for row in capture["Rows"]]
    tangents = [list(map(Q, row)) for row in capture["Tangents"]]
    originals = rows[eq:]
    running = [i for i, slack in enumerate(b1["original_slack_lower"]) if slack <= 0]
    require(running == [i for i, contact in enumerate(capture["Contacts"])
                        if contact["WheelId"].endswith("/running")],
            "The strict B1 lower bounds must exclude each original guide and upstop")

    blocks = mass_blocks(capture)
    free, lift = bilateral_lift(rows[:eq], len(center))
    momentum_columns = [apply_mass(blocks, column) for column in transpose(lift)]
    metric = product(transpose(lift), transpose(momentum_columns))
    dual = inverse(metric)
    require(product(metric, dual) == axes(len(free)), "Reduced inverse residual")
    n_original = product([originals[i] for i in running], lift)
    t_original = product([tangents[2*i+k] for i in running for k in range(2)], lift)

    nc, lateral = running_coordinates([capture["Contacts"][i]["WheelId"] for i in running])
    t_groups = [lateral[i] if k == 0 else 4+i for i in range(8) for k in range(2)]
    # Extrapolate the four lateral rows to the pin. At rail height the
    # difference is (pin height - rail height) times the two cars' roll
    # difference. Each roll is a left/right normal difference over 1.2 m.
    roll_difference = difference(difference(nc[1], nc[0]), difference(nc[5], nc[4]))
    lateral_relation = scale(roll_difference, Q(19, 20)) + list(map(Q, [1, -3, 3]))
    basis_units = axes(16)
    lateral_rows = basis_units[5:8] + [lateral_relation + [Q(0)] * 8]
    tangent_rows = lateral_rows + basis_units[8:]
    n_coefficients = [row + [Q(0)] * 11 for row in nc]
    structure = n_coefficients + [tangent_rows[j] for j in t_groups]
    # Fit only the comparison rows. Exact tail norms below account for
    # every coefficient difference from the original reduced equations.
    structure_t = transpose(structure)
    model = product(product(inverse(gram(structure_t, axes(len(structure)))), structure_t),
                    n_original + t_original)
    n_model = product(n_coefficients, model)
    t_model = product(tangent_rows, model)
    model_gram = gram(model, dual)
    gram_inverse = inverse(model_gram)
    condition_upper = sqrt_upper(len(model) * sum(
        model_gram[i][i] * gram_inverse[i][i] for i in range(len(model))))
    # Columns of the mass-minimum right inverse, represented as rows.
    lift_model = product(gram_inverse, product(model, dual))
    require(product(model, transpose(lift_model)) == basis_units, "Comparison right inverse residual")

    n_tails = [difference(a, b) for a, b in zip(n_original, n_model, strict=True)]
    t_tails = [difference(a, t_model[j]) for a, j in zip(t_original, t_groups, strict=True)]
    n_errors = [norm(row, dual) for row in n_tails]
    t_errors = [norm(row, dual) for row in t_tails]
    force_tail = impulse_cap * max(n_errors[i] + mu * vector_radius(t_errors[2*i:2*i+2])
                                   for i in range(8))

    original_change = difference(center, list(map(Q, capture["Free"])))
    exact_momentum = apply_mass(blocks, original_change)
    p0 = [Q(capture["NumericRowImpulses"][eq+i]) for i in running]
    reduced_momentum = matvec(transpose(lift), exact_momentum)
    residual = difference(reduced_momentum, matvec(transpose(n_model), p0))
    force_error = force_tail + norm(residual, dual)
    normal_targets = [Q(capture["Lower"][eq+i]) - dot(originals[i], center) for i in running]
    tangent_slips = [dot(tangents[2*i+k], center) for i in running for k in range(2)]
    tangent_radii = [max(abs(slip) + error * preliminary
                         for slip, error, group in zip(tangent_slips, t_errors, t_groups, strict=True)
                         if group == j) for j in range(12)]

    moment_functions, moment_errors = observable_rows(pose, blocks, free, lift, originals, tangents,
                                                       impulse_cap, mu, running)
    observations = lift + product(moment_functions, lift)
    observed_lift = product(observations, transpose(lift_model))
    dual_norms = range_norms(observations, dual)
    certified = [preliminary * a for a in dual_norms]
    basis_radii = [Q(0)] * len(dual_norms)
    mass_bound, dependent, tested = Q(0), 0, 0
    comparisons = [row[:8] for row in n_coefficients + lateral_rows]
    normal_intervals = [(min(0, target-error*preliminary), max(0, target+error*preliminary))
                        for target, error in zip(normal_targets, n_errors, strict=True)]
    intervals = normal_intervals + [(-radius, radius) for radius in tangent_radii]
    for subset in combinations(range(12), 8):
        if tested == budget:
            break
        tested += 1
        selected = [comparisons[i] for i in subset]
        if len(independent_indices(selected)) < 8:
            dependent += 1
            continue
        # Include all eight independent longitudinal spin coordinates.
        coordinate_inverse = [row + [Q(0)] * 8 for row in inverse(selected)] + basis_units[8:]
        chosen = [intervals[i] for i in subset] + intervals[12:]
        midpoint = [(lo+hi)/2 for lo, hi in chosen]
        half_width = [(hi-lo)/2 for lo, hi in chosen]
        q0_gram = gram(transpose(coordinate_inverse), gram_inverse)
        q0_radius = box_norm_upper(midpoint, half_width, q0_gram)
        # The correction q lies in the ball centered at q0/2 with radius
        # ||q0||/2. The motion x lies in a second ball centered at q/2.
        ball = 3*q0_radius/4 + force_error
        mass_bound = max(mass_bound, q0_radius + force_error)
        image = product(observed_lift, coordinate_inverse)
        axis_centers = matvec(image, midpoint)
        axis_radii = [abs(offset) + dot(list(map(abs, coeffs)), half_width)
                      for offset, coeffs in zip(axis_centers, image, strict=True)]
        for i, dual_norm in enumerate(dual_norms):
            radius = vector_radius(axis_radii[3*i:3*i+3]) / 4 + ball * dual_norm
            basis_radii[i] = max(basis_radii[i], radius)

    complete = tested == BASIS_BUDGET
    require(not complete or tested > dependent, "No independent comparison basis")
    radii = [min(a, b) for a, b in zip(certified, basis_radii, strict=True)] if complete else certified
    linear = max(radii[:-2:2])
    angular = max(radii[1:-2:2])
    impulse = radii[-2]
    moment = radii[-1] + vector_radius(moment_errors)
    impulse_centers = matvec(moment_functions, original_change)
    def roundoff(values):
        return vector_radius([abs(value-Q(float(value))) for value in values])
    rounding = [max(roundoff(center[i:i+3]) for i in range(start, len(center), 6)) for start in (0, 3)]
    rounding += [roundoff(impulse_centers[:3]), roundoff(impulse_centers[3:])]
    bounds = [linear, angular, impulse, moment]
    mass_radius = min(preliminary, mass_bound) if complete else preliminary
    refined = None
    if complete:
        start = perf_counter()
        refined = refine_linear_impulse(mass_radius, impulse_cap, mu, dual, lift_model, model, model_gram,
                                        gram_inverse, n_coefficients, lateral_rows, lateral, n_tails, t_tails,
                                        n_errors, t_errors, normal_targets, tangent_slips, reduced_momentum,
                                        observations[-6:-3], observed_lift[-6:-3], impulse_centers[:3])
        refined["wall_seconds"] = perf_counter() - start
    baseline_checks = check_publication(rounding, bounds)
    checks = baseline_checks.copy()
    if refined is not None:
        checks["linear_impulse"] = refined["passes_publication_bound"]
    original_residual = b1["original_momentum_residual"]
    body_residuals = [[vector_radius(original_residual[i:i+3]), vector_radius(original_residual[i+3:i+6])]
                      for i in range(0, len(center), 6)]
    return {
        "status": "complete" if complete else "work_exhausted",
        "tested_bases": tested, "dependent_bases": dependent, "independent_bases": tested - dependent,
        "unit_row_mass_scaled_condition_upper": condition_upper,
        "b1_mass_radius": preliminary, "mass_radius": mass_radius,
        "strict_margin_m_per_s": b1["strict_margin_m_per_s"],
        "normal_impulse_cap_N_s": impulse_cap,
        "min_guide_upstop_slack_m_per_s": b1["min_guide_upstop_slack_m_per_s"],
        "max_normal_row_tail_dual_norm": max(n_errors), "max_tangent_row_tail_dual_norm": max(t_errors),
        "nominal_momentum_defect_dual_norm": norm(residual, dual), "contact_force_tail_dual_norm": force_tail,
        "b1_center_momentum_residual_dual_norm": b1["center_momentum_residual_dual_norm"],
        "original_center_max_body_linear_momentum_residual_N_s": max(row[0] for row in body_residuals),
        "original_center_max_body_angular_momentum_residual_N_m_s": max(row[1] for row in body_residuals),
        "original_center_body_momentum_residuals_linear_N_s_angular_N_m_s": body_residuals,
        "linear_impulse_center_N_s": impulse_centers[:3],
        "angular_impulse_center_N_m_s": impulse_centers[3:],
        "angular_wrench_mapping_error_N_m_s": vector_radius(moment_errors),
        "angular_datum_m": pose["WorldMomentDatum"],
        "radii": bounds, "rounding": rounding,
        "twice_rounded_radii": [2 * (a + b) for a, b in zip(bounds, rounding, strict=True)],
        "b2_threshold_checks": baseline_checks,
        "research_threshold_checks": checks,
        "linear_impulse_refinement": refined,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--basis-budget", type=int, default=BASIS_BUDGET)
    args = parser.parse_args()
    for name in ("symmetric", "eccentric"):
        start = perf_counter()
        capture = load_capture(name)
        result = verify(capture, load_pose(name, capture), args.basis_budget)
        print(name, flush=True)
        for key, value in result.items():
            if isinstance(value, dict):
                value = {label: display(item) for label, item in value.items()}
            print(f"  {key}: {display(value)}")
        print(f"  wall_seconds: {perf_counter() - start:.3f}", flush=True)


if __name__ == "__main__":
    main()
