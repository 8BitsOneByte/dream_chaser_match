"""Pure local image-to-PWM geometry. No devices, model updates, or hidden clipping.

The Jacobian has image x/y as rows and PWM7/PWM8 as columns (pixels/us).
Errors are target minus observed image position. Commands are absolute PWM values.
"""
from itertools import product
import math

import numpy as np


def _finite_array(value, shape, name):
    try:
        array = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must contain finite numbers') from exc
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f'{name} must be finite and have shape {shape}')
    return array


def _finite_scalar(value, name, allow_zero=False):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(f'{name} must be a finite number')
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be a finite number') from exc
    if not math.isfinite(result) or (result < 0 if allow_zero else result <= 0):
        raise ValueError(f'Invalid {name}')
    return result


class ImageServo:
    """Bounded local correction; the caller must validate every new observation.

    None means the error norm is within tolerance. ValueError rejects invalid
    inputs or a limit violation. RuntimeError means integer PWM cannot produce
    a useful local correction without exceeding the configured step limits.
    """
    def __init__(self, jacobian, bounds=((500, 2500), (500, 2500)),
                 max_pwm_step=10, max_pixel_step=5, tolerance_px=3):
        self.jacobian = _finite_array(jacobian, (2, 2), 'jacobian').copy()
        singular = np.linalg.svd(self.jacobian, compute_uv=False)
        numerical_floor = 10 * np.finfo(float).eps * max(1., singular[0])
        if singular[-1] <= numerical_floor or singular[0] / singular[-1] >= 30:
            raise ValueError('Jacobian is degenerate or has condition number >= 30')
        self.bounds = _finite_array(bounds, (2, 2), 'bounds').copy()
        if (not np.equal(self.bounds, np.rint(self.bounds)).all() or
                np.any(self.bounds[:, 0] >= self.bounds[:, 1])):
            raise ValueError('Each PWM bound must be an increasing integer pair')
        self.max_pwm_step = _finite_scalar(max_pwm_step, 'max_pwm_step')
        if not self.max_pwm_step.is_integer():
            raise ValueError('max_pwm_step must be an integer')
        self.max_pwm_step = int(self.max_pwm_step)
        self.max_pixel_step = _finite_scalar(max_pixel_step, 'max_pixel_step')
        self.tolerance_px = _finite_scalar(tolerance_px, 'tolerance_px', allow_zero=True)

    def command(self, current_pwm, error_px):
        current = _finite_array(current_pwm, (2,), 'current_pwm')
        error = _finite_array(error_px, (2,), 'error_px')
        if not np.equal(current, np.rint(current)).all():
            raise ValueError('current_pwm must contain integers')
        if np.any(current < self.bounds[:, 0]) or np.any(current > self.bounds[:, 1]):
            raise ValueError('Current PWM is outside bounds')
        magnitude = math.hypot(*error)
        if not math.isfinite(magnitude):
            raise ValueError('Image error magnitude overflow')
        if magnitude <= self.tolerance_px:
            return None
        desired_pixels = error * min(1., self.max_pixel_step / magnitude)
        step = np.linalg.solve(self.jacobian, desired_pixels)
        if not np.isfinite(step).all():
            raise ValueError('PWM correction overflow')
        step *= min(1., self.max_pwm_step / float(np.max(np.abs(step))))
        proposed = current + step
        # Do not silently clamp an outward correction to the mechanical envelope.
        if np.any(proposed < self.bounds[:, 0]) or np.any(proposed > self.bounds[:, 1]):
            raise ValueError('Requested correction crosses PWM bounds')
        desired_pixels = self.jacobian @ step
        nearest = np.rint(step)
        # Quantization can exceed the pixel cap or stall at zero. Search a small
        # local integer neighbourhood; never invent a continuous sub-us command.
        axes = [sorted({int(math.floor(v)), int(math.ceil(v)),
                        int(round(v)) - 1, int(round(v)), int(round(v)) + 1, 0})
                for v in step]
        candidates = []
        boundary_rejected = False
        for pair in product(*axes):
            delta = np.asarray(pair, dtype=float)
            if not np.any(delta) or np.any(np.abs(delta) > self.max_pwm_step):
                continue
            pixels = self.jacobian @ delta
            if math.hypot(*pixels) > self.max_pixel_step + 1e-12:
                continue
            residual = math.hypot(*(error - pixels))
            if residual >= magnitude - 1e-12:
                continue
            target = current + delta
            if np.any(target < self.bounds[:, 0]) or np.any(target > self.bounds[:, 1]):
                boundary_rejected = True
                continue
            # Prefer fidelity to the bounded correction, then actual progress.
            score = (math.hypot(*(pixels - desired_pixels)), residual,
                     math.hypot(*(delta - nearest)), abs(pair[0]) + abs(pair[1]))
            candidates.append((score, pair))
        if not candidates:
            if boundary_rejected:
                raise ValueError('Integer correction crosses PWM bounds')
            raise RuntimeError('Integer PWM correction stalls within the configured step limits')
        _, chosen = min(candidates)
        target = tuple(int(current[i]) + chosen[i] for i in range(2))
        return target


def sample_path(path_px, spacing_px=5):
    """Subdivide each original segment; retain every vertex, including corners.

    Adjacent samples are at most spacing_px apart. No chord may bypass a bend.
    Input/output coordinates remain in the caller's image coordinate system.
    """
    spacing = _finite_scalar(spacing_px, 'spacing_px')
    try:
        path = np.asarray(path_px, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError('path_px must be finite Nx2 coordinates') from exc
    if path.size == 0:
        if path.shape not in ((0,), (0, 2)):
            raise ValueError('path_px must be Nx2 coordinates')
        return np.empty((0, 2), dtype=float)
    if path.ndim != 2 or path.shape[1] != 2 or not np.isfinite(path).all():
        raise ValueError('path_px must be finite Nx2 coordinates')
    samples = [path[0].copy()]
    for start, end in zip(path[:-1], path[1:]):
        length = math.hypot(*(end - start))
        if not math.isfinite(length):
            raise ValueError('Path segment length overflow')
        divisions = max(1, math.ceil(length / spacing))
        for index in range(1, divisions):
            samples.append(start + (end - start) * (index / divisions))
        samples.append(end.copy())
    return np.asarray(samples, dtype=float)


def waypoint_passed(path, index, center, tolerance_px=5, max_ahead_px=15):
    """Recognize a locally passed waypoint without searching distant route parts.

    Only forward segments within max_ahead_px of arc length are inspected.
    A turn of 45 degrees or more ends that search; such a current corner cannot
    itself be skipped. The final waypoint always requires normal convergence.
    """
    points = np.asarray(path, dtype=float)
    if points.ndim != 2 or points.shape[1:] != (2,) or len(points) < 2 or not np.isfinite(points).all():
        raise ValueError('path must be finite Nx2 coordinates with at least two points')
    if isinstance(index, (bool, np.bool_)) or not isinstance(index, (int, np.integer)) or not 0 <= index < len(points):
        raise ValueError('Invalid waypoint index')
    position = _finite_array(center, (2,), 'center')
    tolerance = _finite_scalar(tolerance_px, 'tolerance_px', allow_zero=True)
    ahead = _finite_scalar(max_ahead_px, 'max_ahead_px')
    if index == 0 or index == len(points) - 1:
        return False
    incoming = points[index] - points[index - 1]
    length = math.hypot(*incoming)
    if length <= 1e-12:
        return False
    direction = incoming / length
    offset = position - points[index]
    if math.hypot(*offset) > ahead or float(offset @ direction) <= 0:
        return False
    remaining = ahead
    previous_direction = direction
    for start, end in zip(points[index:-1], points[index + 1:]):
        segment = end - start
        length = math.hypot(*segment)
        if length <= 1e-12:
            continue
        unit = segment / length
        # Retain meaningful corners, even when later segments pass nearby.
        if min(float(unit @ previous_direction), float(unit @ direction)) <= math.sqrt(.5):
            break
        travel = min(length, remaining)
        along = float((position - start) @ unit)
        # Do not clamp a point beyond a turn onto the preceding segment's end.
        if 0 <= along < travel:
            nearest = start + along * unit
            if math.hypot(*(position - nearest)) <= tolerance:
                return True
        remaining -= travel
        if remaining <= 1e-12:
            break
        previous_direction = unit
    return False
