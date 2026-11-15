"""Reference-subtracted spot estimator. Pixel coordinates, never physical footprint."""
from dataclasses import dataclass, asdict
import cv2
import numpy as np


@dataclass
class LaserSettings:
    threshold: float = 25
    min_area: int = 3
    max_area: int = 2500
    max_changed_fraction: float = .08
    max_saturated_fraction: float = .35
    max_center_disagreement_px: float = 2.0


class LaserDetector:
    def __init__(self, settings=None):
        self.settings = settings or LaserSettings()

    def detect(self, frame, reference=None, roi=None):
        def invalid(reason, **extra):
            return dict(valid=False, reason=reason, center_px=None, **extra)
        if reference is None:
            return invalid('reference_required')
        if frame.shape != reference.shape or frame.ndim != 3 or frame.shape[2] != 3:
            return invalid('reference_shape_mismatch')
        region = np.ones(frame.shape[:2], bool) if roi is None else roi > 0
        if region.shape != frame.shape[:2] or not region.any():
            return invalid('invalid_roi')
        cfg = self.settings
        delta = frame.astype(np.float32) - reference.astype(np.float32)
        # Compensate small global illumination offsets, not geometric movement.
        offset = np.median(delta[region], axis=0)
        if np.max(np.abs(offset)) > 30:
            return invalid('exposure_changed')
        delta -= offset
        change = np.max(np.abs(delta), axis=2)
        if np.mean(change[region] > cfg.threshold) > cfg.max_changed_fraction:
            return invalid('scene_changed')
        # Positive channel change includes a white clipped core and coloured halo.
        signal = np.maximum(delta.max(axis=2), 0)
        mask = ((signal >= cfg.threshold) & region).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        candidates = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= cfg.min_area]
        if not candidates:
            return invalid('spot_missing')
        if len(candidates) != 1:
            return invalid('ambiguous_spots', candidate_count=len(candidates))
        component = labels == candidates[0]
        area = int(component.sum())
        if area > cfg.max_area:
            return invalid('spot_too_large', area_px=area)
        # Reject truncation by image edge OR by an ROI border.
        interior = cv2.erode(region.astype(np.uint8), np.ones((3, 3), np.uint8),
                             borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
        if np.any(component & ~interior):
            return invalid('spot_clipped_by_roi')
        saturated = frame.max(axis=2) >= 250
        saturation = float(np.mean(saturated[component]))
        yy, xx = np.indices(signal.shape)
        def center(weights):
            total = weights.sum()
            return np.array([(weights * xx).sum(), (weights * yy).sum()]) / total
        weights = signal * component
        full = center(weights)
        halo_weights = weights * ~saturated
        if halo_weights.sum() == 0:
            return invalid('fully_saturated', saturated_fraction=saturation)
        halo = center(halo_weights)
        high = center(weights * (signal >= max(cfg.threshold, float(signal[component].max()) * .6)))
        disagreement = float(max(np.linalg.norm(halo-full), np.linalg.norm(high-full)))
        reason = 'ok'
        if saturation > cfg.max_saturated_fraction:
            reason = 'overexposed'
        elif disagreement > cfg.max_center_disagreement_px:
            reason = 'unstable_center'
        return dict(valid=reason == 'ok', reason=reason,
                    center_px=halo.tolist() if reason == 'ok' else None,
                    diagnostic_center_px=halo.tolist(), area_px=area,
                    saturated_fraction=saturation, center_disagreement_px=disagreement,
                    method='reference_difference_unsaturated_centroid')


def center_clearance(center_px, corridor_mask):
    """Centre to nearest non-corridor pixel; NOT clearance of the laser footprint."""
    x, y = np.rint(center_px).astype(int)
    h, w = corridor_mask.shape
    if not (0 <= x < w and 0 <= y < h) or not corridor_mask[y, x]:
        return 0.0
    padded = np.pad((corridor_mask > 0).astype(np.uint8), 1)
    distance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return float(distance[y+1, x+1])
