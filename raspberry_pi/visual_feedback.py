"""Image-space error observation. No conversion to PWM and no hardware writes."""
import numpy as np


def feedback(spot, board, coordinate_system='original_camera_pixels'):
    base=dict(actuators_enabled=False,control_ready=False,coordinate_system=coordinate_system)
    if board is None or not board.get('valid'):
        return dict(base,state='WAIT_ROUTE')
    if not spot.get('valid'):
        return dict(base,state='WAIT_LASER',reason=spot.get('reason'))
    points=np.asarray(board.get('path_px',[]),dtype=float)
    if points.ndim!=2 or points.shape[1]!=2 or len(points)<2 or not np.isfinite(points).all():
        return dict(base,state='INVALID_ROUTE')
    center=np.asarray(spot['center_px'],dtype=float)
    if center.shape!=(2,) or not np.isfinite(center).all():return dict(base,state='INVALID_LASER')
    # Both detectors consume the SAME frame: raw or undistorted, never mixed.
    segments=points[1:]-points[:-1]
    length2=np.sum(segments*segments,axis=1)
    t=np.clip(np.sum((center-points[:-1])*segments,axis=1)/np.maximum(length2,1e-12),0,1)
    nearest=points[:-1]+t[:,None]*segments
    distances=np.linalg.norm(nearest-center,axis=1);index=int(np.argmin(distances))
    error=points[0]-center
    return dict(base,state='WAIT_RESPONSE_CALIBRATION',difficulty=board.get('difficulty'),
                laser_px=center.tolist(),start_px=points[0].tolist(),error_to_start_px=error.tolist(),
                distance_to_start_px=float(np.linalg.norm(error)),
                nearest_path_px=nearest[index].tolist(),cross_track_px=float(distances[index]))
