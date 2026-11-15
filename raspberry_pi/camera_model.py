"""Calibrated raw pixels -> full-size undistorted pixels; never crop implicitly."""
import json
from pathlib import Path
import cv2
import numpy as np


class CameraModel:
    def __init__(self, record):
        self.record = record
        self.size = tuple(record['image_size'])
        if len(self.size) != 2 or any(type(v) is not int or v <= 0 for v in self.size):
            raise ValueError('Invalid calibration image size')
        self.K = np.asarray(record['K'], dtype=np.float64)
        self.D = np.asarray(record['D'], dtype=np.float64).reshape(-1)
        if (self.K.shape != (3, 3) or self.D.shape != (5,) or
                not np.isfinite(self.K).all() or not np.isfinite(self.D).all() or
                min(self.K[0, 0], self.K[1, 1]) <= 0 or
                not np.allclose(self.K[2], [0, 0, 1])):
            raise ValueError('Invalid pinhole calibration')
        self.maps = None
        self.coordinate_system = 'undistorted_camera_pixels'

    @classmethod
    def from_config(cls, cfg):
        path = cfg.get('camera_calibration')
        if not path:
            return None
        model = cls(json.loads(Path(path).read_text()))
        if model.size != (cfg['width'], cfg['height']):
            raise ValueError('Capture configuration and calibration resolution differ')
        return model

    def validate_frame(self, frame):
        if frame is None or frame.ndim not in (2, 3) or frame.shape[1::-1] != self.size:
            raise ValueError(f'Expected calibrated frame size {self.size}; no automatic rescaling')

    def prepare(self, frame, mask=False):
        self.validate_frame(frame)
        if self.maps is None:
            self.maps = cv2.initUndistortRectifyMap(
                self.K, self.D, None, self.K, self.size, cv2.CV_16SC2)
        return cv2.remap(frame, *self.maps,
                         interpolation=cv2.INTER_NEAREST if mask else cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    def undistort_points(self, raw_points):
        points = np.asarray(raw_points, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.undistortPoints(points, self.K, self.D, P=self.K).reshape(-1, 2)

    def metadata(self):
        # prepare() keeps the same K and size. PnP on its output must use ZERO D.
        return dict(image_size=list(self.size), coordinate_system=self.coordinate_system,
                    K=self.K.tolist(), D=[0.0]*5, raw_D=self.D.tolist(),
                    calibration_status=self.record['status'],
                    mapping_status=self.record['mapping']['status'],
                    camera_to_gimbal_calibrated=False)
