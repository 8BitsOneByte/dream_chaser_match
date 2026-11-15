"""Headless observation entry. Sends supervised heartbeats; never sends movement targets."""
import argparse
import json
import math
from pathlib import Path
import signal
import time
import cv2
from .laser import LaserDetector, LaserSettings
from .initialization import startup_plan
from .spot import ContinuousSpotDetector, SpotSettings
from .visual_feedback import feedback
from .camera_model import CameraModel


def load_config(path):
    path = Path(path).resolve()
    cfg = json.loads(path.read_text())
    if cfg.get('mode') != 'observe':
        raise ValueError('Only observe mode is implemented; actuator output is unavailable')
    for key in ('width', 'height', 'fps'):
        if not isinstance(cfg[key], int) or not 0 < cfg[key] <= 8192:
            raise ValueError('Invalid ' + key)
    if cfg.get('laser_mode', 'reference_experiment') not in ('continuous_pending', 'continuous', 'reference_experiment'):
        raise ValueError('Unknown laser_mode')
    if cfg.get('difficulty','all') not in ('all','easy','medium','hard'):
        raise ValueError('Unknown difficulty')
    SpotSettings(**cfg.get('continuous_laser',{}))
    startup_plan(cfg.get('startup', {}))
    settings = LaserSettings(**cfg['laser'])
    if not all(math.isfinite(v) for v in vars(settings).values()):
        raise ValueError('Non-finite laser setting')
    if not (0 < settings.threshold < 255 and 0 < settings.min_area <= settings.max_area
            and 0 < settings.max_changed_fraction <= 1
            and 0 <= settings.max_saturated_fraction <= 1
            and settings.max_center_disagreement_px > 0):
        raise ValueError('Invalid laser thresholds')
    for key in ('reference', 'roi', 'camera_calibration'):
        if cfg.get(key):
            cfg[key] = str((path.parent / cfg[key]).resolve())
    return cfg, settings


def emit(**record):
    print(json.dumps(dict(timestamp=time.time(), **record), ensure_ascii=False), flush=True)


def read_image(path, grayscale=False):
    if not path:
        return None
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE if grayscale else cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError('Cannot read image: ' + str(path))
    return image


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', default=str(Path(__file__).resolve().parents[1] / 'config/observe.json'))
    p.add_argument('--check-config', action='store_true')
    p.add_argument('--image', help='One offline frame; does not open camera')
    p.add_argument('--reference', help='Laser OFF image, identical camera position/exposure')
    p.add_argument('--frames', type=int, default=0, help='0 = continuous')
    args = p.parse_args()
    cfg, settings = load_config(args.config)
    camera_model = CameraModel.from_config(cfg)
    if args.frames < 0:
        p.error('--frames must be >= 0')
    if args.check_config:
        emit(state='CONFIG_VALID', mode='observe', actuators_enabled=False,
             camera_model=camera_model.metadata() if camera_model else None)
        return 0
    reference = read_image(args.reference or cfg.get('reference'))
    roi = read_image(cfg.get('roi'), True)
    if camera_model:
        emit(state='CAMERA_MODEL_READY', **camera_model.metadata())
        if reference is not None:reference = camera_model.prepare(reference)
        if roi is not None:roi = camera_model.prepare(roi, mask=True)
    detector = LaserDetector(settings)
    continuous = ContinuousSpotDetector(SpotSettings(**cfg.get('continuous_laser',{})))
    planner = None
    if cfg.get('planner'):
        from .planner import Planner
        planner = Planner()
    def process(frame):
        if camera_model:frame = camera_model.prepare(frame)
        if reference is not None:
            result = detector.detect(frame, reference, roi)
            result['scope'] = 'reference_experiment_only'
        elif cfg.get('laser_mode')=='continuous':
            result=continuous.detect(frame,roi)
        else:
            result = dict(valid=False, center_px=None, reason='continuous_laser_detector_pending')
        maze=planner.update(frame) if planner else None
        board=planner.selected_board(cfg.get('difficulty','all')) if planner else None
        emit(state='OBSERVING', actuators_enabled=False, laser=result, maze=maze,
             feedback=feedback(result,board, coordinate_system=
                               camera_model.coordinate_system if camera_model else 'original_camera_pixels'))
    emit(state='INITIALIZATION_PLAN', initialization=startup_plan(cfg.get('startup', {})),
         actuators_enabled=False)
    if args.image:
        process(read_image(args.image))
        return 0
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    # Explicit stable device path: never select /dev/video10 codec nodes automatically.
    link = None
    cap = cv2.VideoCapture(cfg['camera'], cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            emit(state='FAULT', reason='camera_unavailable', device=cfg['camera'])
            return 2
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg['width'])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg['height'])
        cap.set(cv2.CAP_PROP_FPS, cfg['fps'])
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        emit(state='OBSERVING', reference_loaded=reference is not None,
             actuators_enabled=False, resolution=[cap.get(3), cap.get(4)])
        prefetched = None
        if cfg.get('heartbeat', {}).get('enabled', False):
            # Warm up acquisition before announcing a healthy running loop.
            ok, prefetched = cap.read()
            if not ok:
                raise RuntimeError('camera_warmup_failed')
            if camera_model:camera_model.prepare(prefetched)
            from .heartbeat import HeartbeatLink
            link = HeartbeatLink(cfg['heartbeat']['device'])
            link.wait_ready()
            emit(state='HEARTBEAT_READY', interval_ms=1000, stm32_timeout_ms=3000)
        count = 0
        while running and (args.frames == 0 or count < args.frames):
            if prefetched is not None:
                ok, frame, prefetched = True, prefetched, None
            else:
                ok, frame = cap.read()
            if not ok:
                emit(state='FAULT', reason='camera_read_failed')
                return 2
            process(frame)
            if link:
                link.progress()
            count += 1
        emit(state='STOPPED', actuators_enabled=False)
        return 0
    except Exception as exc:
        emit(state='FAULT', reason=str(exc))
        return 2
    finally:
        if link:
            link.close()
        cap.release()


if __name__ == '__main__':
    raise SystemExit(main())
