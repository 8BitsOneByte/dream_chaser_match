"""Calibration checks and future initialization plan. No actuator I/O."""
import math


def startup_plan(config):
    if config.get('calibrated') is not True:
        return dict(state='WAIT_CALIBRATION', executable=False,
                    reason='front_pose_not_calibrated')
    values = [config.get('horizontal_front_us'), config.get('vertical_front_us')]
    if any(type(value) is not int or not 1000 <= value <= 2000 for value in values):
        raise ValueError('Calibrated front PWM must be integers within 1000..2000 limits')
    settle = config.get('settle_seconds')
    if type(settle) not in (int, float) or not math.isfinite(settle) or settle <= 0:
        raise ValueError('Measured settle_seconds must be positive')
    return dict(state='WAIT_CONTROL_IMPLEMENTATION', executable=False,
                horizontal_front_us=values[0], vertical_front_us=values[1],
                settle_seconds=settle,
                sequence=['WAIT_START', 'VERIFY_STM32_MODE', 'MOVE_TO_CALIBRATED_FRONT',
                          'WAIT_SETTLE', 'ACQUIRE_RELIABLE_LASER', 'READY'])
