"""User-confirmed initial pose. Firmware authority is verified separately."""
import math


def startup_plan(config, firmware_limits=None):
    if config.get('calibrated') is not True:
        return dict(state='WAIT_CALIBRATION', executable=False, reason='front_pose_not_calibrated')
    values=[config.get('horizontal_front_us'),config.get('vertical_front_us')]
    if any(type(value) is not int or not 0<value<=65535 for value in values):
        raise ValueError('Initial PWM must be positive uint16 integers')
    settle=config.get('settle_seconds')
    if type(settle) not in (int,float) or not math.isfinite(settle) or settle<=0:
        raise ValueError('settle_seconds must be positive')
    # Never enlarge STM32 limits by accepting a configuration value on the Pi.
    state='WAIT_FIRMWARE_SYNC'
    if firmware_limits is not None:
        if len(firmware_limits)!=2:raise ValueError('Two axis limits required')
        for value,bounds in zip(values,firmware_limits):
            if len(bounds)!=2 or not all(type(n) is int for n in bounds) or not bounds[0]<=value<=bounds[1]:
                raise ValueError('Initial pose is outside the reported firmware limits')
        state='WAIT_CONTROL_IMPLEMENTATION'
    return dict(state=state,executable=False,horizontal_front_us=values[0],
                vertical_front_us=values[1],settle_seconds=settle,
                sequence=['WAIT_START','VERIFY_STM32_MODE_AND_LIMITS','MOVE_TO_CALIBRATED_FRONT',
                          'WAIT_SETTLE','ACQUIRE_RELIABLE_LASER','READY'])
