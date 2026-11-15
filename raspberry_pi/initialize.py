"""Explicit one-shot real gimbal initialization, followed by observation only."""
import argparse
import json
from pathlib import Path
import time
import signal
import cv2
import numpy as np
from .electrical import ElectricalLink
from .main import load_config, read_image
from .planner import Planner
from .spot import ContinuousSpotDetector, SpotSettings
from .visual_feedback import feedback
from .camera_model import CameraModel


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(Path(__file__).resolve().parents[1]/'config/observe.json'))
    p.add_argument('--execute',action='store_true',help='Explicitly authorize the configured real initialization pose')
    p.add_argument('--output',required=True,help='Capture directory outside the runtime tree')
    args=p.parse_args()
    cfg,_=load_config(args.config)
    camera_model=CameraModel.from_config(cfg)
    roi=read_image(cfg.get("roi"),True)
    if roi is not None and camera_model:roi=camera_model.prepare(roi,mask=True)
    startup=cfg['startup']
    if not args.execute or not startup.get('calibrated'):p.error('Requires --execute and calibrated startup')
    target=(startup['horizontal_front_us'],startup['vertical_front_us'])
    if any(type(v) is not int or not 500<=v<=2500 for v in target):p.error('Invalid target PWM')
    output=Path(args.output).resolve()
    runtime=Path(__file__).resolve().parents[1]
    if output==runtime or runtime in output.parents:p.error('Keep captures outside runtime')
    output.mkdir(parents=True,exist_ok=True)
    records=[]
    def emit(state,**data):
        record=dict(state=state,time=time.time(),**data);records.append(record)
        print(json.dumps(record,ensure_ascii=False),flush=True)
    def interrupted(*_):raise RuntimeError('Initialization interrupted')
    signal.signal(signal.SIGTERM,interrupted);signal.signal(signal.SIGINT,interrupted)
    link=None;cap=cv2.VideoCapture(cfg['camera'],cv2.CAP_V4L2)
    try:
        if not cap.isOpened():raise RuntimeError('Camera unavailable; no movement sent')
        cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,cfg['width']);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,cfg['height'])
        cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
        ok,frame=cap.read()
        if not ok:raise RuntimeError('Camera read failed; no movement sent')
        cv2.imwrite(str(output/'before.jpg'),frame)
        if camera_model:
            camera_model.prepare(frame)
            emit('CAMERA_MODEL_READY',**camera_model.metadata())
        link=ElectricalLink(cfg['heartbeat']['device']);link.verify()
        emit('FIRMWARE_VERIFIED',heartbeat_seconds=1,timeout_seconds=3)
        link.arm();link.target(*target)
        emit('RETURNING_TO_INITIAL_POSE',horizontal=target[0],vertical=target[1])
        reports={};deadline=time.monotonic()+8
        while time.monotonic()<deadline and (reports.get(7),reports.get(8))!=target:
            for line in link.poll():
                if line.startswith('PWM_SET,'):
                    _,channel,value=line.split(',');reports[int(channel)]=int(value)
                    emit('PWM_REPORT',channel=int(channel),pwm=int(value))
            time.sleep(.01)
        if (reports.get(7),reports.get(8))!=target:raise TimeoutError('Missing target PWM reports')
        emit('INITIAL_PWM_CONFIRMED',physical_angle_verified=False)
        until=time.monotonic()+max(1,float(startup.get('settle_seconds',1)))
        while time.monotonic()<until:link.poll();time.sleep(.01)
        planner=Planner();detector=ContinuousSpotDetector(SpotSettings(**cfg.get('continuous_laser',{})))
        for index in range(12):
            link.poll()
            ok,frame=cap.read()
            if not ok:raise RuntimeError('Camera frame failed')
            cv2.imwrite(str(output/'raw_camera.jpg'),frame)
            if camera_model:frame=camera_model.prepare(frame)
            spot=detector.detect(frame,roi)
            maze=planner.update(frame);board=planner.selected_board(cfg.get('difficulty','all'))
            result=feedback(spot,board,coordinate_system=camera_model.coordinate_system if camera_model else 'original_camera_pixels')
            emit('OBSERVING',frame=index,laser=spot,maze=maze,feedback=result)
            annotated=frame.copy()
            if board is not None:
                path=np.asarray(board.get('path_px',[]),dtype=np.int32)
                if len(path)>1:
                    cv2.polylines(annotated,[path],False,(0,255,0),2)
                    cv2.circle(annotated,tuple(path[0]),10,(255,0,0),3)
            if spot.get('valid'):cv2.circle(annotated,tuple(round(x) for x in spot['center_px']),8,(0,0,255),2)
            cv2.putText(annotated,f'PWM 7={target[0]} 8={target[1]} | '+result['state'],(16,30),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,200,255),2)
            cv2.imwrite(str(output/'camera.jpg'),frame)
            cv2.imwrite(str(output/'annotated.jpg'),annotated)
            link.poll()
        emit('INITIALIZATION_OBSERVED',next_step=result['state'],automatic_tracking=False)
        return 0
    except Exception as exc:
        emit('FAULT',reason=str(exc));return 2
    finally:
        if link:link.close()
        cap.release()
        (output/'initialization.json').write_text(json.dumps(records,ensure_ascii=False,indent=2))


if __name__=='__main__':raise SystemExit(main())
