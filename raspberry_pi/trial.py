"""Explicit, bounded easy-maze image-servo trial; never starts at boot."""
import argparse
import json
from pathlib import Path
import signal
import time
import cv2
import numpy as np
from .main import load_config
from .camera_model import CameraModel
from .electrical import ElectricalLink
from .vision.fixed_maze import recognize, plan
from .image_servo import ImageServo, sample_path, waypoint_passed
from .laser_tracker import RedLaserTracker


class Trial:
    def __init__(self, config, output):
        self.cfg, _ = load_config(config)
        self.model = CameraModel.from_config(self.cfg)
        self.output = Path(output).resolve()
        runtime = Path(__file__).resolve().parents[1]
        if self.output == runtime or runtime in self.output.parents:
            raise ValueError('Trial logs must stay outside runtime')
        self.output.mkdir(parents=True, exist_ok=True)
        self.log = (self.output/'events.jsonl').open('w')
        self.cap = None
        self.link = None
        self.tracker = RedLaserTracker()
        self.previous = None
        self.frame = None
        self.reference_frame = None
        self.roi = None
        self.anchor_gray = None
        self.anchors = None
        self.moves = 0
        self.started = time.monotonic()

    def emit(self, event, **data):
        row = dict(event=event, time=time.time(), **data)
        text = json.dumps(row, ensure_ascii=False)
        print(text, flush=True)
        self.log.write(text+'\n'); self.log.flush()

    def poll(self):
        if time.monotonic()-self.started > 600:
            raise TimeoutError('Trial time budget exceeded')
        lines = self.link.poll() if self.link else []
        if any(line == 'MODE,MANUAL' for line in lines):
            raise RuntimeError('Operator selected manual mode')
        return lines

    def read(self):
        self.poll()
        ok, raw = self.cap.read()
        if not ok:raise RuntimeError('Camera read failed')
        frame = self.model.prepare(raw)
        self.frame = frame
        self.poll()
        return frame

    def scene_guard(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        contours,_=cv2.findContours((self.roi>0).astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        if not contours:raise RuntimeError('Scene board ROI missing')
        board_hull=cv2.convexHull(max(contours,key=cv2.contourArea)).astype(np.float32)
        try:
            result=self._scene_guard_lk(gray,board_hull)
        except (RuntimeError,cv2.error) as error:
            # Repeated maze edges can give consistent-looking but wrong LK
            # matches. A dense, brightness-normalized independent registration
            # can recover the static board when sparse-match quality is poor.
            result=self._scene_guard_ecc(gray,board_hull)
            result['fallback_reason']=str(error)
        # This check is outside the fallback: a valid model showing motion must
        # stop immediately, rather than search for a second model that passes.
        if result['max_board_motion_px']>5:
            raise RuntimeError('Camera/maze moved; trial halted')
        return result

    def _scene_guard_lk(self, gray, board_hull):
        if self.anchors is None or len(self.anchors)<15:
            raise RuntimeError('Scene consistent anchors lost')
        next_points, status, error = cv2.calcOpticalFlowPyrLK(
            self.anchor_gray, gray, self.anchors, None)
        if next_points is None:raise RuntimeError('Scene registration failed')
        back_points, back_status, _ = cv2.calcOpticalFlowPyrLK(
            gray, self.anchor_gray, next_points, None)
        if back_points is None:raise RuntimeError('Scene reverse registration failed')
        forward_backward = np.linalg.norm((back_points-self.anchors).reshape(-1,2),axis=1)
        good = ((status.ravel()==1)&(back_status.ravel()==1)&(error.ravel()<18)
                &np.isfinite(next_points.reshape(-1,2)).all(axis=1)&(forward_backward<1))
        if good.sum()<15:raise RuntimeError('Scene consistent anchors lost')
        source=self.anchors[good].reshape(-1,2)
        destination=next_points[good].reshape(-1,2)
        transform,inliers=cv2.estimateAffinePartial2D(
            source,destination,method=cv2.RANSAC,ransacReprojThreshold=2.0,
            maxIters=2000,confidence=.99)
        if transform is None or inliers is None or not np.isfinite(transform).all():
            raise RuntimeError('Scene robust registration failed')
        inliers=inliers.ravel().astype(bool)
        if inliers.sum()<15 or inliers.mean()<.6:
            raise RuntimeError('Scene registration lacks consensus')
        trusted=source[inliers]
        board_area=cv2.contourArea(board_hull)
        span=np.ptp(trusted,axis=0)/np.maximum(np.ptp(board_hull.reshape(-1,2),axis=0),1)
        coverage=cv2.contourArea(cv2.convexHull(trusted))/max(board_area,1)
        if coverage<.25 or np.min(span)<.5:
            raise RuntimeError('Scene anchors cover too little of board')
        predicted=cv2.transform(source.reshape(-1,1,2),transform).reshape(-1,2)
        residual=np.linalg.norm(predicted-destination,axis=1)
        if np.median(residual[inliers])>1:
            raise RuntimeError('Scene registration residual too large')
        mapped=cv2.transform(board_hull,transform)
        motion=np.linalg.norm((mapped-board_hull).reshape(-1,2),axis=1)
        return dict(method='lk',inliers=int(inliers.sum()),coverage=float(coverage),
                    max_board_motion_px=float(np.max(motion)))

    def _scene_guard_ecc(self, gray, board_hull):
        x,y,w,h=cv2.boundingRect(board_hull)
        x0,y0=max(0,x-16),max(0,y-16)
        x1,y1=min(gray.shape[1],x+w+16),min(gray.shape[0],y+h+16)
        reference=self.anchor_gray[y0:y1,x0:x1]
        current=gray[y0:y1,x0:x1]
        mask=(self.roi[y0:y1,x0:x1]>0).astype(np.uint8)*255
        # Remove the laser in BOTH images and its bloom. Unchanged white roads
        # stay usable. This mask only removes evidence; it never fills a wall.
        changed=(np.abs(reference.astype(np.float32)-current.astype(np.float32))>45)
        changed &= (reference>=220)|(current>=220)
        changed=cv2.dilate(changed.astype(np.uint8),
                           cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(31,31)))
        mask[changed>0]=0
        mask=cv2.erode(mask,np.ones((7,7),np.uint8))
        board_pixels=np.count_nonzero(self.roi[y0:y1,x0:x1])
        coverage=np.count_nonzero(mask)/max(board_pixels,1)
        if coverage<.45:raise RuntimeError('Scene ECC has insufficient unchanged board')
        # Bound dense registration work on the Pi; the result is converted
        # back to original camera pixels before the unchanged 5px motion gate.
        scale=min(1.,480/max(reference.shape))
        size=(max(1,round(reference.shape[1]*scale)),max(1,round(reference.shape[0]*scale)))
        scale_xy=np.array([size[0]/reference.shape[1],size[1]/reference.shape[0]],np.float32)
        reference=cv2.resize(reference,size,interpolation=cv2.INTER_AREA)
        current=cv2.resize(current,size,interpolation=cv2.INTER_AREA)
        mask=cv2.resize(mask,size,interpolation=cv2.INTER_NEAREST)
        valid=mask>0
        yy,xx=np.nonzero(valid)
        if len(xx)<1000 or min(np.ptp(xx)/max(size[0],1),np.ptp(yy)/max(size[1],1))<.5:
            raise RuntimeError('Scene ECC evidence covers too little of board')
        if min(np.std(reference[valid]),np.std(current[valid]))<15:
            raise RuntimeError('Scene ECC texture lost')
        warp=np.eye(2,3,dtype=np.float32)
        try:
            score,warp=cv2.findTransformECC(reference,current,warp,cv2.MOTION_AFFINE,
                (cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,40,1e-5),mask,5)
        except cv2.error as error:
            raise RuntimeError('Scene ECC registration failed') from error
        if not np.isfinite(warp).all() or not np.isfinite(score) or score<.97:
            raise RuntimeError('Scene ECC correlation too low')
        aligned=cv2.warpAffine(current,warp,size,flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP)
        aligned_mask=cv2.warpAffine(mask,warp,size,flags=cv2.INTER_NEAREST|cv2.WARP_INVERSE_MAP)
        valid &= aligned_mask>0
        if np.count_nonzero(valid)<.8*np.count_nonzero(mask):
            raise RuntimeError('Scene ECC overlap too small')
        # Recheck normalized correlation after the final warp on the common
        # unchanged region, rather than relying only on optimizer convergence.
        a=reference[valid].astype(np.float32);b=aligned[valid].astype(np.float32)
        a-=a.mean();b-=b.mean()
        correlation=float(np.dot(a,b)/max(float(np.linalg.norm(a)*np.linalg.norm(b)),1e-6))
        if correlation<.97:raise RuntimeError('Scene ECC aligned correlation too low')
        local=(board_hull-np.array([x0,y0],np.float32))*scale_xy
        mapped=cv2.transform(local,warp)
        motion=np.linalg.norm(((mapped-local)/scale_xy).reshape(-1,2),axis=1)
        return dict(method='ecc',ecc_correlation=float(score),aligned_correlation=correlation,
                    coverage=float(coverage),max_board_motion_px=float(np.max(motion)))

    def locate(self, jump=30):
        points=[]
        last=None
        # Discard queued frames from before the completed servo ramp.
        self.read();self.read()
        for _ in range(30):
            frame=self.read();self.scene_guard(frame)
            result=self.tracker.locate(frame,self.roi,previous=self.previous,max_jump_px=jump,
                                       reference=self.reference_frame)
            last=result
            if result['valid']:
                point=np.asarray(result['center_px'],float)
                points.append(point)
                points=points[-5:]
                center=np.median(points,axis=0)
                if len(points)==5 and np.max(np.linalg.norm(points-center,axis=1))<=1.5:
                    self.previous=center
                    self.last_observed=time.monotonic()
                    cv2.imwrite(str(self.output/'latest.png'),self.frame)
                    return center
            else:points=[]
        self.emit('LASER_REJECTED',detail=last)
        raise RuntimeError('Laser not stably identified; holding current PWM')

    def move(self, target, phase):
        target=tuple(int(v) for v in target)
        if target==self.pwm:return
        if max(abs(target[i]-self.pwm[i]) for i in (0,1))>20:
            raise RuntimeError('Trial step exceeds 20us')
        if self.moves>=700:raise RuntimeError('Trial move budget exceeded')
        old=self.pwm
        # request() may read OK G and asynchronous PWM reports in one batch.
        self.link.events.clear()
        self.link.target(*target)
        pending=list(self.link.events)
        reports={};deadline=time.monotonic()+2
        while time.monotonic()<deadline and (reports.get(7),reports.get(8))!=target:
            for line in pending+self.poll():
                if line=='MODE,MANUAL':raise RuntimeError('Operator selected manual mode')
                if line.startswith('PWM_SET,'):
                    _,ch,value=line.split(',');reports[int(ch)]=int(value)
            pending=[]
            time.sleep(.005)
        if (reports.get(7),reports.get(8))!=target:
            raise TimeoutError('Target PWM not confirmed')
        self.pwm=target;self.moves+=1
        self.emit('MOVE',phase=phase,pwm=list(target),previous_pwm=list(old),move=self.moves)

    def prepare(self):
        self.cap=cv2.VideoCapture(self.cfg['camera'],cv2.CAP_V4L2)
        if not self.cap.isOpened():raise RuntimeError('Camera unavailable')
        self.cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(3,self.cfg['width']);self.cap.set(4,self.cfg['height'])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
        # Let capture/exposure settle before the independent stability samples.
        for _ in range(8):self.read()
        candidates=[];samples=[]
        for index in range(5):
            frame=self.read();samples.append(frame)
            easy=[d for d in recognize(frame) if d['difficulty']=='easy']
            cv2.imwrite(str(self.output/f'prepare_{index:02d}.png'),frame)
            self.emit('MAZE_SAMPLE',sample=index,candidates=easy)
            # User explicitly selected the left-hand simple maze for this trial.
            if easy:candidates.append(min(easy,key=lambda d:np.mean(np.array(d['corners'])[:,0])))
        if len(candidates)<4:raise RuntimeError('Easy maze not stable in four frames')
        corners=np.array([d['corners'] for d in candidates],float)
        median=np.median(corners,axis=0)
        if np.max(np.linalg.norm(corners-median,axis=2))>8:raise RuntimeError('Maze corners unstable')
        detection=dict(candidates[-1],corners=median.tolist())
        route=plan(samples[-1],detection)
        path=np.asarray(route['path_px'],float)
        self.roi=np.zeros(self.frame.shape[:2],np.uint8)
        cv2.fillConvexPoly(self.roi,np.rint(median).astype(np.int32),255)
        self.anchor_gray=cv2.cvtColor(self.frame,cv2.COLOR_BGR2GRAY)
        # The laser remains on in this reference; only NEW bright regions
        # support tracking after it moves onto coloured/white printed areas.
        self.reference_frame=self.frame.copy()
        cv2.imwrite(str(self.output/'reference.png'),self.reference_frame)
        self.anchors=cv2.goodFeaturesToTrack(self.anchor_gray,80,.03,12,mask=self.roi)
        if self.anchors is None or len(self.anchors)<20:raise RuntimeError('Too few scene anchors')
        self.path=sample_path(path,spacing_px=5)
        (self.output/'route.json').write_text(json.dumps(dict(detection=detection,route=route),indent=2))
        self.emit('ROUTE_READY',start=path[0].tolist(),goal=path[-1].tolist(),waypoints=len(self.path))
        initial=self.locate()
        self.emit('LASER_READY',center=initial.tolist())
        # All camera/route/laser checks happen before opening the motion channel.
        self.link=ElectricalLink(self.cfg['heartbeat']['device']);self.link.verify()
        state=self.link.request('STATUS','STATE,').split(',')
        self.pwm=tuple(map(int,state[4:6]))
        expected=(self.cfg['startup']['horizontal_front_us'],self.cfg['startup']['vertical_front_us'])
        if self.pwm!=expected or state[6:]!=['1','1']:
            raise RuntimeError('Current PWM/output differs from confirmed initial pose')
        self.link.arm()
        self.initial_pwm=self.pwm
        return initial

    def calibrate(self):
        base_pwm=self.pwm
        base=self.locate();columns=[]
        for axis in (0,1):
            moved=base
            # Increase a measurable probe in 20us steps, observing each step.
            for amplitude in (20,40,60):
                target=list(base_pwm);target[axis]+=amplitude
                prior=moved
                self.move(target,'CALIBRATE')
                deadline=time.monotonic()+1.5
                while time.monotonic()<deadline:self.poll();time.sleep(.01)
                moved=self.locate(jump=40)
                cv2.imwrite(str(self.output/f'axis_{axis+7}_plus_{amplitude}.png'),self.frame)
                self.emit('CALIBRATION_SAMPLE',axis=axis+7,pwm_delta=amplitude,
                          baseline=base.tolist(),center=moved.tolist())
                if np.linalg.norm(moved-prior)>35:
                    raise RuntimeError('Unexpected calibration step displacement')
                if np.linalg.norm(moved-base)>=5:break
            returned=moved
            for remaining in range(amplitude-20,-1,-20):
                target=list(base_pwm);target[axis]+=remaining
                prior=returned
                self.move(target,'CALIBRATE_RETURN')
                deadline=time.monotonic()+1.5
                while time.monotonic()<deadline:self.poll();time.sleep(.01)
                returned=self.locate(jump=40)
                if np.linalg.norm(returned-prior)>35:
                    raise RuntimeError('Unexpected calibration return displacement')
                cv2.imwrite(str(self.output/f'axis_{axis+7}_return_{remaining}.png'),self.frame)
            self.emit('CALIBRATION_RETURN',axis=axis+7,center=returned.tolist())
            if np.linalg.norm(returned-base)>8:
                raise RuntimeError('Backlash/scene drift too large for first trial')
            delta=moved-(base+returned)/2
            if np.linalg.norm(delta)<5:raise RuntimeError('Axis response too small to calibrate')
            columns.append(delta/amplitude)
            self.emit('AXIS_RESPONSE',axis=axis+7,delta_px=delta.tolist(),pwm_delta=amplitude)
            base=returned
        jacobian=np.column_stack(columns)
        controller=ImageServo(jacobian,max_pwm_step=10,max_pixel_step=5,tolerance_px=5)
        if jacobian[1,1]<=0:raise RuntimeError('Vertical response contradicts confirmed PWM direction')
        (self.output/'response.json').write_text(json.dumps(dict(jacobian=jacobian.tolist(),initial_pwm=list(base_pwm),coordinate_system=self.model.coordinate_system),indent=2))
        self.emit('RESPONSE_READY',jacobian=jacobian.tolist())
        return controller

    def approach(self, controller, goal, phase):
        center=self.previous.copy() if self.previous is not None and time.monotonic()-getattr(self,"last_observed",0)<.3 else self.locate()
        stalls=0
        for _ in range(100):
            if phase=='FOLLOW' and waypoint_passed(self.path,self.waypoint,center):
                return center
            error=goal-center;distance=float(np.linalg.norm(error))
            target=controller.command(self.pwm,error)
            if target is None:return center
            self.move(target,phase)
            new=self.locate()
            displacement=float(np.linalg.norm(new-center))
            remaining=float(np.linalg.norm(goal-new))
            self.emit("OBSERVED",phase=phase,center=new.tolist(),target=goal.tolist(),error_px=remaining)
            if displacement>20:raise RuntimeError('Unexpected laser jump')
            if phase=='FOLLOW':
                if self.cross_track(new)>8:
                    raise RuntimeError('Laser outside route tracking tolerance')
                if waypoint_passed(self.path,self.waypoint,new):return new
            if remaining>distance+3:raise RuntimeError('Image error increased: response model mismatch')
            stalls=stalls+1 if remaining>=distance-.25 else 0
            if stalls>=8:raise RuntimeError('Laser motion stalled')
            center=new
        raise RuntimeError('Waypoint convergence limit')

    def cross_track(self, point):
        a=self.path[:-1];d=self.path[1:]-a
        t=np.clip(np.sum((point-a)*d,axis=1)/np.maximum(np.sum(d*d,axis=1),1e-9),0,1)
        return float(np.min(np.linalg.norm(a+t[:,None]*d-point,axis=1)))

    def run(self):
        try:
            self.prepare();controller=self.calibrate()
            follow_start=getattr(self,'follow_start',None)
            if follow_start is None:
                self.emit('APPROACH_START')
                self.approach(controller,self.path[0],'APPROACH')
                self.emit('AT_START')
                follow_start=1
            else:self.emit('FOLLOW_RESUME',waypoint=follow_start)
            for index in range(follow_start,len(self.path)):
                self.waypoint=index
                goal=self.path[index]
                center=self.approach(controller,goal,'FOLLOW')
                if index%10==0 or index==len(self.path)-1:
                    self.emit('PROGRESS',waypoint=index,total=len(self.path)-1,center=center.tolist(),cross_track=self.cross_track(center))
            self.emit('COMPLETE',pwm=list(self.pwm),moves=self.moves)
            return 0
        except Exception as exc:
            if self.frame is not None:cv2.imwrite(str(self.output/'stopped.png'),self.frame)
            self.emit('STOPPED',reason=str(exc),pwm=list(self.pwm) if hasattr(self,'pwm') else None)
            return 2
        finally:
            if self.link:self.link.close()
            if self.cap:self.cap.release()
            self.log.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(Path(__file__).resolve().parents[1]/'config/observe.json'))
    p.add_argument('--output',required=True)
    p.add_argument('--execute',action='store_true')
    args=p.parse_args()
    if not args.execute:p.error('Explicit --execute required for physical trial')
    def stop(*_):raise RuntimeError('Operator/process requested stop')
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    return Trial(args.config,args.output).run()


if __name__=='__main__':raise SystemExit(main())
