"""Reference-free candidate localization. Observation only, not laser identity proof."""
from dataclasses import dataclass
import time
import cv2
import numpy as np


@dataclass
class SpotSettings:
    contrast: float=25
    min_area: int=20
    max_area: int=2500
    background_kernel: int=65
    max_saturation: float=.35
    max_center_disagreement: float=2.0
    stable_frames: int=3
    max_jump_px: float=40
    max_gap_seconds: float=.5


class ContinuousSpotDetector:
    def __init__(self, settings=None):
        self.settings=settings or SpotSettings()
        s=self.settings
        if (s.background_kernel<3 or s.background_kernel%2!=1 or s.stable_frames<1
            or not 0<s.contrast<255 or not 0<s.min_area<=s.max_area
            or not 0<=s.max_saturation<=1 or s.max_gap_seconds<=0):
            raise ValueError('Invalid continuous spot settings')
        self.previous=None;self.previous_at=None;self.count=0
        self.kernel=cv2.getStructuringElement(cv2.MORPH_RECT,(s.background_kernel,s.background_kernel))

    def detect(self, frame, roi=None, now=None):
        now=time.monotonic() if now is None else now
        s=self.settings
        def reject(reason,**details):
            self.previous=None;self.previous_at=None;self.count=0
            return dict(valid=False,reason=reason,center_px=None,**details)
        if frame is None or frame.ndim!=3 or frame.shape[2]!=3:return reject('invalid_image')
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        region=np.ones(gray.shape,np.uint8) if roi is None else (roi>0).astype(np.uint8)
        if region.shape!=gray.shape or not region.any():return reject('invalid_roi')
        if np.percentile(gray[region>0],99)<25:return reject('scene_too_dark')
        # Spatial background estimate from this same frame, not a laser-off photo.
        background=cv2.morphologyEx(gray,cv2.MORPH_OPEN,self.kernel)
        contrast=cv2.subtract(gray,background).astype(np.float32)
        binary=((contrast>=s.contrast)&(region>0)).astype(np.uint8)*255
        contours,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        interior=cv2.erode(region,np.ones((3,3),np.uint8),borderType=cv2.BORDER_CONSTANT,borderValue=0)
        candidates=[]
        for contour in contours:
            area=cv2.contourArea(contour)
            if not s.min_area<=area<=s.max_area:continue
            perimeter=cv2.arcLength(contour,True)
            if perimeter==0 or 4*np.pi*area/perimeter**2<.45:continue
            x,y,w,h=cv2.boundingRect(contour)
            if max(w/h,h/w)>3:continue
            local=np.zeros((h,w),np.uint8)
            shifted=contour-np.array([[[x,y]]])
            cv2.drawContours(local,[shifted],-1,1,-1)
            selected=local.astype(bool)
            pixels=frame[y:y+h,x:x+w]
            localgray=gray[y:y+h,x:x+w]
            red=pixels[:,:,2].astype(float)-np.maximum(pixels[:,:,0],pixels[:,:,1]).astype(float)
            if not (localgray[selected].max()>=200 or np.any((red>35)&(pixels[:,:,2]>=220)&selected)):continue
            if np.any(selected & (interior[y:y+h,x:x+w]==0)):continue
            weights=contrast[y:y+h,x:x+w]*local
            saturated=pixels.max(axis=2)>=250
            saturation=float(np.mean(saturated[selected]))
            halo=weights*(~saturated)
            yy,xx=np.indices((h,w))
            used=halo if halo.sum()>0 else weights
            weighted=np.array([float((used*xx).sum()/used.sum()+x),float((used*yy).sum()/used.sum()+y)])
            m=cv2.moments(contour)
            geometric=np.array([m['m10']/m['m00'],m['m01']/m['m00']])
            circle,radius=cv2.minEnclosingCircle(contour)
            disagreement=float(max(np.linalg.norm(weighted-geometric),np.linalg.norm(weighted-np.array(circle))))
            candidates.append(dict(diagnostic_center_px=weighted.tolist(),contour_center_px=geometric.tolist(),
                circle_center_px=list(circle),radius_px=float(radius),area_px=float(area),
                saturated_fraction=saturation,center_disagreement_px=disagreement))
        if not candidates:return reject('spot_missing')
        if len(candidates)!=1:return reject('ambiguous_spots',candidate_count=len(candidates))
        result=candidates[0]
        if result['saturated_fraction']>s.max_saturation:return reject('overexposed',**result)
        if result['center_disagreement_px']>s.max_center_disagreement:return reject('center_disagreement',**result)
        center=np.array(result['diagnostic_center_px'])
        if (self.previous is not None and 0<=now-self.previous_at<=s.max_gap_seconds
            and np.linalg.norm(center-self.previous)<=s.max_jump_px):self.count+=1
        else:self.count=1
        self.previous=center;self.previous_at=now
        valid=self.count>=s.stable_frames
        return dict(valid=valid,reason='ok' if valid else 'confirming',center_px=center.tolist() if valid else None,
                    stable_frames=self.count,method='single_frame_local_contrast',**result)
