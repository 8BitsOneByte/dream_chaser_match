"""Fixed-camera, evidence-confirmed maze recognition and image-derived routes."""
import heapq
import time
from collections import deque
import cv2
import numpy as np
from .detect_difficulty import (detect, classify_board, order_corners, rectify,
                               marker_masks, marker, PRESETS)



def red_endpoint_mask(board, mask):
    """Exclude bright laser blooms without changing road or wall pixels.

    Red ink may contain a white E. Preserve a compact square with strong red
    ink even when it has white lettering; a weak red halo around a bright
    compact core is not an endpoint. Ambiguous damaged markers may be rejected.
    """
    result=mask.copy()
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    low=board.min(axis=2);high=board.max(axis=2)
    b,g,r=cv2.split(board.astype(np.int16))
    dominance=r-np.maximum(b,g)
    gray=cv2.cvtColor(board,cv2.COLOR_BGR2GRAY)
    threshold,_=cv2.threshold(gray,0,255,cv2.THRESH_BINARY|cv2.THRESH_OTSU)
    saturation=cv2.cvtColor(board,cv2.COLOR_BGR2HSV)[:,:,1]
    corridor=_candidate_corridors((gray>max(90,threshold))&(saturation<110))
    road=corridor[0] if corridor is not None else None
    for contour in contours:
        area=cv2.contourArea(contour)
        if area<12:continue
        _,(rw,rh),_=cv2.minAreaRect(contour)
        hull=cv2.convexHull(contour)
        polygon=cv2.approxPolyDP(hull,.035*cv2.arcLength(hull,True),True)
        # The printed endpoint is a square after board rectification. Allow
        # blur/skew errors, but not circular bloom or a long red region.
        square_geometry=(len(polygon) in (4,5) and area/max(1,rw*rh)>=.68
                         and max(rw,rh)/max(1,min(rw,rh))<=1.6
                         and area<=board.shape[0]*board.shape[1]*.08)
        plausible_size=road is None or .8<=np.sqrt(area)/road<=2.3
        if not square_geometry or not plausible_size:
            cv2.drawContours(result,[contour],-1,0,-1);continue
        x,y,w,h=cv2.boundingRect(contour)
        local=np.zeros((h,w),np.uint8)
        shifted=contour-np.array([[[x,y]]],np.int32)
        cv2.drawContours(local,[shifted],-1,255,-1)
        core=((low[y:y+h,x:x+w]>=200)&(high[y:y+h,x:x+w]>=240)&(local>0)).astype(np.uint8)
        count,_,stats,_=cv2.connectedComponentsWithStats(core)
        compact_core=False
        for _,_,cw,ch,ca in stats[1:]:
            if 3<=ca<=area*.35 and max(cw,ch)/max(1,min(cw,ch))<=2.2 and ca/(cw*ch)>=.4:
                compact_core=True;break
        if not compact_core:continue
        colored=(local>0)&(mask[y:y+h,x:x+w]>0)
        red_strength=float(np.median(dominance[y:y+h,x:x+w][colored]))
        square_ink=(len(polygon)==4 and area/max(1,rw*rh)>=.78
                    and max(rw,rh)/max(1,min(rw,rh))<=1.55 and red_strength>=35)
        if not square_ink:
            cv2.drawContours(result,[contour],-1,0,-1)
    return result


def marker_masks_fixed(board):
    """Keep sound colour masks; recover only an endpoint absent at strict gates."""
    hsv,blue,red=marker_masks(board)
    red=red_endpoint_mask(board,red)
    b,g,r=cv2.split(board.astype(np.int16))
    masks=[]
    for name,strict in (('blue',blue),('red',red)):
        if marker(strict) is not None:
            masks.append(strict);continue
        fallback=strict
        for saturation in (35,25):
            if name=='blue':
                relaxed=cv2.inRange(hsv,(90,saturation,35),(140,255,255))
                relaxed[b-np.maximum(g,r)<7]=0
            else:
                relaxed=cv2.inRange(hsv,(0,saturation,35),(24,255,255))
                relaxed|=cv2.inRange(hsv,(166,saturation,35),(179,255,255))
                relaxed[r-np.maximum(g,b)<7]=0
            relaxed=cv2.morphologyEx(relaxed,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
            relaxed[:12]=relaxed[-12:]=0;relaxed[:,:12]=relaxed[:,-12:]=0
            if name=='red':relaxed=red_endpoint_mask(board,relaxed)
            fallback=relaxed
            if marker(relaxed) is not None:break
        masks.append(fallback)
    return hsv,masks[0],masks[1]


def _candidate_corridors(white):
    """Measure repeated road runs; retain support and axis agreement evidence."""
    widths=[];supports=[]
    for array in (white,white.T):
        changes=np.diff(np.pad(array.astype(np.int8),((0,0),(1,1))),axis=1)
        _,starts=np.where(changes==1);_,ends=np.where(changes==-1)
        valid=(starts>0)&(ends<array.shape[1])
        runs=ends[valid]-starts[valid]
        runs=runs[(runs>=12)&(runs<=78)]
        if len(runs)<30:return None
        histogram=np.bincount(runs,minlength=600)
        peak=int(np.argmax(np.convolve(histogram,np.ones(5),mode='same')))
        near=runs[np.abs(runs-peak)<=2]
        support=len(near)/len(runs)
        if support<.12:return None
        widths.append(float(np.median(near)));supports.append(support)
    if max(widths)/min(widths)>1.30:return None
    return float(np.mean(widths)),min(supports),max(widths)/min(widths)


def classify_path_candidate(board):
    """Return (preset, heuristic score, evidence), before route-connectivity check.

    The score is a rule-based evidence summary, not a calibrated probability.
    Missing endpoints, white paper, and absent repeated corridors are rejected
    regardless of the caller's score threshold.
    """
    hsv,blue,red=marker_masks_fixed(board)
    start=marker(blue);goal=marker(red)
    if start is None or goal is None:return None,0.,{'reason':'missing_start_or_goal'}
    for contour in (start,goal):
        x,y,w,h=cv2.boundingRect(contour)
        area=cv2.contourArea(contour)
        if area>board.shape[0]*board.shape[1]*.08 or area/max(1,w*h)<.30:
            return None,0.,{'reason':'noncompact_marker'}
    gray=cv2.cvtColor(board,cv2.COLOR_BGR2GRAY)
    threshold,_=cv2.threshold(gray,0,255,cv2.THRESH_BINARY|cv2.THRESH_OTSU)
    white=(gray>max(90,threshold))&(hsv[:,:,1]<110)
    coverage=float(white.mean())
    if not .04<coverage<.72:return None,0.,{'reason':'white_coverage'}
    border=float(np.r_[white[:5].ravel(),white[-5:].ravel(),white[:,:5].ravel(),white[:,-5:].ravel()].mean())
    if border>.32:return None,0.,{'reason':'white_paper_border'}
    # Small brighter threshold offsets reject blurred gray road edges.
    # Choose repeated-run support, without using the desired class as a target.
    options=[_candidate_corridors((gray>max(90,threshold+offset))&(hsv[:,:,1]<110))
             for offset in (0,3,6)]
    options=[option for option in options if option is not None]
    corridors=max(options,key=lambda value:(round(value[1],2),-value[0])) if options else None
    if corridors is None:return None,0.,{'reason':'no_repeated_corridors'}
    road,support,axis_ratio=corridors
    _,(gw,gh),_=cv2.minAreaRect(goal)
    goal_width=(gw+gh)/3
    start_width=2*np.sqrt(cv2.contourArea(start)/np.pi)/1.5
    marker_error=max(abs(goal_width/road-1),abs(start_width/road-1))
    if marker_error>.65:return None,0.,{'reason':'marker_width_mismatch'}
    expected=np.array([p[4]/p[2]*600 for p in PRESETS])
    errors=(.60*np.abs(road/expected-1)+.20*np.abs(start_width/expected-1)
            +.20*np.abs(goal_width/expected-1))
    ranking=np.argsort(errors);level=int(ranking[0]);gap=float(errors[ranking[1]]-errors[level])
    # Preserve the established classifier when all its stronger checks pass.
    strict=classify_board(board)
    if strict is not None:level=strict
    best_error=float(errors[level])
    if best_error>.30:return None,0.,{'reason':'preset_width_mismatch'}
    if strict is None and gap<.012:return None,0.,{'reason':'ambiguous_preset'}
    fit=max(0.,1-best_error/.40)
    marker_agreement=max(0.,1-marker_error/.80)
    peak_quality=min(1.,support/.50)
    border_quality=max(0.,1-border/.40)
    separation=min(1.,max(0.,gap)/.10)
    score=float(np.clip(.40*fit+.20*marker_agreement+.15*peak_quality
                        +.15*border_quality+.10*separation,0,1))
    evidence=dict(reason='candidate',preset_width_error=round(best_error,4),
                  marker_width_error=round(float(marker_error),4),road_width_px=round(road,2),
                  corridor_support=round(support,4),axis_ratio=round(axis_ratio,3),
                  border_white_fraction=round(border,4),class_separation=round(gap,4))
    return level,score,evidence


def classify_fixed(board):
    """Compatibility entry point using the default evidence threshold."""
    level,score,_=classify_path_candidate(board)
    return level if score>=.70 else None


def _ranked_unique_candidates(candidates):
    found=[]
    for candidate in sorted(candidates,key=lambda d:d['detection_confidence'],reverse=True):
        corners=np.float32(candidate['corners']);area=cv2.contourArea(corners)
        if any(cv2.intersectConvexConvex(corners,np.float32(d['corners']))[0]
               >.65*min(area,cv2.contourArea(np.float32(d['corners']))) for d in found):continue
        found.append(candidate)
    return found


def recognize(image,min_confidence=.70):
    """Rank image-derived candidates and deduplicate overlapping board contours."""
    if not 0<=min_confidence<=1:raise ValueError('min_confidence must be between 0 and 1')
    gray=cv2.GaussianBlur(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),(3,3),0)
    otsu,_=cv2.threshold(gray,0,255,cv2.THRESH_BINARY_INV|cv2.THRESH_OTSU)
    candidates=[];seen=set()
    for threshold in dict.fromkeys((round(otsu),110,130,90,150)):
        mask=cv2.threshold(gray,threshold,255,cv2.THRESH_BINARY_INV)[1]
        contours,_=cv2.findContours(mask,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area=cv2.contourArea(contour)
            if area<image.shape[0]*image.shape[1]*.008:continue
            hull=cv2.convexHull(contour);hull_area=cv2.contourArea(hull)
            if area<.82*hull_area:continue
            quad=cv2.approxPolyDP(hull,.018*cv2.arcLength(hull,True),True)
            if len(quad)!=4:continue
            corners=order_corners(quad)
            h,w=image.shape[:2]
            sides=np.linalg.norm(corners-np.roll(corners,-1,axis=0),axis=1)
            if sides.min()<35 or sides.max()/sides.min()>4:continue
            if corners.min()<2 or corners[:,0].max()>=w-2 or corners[:,1].max()>=h-2:continue
            key=tuple(np.rint(corners).astype(int).ravel())
            if key in seen:continue
            seen.add(key)
            level,score,evidence=classify_path_candidate(rectify(image,corners))
            if level is None or score<min_confidence:continue
            candidates.append(dict(difficulty=PRESETS[level][0],label=PRESETS[level][1],
                                   corners=np.rint(corners).astype(int).tolist(),
                                   detection_confidence=round(score,4),confidence_kind='heuristic',
                                   acceptance=evidence))
        # Additional thresholds are fallback searches, not extra work once
        # every preset already has a strong image-supported candidate.
        strong={candidate['difficulty'] for candidate in _ranked_unique_candidates(candidates)
                if candidate['detection_confidence']>=max(min_confidence,.80)}
        if len(strong)==3:break
    found=_ranked_unique_candidates(candidates)
    return sorted(found,key=lambda d:(['easy','medium','hard'].index(d['difficulty']),
                                      np.mean(np.array(d['corners'])[:,0])))


def warp_board(image, corners):
    points = order_corners(corners)
    sides = np.linalg.norm(points-np.roll(points,-1,axis=0),axis=1)
    if sides[0]+sides[2] > sides[1]+sides[3]:
        points = np.roll(points,-1,axis=0)
    target = np.float32([[0,0],[299,0],[299,437],[0,437]])
    transform = cv2.getPerspectiveTransform(points,target)
    return cv2.warpPerspective(image,transform,(300,438)), transform


def start_mask(board, coarse):
    """Refine faint blue edges only near an already validated blue marker."""
    contour=marker(coarse)
    if contour is None:return coarse
    x,y,w,h=cv2.boundingRect(contour)
    pad=max(6,round(max(w,h)*.2))
    hsv=cv2.cvtColor(board,cv2.COLOR_BGR2HSV)
    b,g,r=cv2.split(board.astype(np.int16))
    relaxed=cv2.inRange(hsv,(90,25,30),(140,255,255))
    relaxed[(b-r<5)|(b-g<2)]=0
    region=np.zeros(coarse.shape,np.uint8)
    region[max(0,y-pad):y+h+pad,max(0,x-pad):x+w+pad]=255
    relaxed &= region
    relaxed=cv2.morphologyEx(relaxed,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    contours,_=cv2.findContours(relaxed,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    if not contours:return coarse
    refined=max(contours,key=cv2.contourArea)
    # Exclude a local colour spill growing far beyond the validated marker.
    if not .7*cv2.contourArea(contour)<=cv2.contourArea(refined)<=1.4*cv2.contourArea(contour):return coarse
    result=np.zeros(coarse.shape,np.uint8)
    cv2.drawContours(result,[refined],-1,255,-1)
    return result


def plan(image, detection, board_override=None):
    board, transform = warp_board(image,detection['corners'])
    if board_override is not None:board=board_override
    # Reuse validated colour extraction at its native calibration size.
    full = cv2.resize(board,(600,876))
    _, blue, red = marker_masks_fixed(full)
    blue=start_mask(full,blue)
    masks=[]; centers=[]
    for mask in (blue,red):
        contour=marker(mask)
        if contour is None:
            raise ValueError('missing endpoint')
        filled=np.zeros(mask.shape,np.uint8)
        cv2.drawContours(filled,[contour],-1,255,-1)
        filled=cv2.resize(filled,(300,438),interpolation=cv2.INTER_NEAREST)
        moments=cv2.moments(filled)
        centers.append((round(moments['m10']/moments['m00']),round(moments['m01']/moments['m00'])))
        # Colour edges are desaturated by MJPEG; restore at most three
        # planning pixel around endpoints, without altering corridor walls.
        masks.append(cv2.dilate(filled,np.ones((7,7),np.uint8)))
    gray=cv2.cvtColor(board,cv2.COLOR_BGR2GRAY)
    threshold, _=cv2.threshold(gray,0,255,cv2.THRESH_BINARY|cv2.THRESH_OTSU)
    white=cv2.threshold(gray,max(80,threshold),255,cv2.THRESH_BINARY)[1]
    walk=white|masks[0]|masks[1]
    walk[:3]=walk[-3:]=0;walk[:,:3]=walk[:,-3:]=0
    distance=cv2.distanceTransform(walk,cv2.DIST_L2,5)
    # Require a positive interior margin; never bridge black walls by closing.
    clearance=1.5
    valid=distance>=clearance
    (sx,sy),(gx,gy)=centers
    if not valid[sy,sx] or not valid[gy,gx]:
        raise ValueError('endpoint outside interior')
    h,w=valid.shape; costs=np.full((h,w),np.inf); costs[sy,sx]=0
    previous=np.full((h,w),-1,np.int32)
    queue=[(0.,0.,sx,sy)]
    while queue:
        _,cost,x,y=heapq.heappop(queue)
        if cost>costs[y,x]:continue
        if (x,y)==(gx,gy):break
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            xx,yy=x+dx,y+dy
            if not (0<=xx<w and 0<=yy<h and valid[yy,xx]):continue
            new=cost+1+20/(float(distance[yy,xx])**2+1)
            if new<costs[yy,xx]:
                costs[yy,xx]=new;previous[yy,xx]=y*w+x
                heapq.heappush(queue,(new+abs(xx-gx)+abs(yy-gy),new,xx,yy))
    if previous[gy,gx]<0:raise ValueError('no continuous route with interior margin')
    path=[];cur=gy*w+gx
    while cur!=sy*w+sx:
        y,x=divmod(int(cur),w);path.append((x,y));cur=previous[y,x]
    path.append((sx,sy));path.reverse()
    projected=cv2.perspectiveTransform(np.float32(path).reshape(-1,1,2),np.linalg.inv(transform)).reshape(-1,2)
    return dict(path_px=np.round(projected,2).tolist(),board_path_px=path,
                board_size=[300,438],minimum_margin_px=float(min(distance[y,x] for x,y in path)),
                route_length_board_px=len(path)-1,clearance_board_px=clearance,white_threshold=float(threshold),
                source='current_camera_image',start_px=np.round(projected[0],2).tolist(),
                goal_px=np.round(projected[-1],2).tolist(),endpoint_repair_radius_board_px=3)


class FixedScene:
    """Keep independent confirmed maps through occlusion; never erase other boards."""
    def __init__(self,min_confidence=.70):
        self.min_confidence=float(min_confidence)
        if not 0<=self.min_confidence<=1:raise ValueError("min confidence must be between zero and one")
        self.history=deque(maxlen=8)
        self.images=deque(maxlen=4)
        self.tracks={}
        self.error=None
        self.checks=0
        self.reset_count=0
        self.last_reset_reason=None

    @staticmethod
    def reference(image,board,patch=None):
        if patch is None:patch,_=warp_board(image,board['corners'])
        endpoints=[]
        for x,y in (board['board_path_px'][0],board['board_path_px'][-1]):
            endpoints.append(((x,y),patch[max(0,y-12):y+13,max(0,x-12):x+13].copy()))
        return dict(gray=cv2.resize(cv2.cvtColor(patch,cv2.COLOR_BGR2GRAY),(60,88)),
                    color=cv2.resize(patch,(60,88)).astype(np.float32),endpoints=endpoints)

    @staticmethod
    def matches(image,board,reference):
        patch,_=warp_board(image,board['corners'])
        small=cv2.resize(cv2.cvtColor(patch,cv2.COLOR_BGR2GRAY),(60,88))
        offset=float(np.median(small.astype(np.float32)-reference['gray']))
        diff=np.abs(small.astype(np.float32)-reference['gray']-offset)
        color_small=cv2.resize(patch,(60,88)).astype(np.float32)
        color_offset=np.median((color_small-reference['color']).reshape(-1,3),axis=0)
        endpoint_delta=0.
        for (x,y),old in reference['endpoints']:
            current=patch[max(0,y-12):y+13,max(0,x-12):x+13]
            endpoint_delta=max(endpoint_delta,float(np.abs(current.astype(np.float32)-old-color_offset).mean()))
        changed=float(np.mean(diff>35))
        matches=endpoint_delta<=12 and changed<=.04 and float(diff.mean())<=18
        return matches,dict(changed_fraction=round(changed,4),endpoint_difference=round(endpoint_delta,2))

    def update(self,image):
        self.checks+=1
        now=time.monotonic()
        for track in self.tracks.values():
            good,metrics=self.matches(image,track['board'],track['reference'])
            track['metrics']=metrics
            if good:
                track['bad']=0;track['good']+=1
                track['last_verified_at']=now
                if track['good']>=2:
                    track['valid']=True;track['lost_since']=None
            else:
                track['good']=0;track['bad']+=1;track['valid']=False
                if track['lost_since'] is None:track['lost_since']=now
        # Keep memory for a short hand wave, but force a full fresh start
        # if any board has not recovered within the user-requested five seconds.
        expired=any(t['lost_since'] is not None and now-t['lost_since']>=5
                    for t in self.tracks.values())
        if expired:
            self.tracks.clear();self.history.clear();self.images.clear()
            self.reset_count+=1;self.last_reset_reason='occlusion_timeout_5s'
            self.error=None
        missing=len(self.tracks)<3
        if missing:
            # Relearn only with fresh evidence, while retaining all old maps.
            found=recognize(image,min_confidence=.55)
            self.history.append(found);self.images.append(image.copy());self.error=None
            for board,evidence in self.learn(image):
                level=board['difficulty'];old=self.tracks.get(level)
                if old is None:
                    reference=self.reference(image,board,patch=evidence)
                    good,metrics=self.matches(image,board,reference)
                    if not good:continue
                    self.tracks[level]=dict(board=board,reference=reference,
                                            valid=True,good=2,bad=0,metrics=metrics,
                                            last_verified_at=now,lost_since=None)
        else:
            self.history.clear();self.images.clear()
        return self.result()

    def learn(self,image):
        confirmed=[]
        levels=sorted(('easy','medium','hard'),key=lambda level:max(
            [d.get('detection_confidence',.8) for f in self.history for d in f if d['difficulty']==level] or [0]),reverse=True)
        for level in levels:
            if level in self.tracks:continue
            matches=[d for frame in self.history for d in frame if d['difficulty']==level]
            if len(matches)<3:continue
            points=np.float32([d['corners'] for d in matches])
            median=np.median(points,axis=0)
            if np.max(np.linalg.norm(points-median,axis=2))>8:continue
            d=dict(matches[-1],corners=np.rint(median).astype(int).tolist())
            try:
                # Median pixels suppress MJPEG colour noise before locating S/E.
                if len(self.images)<4:continue
                patches=[warp_board(sample,d['corners'])[0] for sample in self.images]
                endpoints=[]
                for patch in patches:
                    full=cv2.resize(patch,(600,876))
                    _,bm,rm=marker_masks_fixed(full)
                    bm=start_mask(full,bm)
                    c=marker(bm)
                    if c is None:
                        endpoints.append([float('nan'),float('nan')]);continue
                    mm=cv2.moments(c)
                    endpoints.append([mm['m10']/mm['m00']/2,mm['m01']/mm['m00']/2])
                _,transform=warp_board(image,d['corners'])
                original=cv2.perspectiveTransform(np.float32(endpoints).reshape(-1,1,2),np.linalg.inv(transform)).reshape(-1,2)
                median=np.nanmedian(original,axis=0)
                deviations=np.linalg.norm(original-median,axis=1)
                inliers=np.isfinite(deviations)&(deviations<=2.5)
                if np.count_nonzero(inliers)<3:
                    raise ValueError('blue start: fewer than three consistent observations')
                evidence=np.median(np.stack([p for p,good in zip(patches,inliers) if good]),axis=0).astype(np.uint8)
                jitter=float(np.max(deviations[inliers]))
                d.update(plan(image,d,board_override=evidence))
                if np.linalg.norm(np.array(d['start_px'])-median)>2.5:
                    raise ValueError('fused blue start disagrees with multi-frame observations')
                d['start_consensus_image_px']=np.round(median,2).tolist()
                d['start_max_deviation_image_px']=round(jitter,3)
                d['start_confirmation_frames']=int(np.count_nonzero(inliers))
                d['start_evidence_frames']=len(endpoints)
                detection_score=float(np.median([m.get('detection_confidence',.8) for m in matches]))
                support=float(np.count_nonzero(inliers)/len(endpoints))
                margin_score=min(1.,d['minimum_margin_px']/3.)
                d['confidence']=round(.55*detection_score+.25*support+.20*margin_score,3)
                d['confidence_kind']='heuristic quality score; not calibrated probability'
                if d['confidence']<self.min_confidence:
                    raise ValueError(f"confidence {d['confidence']:.2f} below {self.min_confidence:.2f}")
            except ValueError as exc:self.error=f'{level}: {exc}';continue
            confirmed.append((d,evidence))
        return confirmed

    def preview(self,image):
        """Validate cached geometry against the current UI frame, without relearning.

        This remains cheap while the analyzer searches missing boards. It never
        promotes a previously rejected track or changes its calibration.
        """
        result=self.result();now=time.monotonic();boards=[]
        for board in result['boards']:
            track=self.tracks.get(board['difficulty'])
            good=False
            if track is not None and track['valid']:
                good,_=self.matches(image,board,track['reference'])
                good=good and self.tracks.get(board['difficulty']) is track and track['valid']
            boards.append(dict(board,valid=good,overlay_visible=good,overlay_until=now+.6))
        eligible=[b for b in boards if b['valid'] and b.get('confidence',0)>=self.min_confidence]
        selected=next((b['difficulty'] for b in eligible),None)
        return dict(result,boards=boards,visible_count=len(eligible),selected=selected,
                    status='ready' if len(eligible)==3 else ('partial_ready' if eligible else 'confirming'))

    def result(self):
        now=time.monotonic()
        boards=[]
        for level in ('easy','medium','hard'):
            track=self.tracks.get(level)
            if track is None:continue
            valid=track['valid']
            deadline=track['last_verified_at']+1.5 if valid else (track['lost_since'] if track['lost_since'] is not None else now)+.75
            moved=not valid and track['metrics'].get('changed_fraction',0)>.12
            boards.append(dict(track['board'],valid=valid,
                               visibility='visible' if valid else 'occluded_or_changed',
                               overlay_visible=not moved and now<=deadline,overlay_until=deadline,
                               lost_seconds=round(now-track['lost_since'],3) if track['lost_since'] is not None else 0,
                               cached=True,validation=track['metrics']))
        valid=[b for b in boards if b['valid']]
        ready=len(valid)==3
        eligible=[b for b in valid if b['overlay_visible'] and b.get('confidence',0)>=self.min_confidence]
        selected=next((b['difficulty'] for b in eligible),None)
        return dict(status='ready' if ready else ('partial_ready' if eligible else ('occluded' if boards else 'confirming')),
                    boards=boards,visible_count=len(valid),cached_count=len(boards),
                    detections=[{k:b[k] for k in ('difficulty','label','corners')} for b in valid],
                    cache_reused=bool(boards),selected=selected,error=self.error,min_confidence=self.min_confidence,
                    reset_count=self.reset_count,last_reset_reason=self.last_reset_reason,
                    selection_policy='confidence-qualified connected paths; easiest available first; full reset after 5s unresolved occlusion')


def draw_routes(image,result):
    canvas=image.copy()
    colors={'easy':(70,255,70),'medium':(0,220,255),'hard':(255,160,60)}
    drawn=[]
    for d in result['boards']:
        if not d.get('overlay_visible',True) or time.monotonic()>d.get('overlay_until',float('inf')):
            continue
        drawn.append(d)
        color=colors[d['difficulty']] if d.get('valid',True) else (150,150,150);pts=np.rint(d['path_px']).astype(np.int32)
        cv2.polylines(canvas,[pts],False,(0,0,0),5,cv2.LINE_AA)
        cv2.polylines(canvas,[pts],False,color,2,cv2.LINE_AA)
        cv2.polylines(canvas,[np.int32(d['corners'])],True,color,2)
        for tag,p in zip(('S','E'),(pts[0],pts[-1])):
            cv2.circle(canvas,tuple(p),5,color,2)
            cv2.putText(canvas,tag,tuple(p+np.array([7,-7])),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1,cv2.LINE_AA)
        x,y=d['corners'][0]
        text=d['difficulty'].upper()+f" {d.get('confidence',0):.2f}"+(' - CACHED' if not d.get('valid',True) else (' - SELECTED' if d['difficulty']==result.get('selected') else ''))
        cv2.putText(canvas,text,(x,max(25,y-12)),cv2.FONT_HERSHEY_SIMPLEX,.65,color,2,cv2.LINE_AA)
    visible=sum(b.get('valid',True) for b in drawn)
    selected=result.get('selected')
    chosen=any(b['difficulty']==selected and b.get('valid',True) for b in drawn)
    text=f"{visible}/3 READY | SELECTED: {selected.upper()}" if chosen else f"{visible}/3 VISIBLE | reacquiring mazes"
    cv2.rectangle(canvas,(0,0),(canvas.shape[1],42),(20,20,20),-1)
    cv2.putText(canvas,text,(12,28),cv2.FONT_HERSHEY_SIMPLEX,.65,(70,255,70),2,cv2.LINE_AA)
    return canvas
