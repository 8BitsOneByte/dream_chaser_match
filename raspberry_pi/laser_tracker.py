"""Red laser candidate tracking inside a known board polygon.

This identifies a compact bright core surrounded by local red excess. A clipped
core is permitted and reported, not interpreted as an accurate optical center.
The caller must confirm multiple frames and keep the ROI/camera coordinates equal.
"""
import math
import cv2
import numpy as np


class RedLaserTracker:
    """Stateless detector tuned for the current camera's near-distance laser spot."""

    def locate(self, frame, roi_mask, previous=None, max_jump_px=30, reference=None):
        invalid = dict(valid=False, center_px=None)
        if (not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or
                frame.ndim != 3 or frame.shape[2] != 3):
            return dict(invalid, reason='invalid_frame')
        if not isinstance(roi_mask, np.ndarray) or roi_mask.shape != frame.shape[:2]:
            return dict(invalid, reason='invalid_roi')
        if reference is not None and (not isinstance(reference,np.ndarray)
                or reference.shape!=frame.shape or reference.dtype!=np.uint8):
            return dict(invalid,reason='invalid_reference')
        roi = roi_mask > 0
        if not np.any(roi):
            return dict(invalid, reason='empty_roi')
        if previous is not None:
            previous = np.asarray(previous, dtype=float)
            if previous.shape != (2,) or not np.isfinite(previous).all():
                return dict(invalid, reason='invalid_previous')
        if not math.isfinite(max_jump_px) or max_jump_px <= 0:
            return dict(invalid, reason='invalid_jump_limit')

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        b, g, r = cv2.split(frame.astype(np.float32))
        # Include both channels in red excess; JPEG chroma and bloom make the
        # visible halo weaker than a simple saturated-red HSV threshold suggests.
        redness = r - (b + g) * .5
        reference_gray=reference_redness=reference_r=None
        if reference is not None and previous is not None:
            reference_gray=cv2.cvtColor(reference,cv2.COLOR_BGR2GRAY).astype(np.float32)
            rb,rg,reference_r=cv2.split(reference.astype(np.float32))
            reference_redness=reference_r-(rb+rg)*.5
        bright = ((gray >= 220) & (np.minimum(b, g) >= 180) & roi).astype(np.uint8)
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(bright)
        components = []
        bounded_primary = np.zeros(count, dtype=bool)
        for label in range(1, count):
            x, y, w, h, area = stats[label]
            if 3 <= area <= 260 and max(w, h) <= 28 and max(w, h)/max(1,min(w,h)) <= 2.2:
                bounded_primary[label] = True
                components.append((labels, label, stats[label], centroids[label], False))
        if reference_gray is not None:
            # A bright printed road can join the laser core, or the core itself
            # can bloom on white paper. Split NEW bright pixels from that static
            # surface; do not enlarge the unreferenced detector's area limit.
            # Keep a low delta threshold: a high one would select only the dark
            # side of a spot crossing a blue/white boundary and bias its center.
            delta = gray.astype(np.float32)-reference_gray
            delta -= np.median(delta[roi])
            changed = bright.astype(bool) & (delta >= 25)
            dc, dl, ds, dp = cv2.connectedComponentsWithStats(changed.astype(np.uint8))
            for label in range(1, dc):
                x, y, w, h, area = ds[label]
                if not 3 <= area <= 900 or max(w,h) > 40 or max(w,h)/max(1,min(w,h)) > 2.2:
                    continue
                component = dl[y:y+h,x:x+w] == label
                # A bounded original core already gets exactly the same local
                # reference checks below. Avoid counting it as a second spot.
                original = labels[y:y+h,x:x+w][component]
                if np.mean(bounded_primary[original]) > .5:
                    continue
                components.append((dl, label, ds[label], dp[label], True))
        candidates = []
        rejected = {}

        def reject(reason):
            rejected[reason] = rejected.get(reason, 0) + 1

        for component_labels, label, component_stats, center, changed_component in components:
            x, y, w, h, area = component_stats
            cx, cy = center
            distance = None if previous is None else float(np.linalg.norm([cx-previous[0], cy-previous[1]]))
            if distance is not None and distance > max_jump_px:
                reject('outside_tracking_gate'); continue
            radius = math.sqrt(area / math.pi)
            # The current sensor has a bright core of radius ~3--5px, but a
            # red bloom ring at ~12--22px. Sample that ring, not only its edge.
            halo_inner = max(8.0, radius*2)
            halo_outer = max(22.0, radius*4.5)
            if changed_component:
                # Bloom enlarges the white core, not the surrounding sampling
                # radius in proportion. Inspect just outside its boundary.
                halo_inner = max(8.0, radius+3)
                halo_outer = max(22.0, radius+14)
            background_inner = halo_outer + 8
            background_outer = halo_outer + 18
            # Large white-paper blooms can hide the nearest red ring. Reserve
            # context for one additional, disjoint outer ring, never an
            # unrestricted search for redness elsewhere on the board.
            context_outer = background_outer + (12 if changed_component else 0)
            margin = int(math.ceil(context_outer)) + 2
            x0, x1 = max(0,int(cx)-margin), min(frame.shape[1],int(cx)+margin+1)
            y0, y1 = max(0,int(cy)-margin), min(frame.shape[0],int(cy)+margin+1)
            yy, xx = np.mgrid[y0:y1, x0:x1]
            d = np.hypot(xx-cx, yy-cy)
            local_roi = roi[y0:y1,x0:x1]
            local_gray = gray[y0:y1,x0:x1]
            local_red = redness[y0:y1,x0:x1]
            local_r = r[y0:y1,x0:x1]
            core = component_labels[y0:y1,x0:x1] == label
            contours, _ = cv2.findContours(core.astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            contour = max(contours,key=cv2.contourArea)
            perimeter = cv2.arcLength(contour,True)
            circularity = 4*math.pi*cv2.contourArea(contour)/max(perimeter**2,1)
            if circularity < .4 or area/(w*h) < .45:
                reject('elongated_core'); continue
            # Reject clipped ROI-edge components rather than centering a cut-off spot.
            if np.any(cv2.dilate(core.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool) & ~local_roi):
                reject('roi_edge'); continue
            annulus = (d >= halo_inner) & (d <= halo_outer)
            background = (d >= background_inner) & (d <= background_outer)
            if (np.count_nonzero(annulus & local_roi) < .7*np.count_nonzero(annulus) or
                    np.count_nonzero(background & local_roi) < .5*np.count_nonzero(background)):
                reject('insufficient_roi_context'); continue
            annulus &= local_roi
            background &= local_roi
            background_red = float(np.median(local_red[background]))
            halo_red = float(np.median(local_red[annulus]))
            halo_excess = halo_red-background_red
            support = annulus & (local_red >= max(12,background_red+8)) & (local_r >= 40) & (local_gray < 235)
            angles = ((np.arctan2(yy[support]-cy,xx[support]-cx)+math.pi)/(2*math.pi)*8).astype(int)%8
            sectors = len(np.unique(angles))
            primary_halo=(np.count_nonzero(support)>=16 and sectors>=5 and halo_excess>=5)
            reference_supported=False
            reference_evidence=None
            # On a blue start or coloured/white road, absolute halo redness can
            # be masked by the printed colour. Only an already tracked point
            # may use a NEW positive core plus NEW red halo vs a fixed image.
            # The reference may contain the laser elsewhere; no laser-off
            # photograph is required. Scene registration belongs to the caller.
            if reference_gray is not None:
                gray_delta=local_gray.astype(np.float32)-reference_gray[y0:y1,x0:x1]
                red_delta=local_red-reference_redness[y0:y1,x0:x1]
                r_delta=local_r-reference_r[y0:y1,x0:x1]
                def check_reference_ring(ring, surrounding, inner, outer):
                    gd=gray_delta-np.median(gray_delta[surrounding])
                    rd=red_delta-np.median(red_delta[surrounding])
                    rr=r_delta-np.median(r_delta[surrounding])
                    changed_core_fraction=float(np.mean(gd[core]>=30))
                    core_increase=float(np.median(gd[core]))
                    changed_halo=ring&(rd>=6)&(rr>=8)&(local_gray<235)
                    changed_angles=((np.arctan2(yy[changed_halo]-cy,xx[changed_halo]-cx)
                                     +math.pi)/(2*math.pi)*8).astype(int)%8
                    changed_sectors=len(np.unique(changed_angles))
                    halo_increase=float(np.median(rd[ring]))
                    supported=(core_increase>=40 and changed_core_fraction>=.75
                               and np.count_nonzero(changed_halo)>=24
                               and changed_sectors>=5 and halo_increase>=4)
                    evidence=dict(core_increase=core_increase,
                        changed_core_fraction=changed_core_fraction,
                        halo_red_increase=halo_increase,
                        changed_halo_support_px=int(np.count_nonzero(changed_halo)),
                        changed_halo_sectors=changed_sectors,halo_band_px=[float(inner),float(outer)],
                        outer_halo_used=bool(inner>=halo_outer))
                    return supported,evidence
                reference_supported,reference_evidence=check_reference_ring(
                    annulus,background,halo_inner,halo_outer)
                if changed_component and not reference_supported:
                    outer_ring=(d>=halo_outer)&(d<=halo_outer+12)
                    outer_background=(d>=halo_outer+20)&(d<=halo_outer+30)
                    if (np.count_nonzero(outer_ring&local_roi)>=.7*np.count_nonzero(outer_ring)
                            and np.count_nonzero(outer_background&local_roi)>=.5*np.count_nonzero(outer_background)):
                        outer_supported,outer_evidence=check_reference_ring(
                            outer_ring&local_roi,outer_background&local_roi,halo_outer,halo_outer+12)
                        if outer_supported:
                            reference_supported,reference_evidence=outer_supported,outer_evidence
            if (changed_component and not reference_supported) or (not primary_halo and not reference_supported):
                reject('no_local_red_halo'); continue
            # A red endpoint/large red patch with a white glint is not a laser.
            # Bright ambient reflections on red ink can otherwise imitate a core.
            red_ink = (d <= halo_outer) & local_roi & (local_red >= max(65,background_red+50)) & (local_gray < 220)
            large_red_patch=np.count_nonzero(red_ink)>120
            if large_red_patch and not reference_supported:
                reject('large_red_patch'); continue
            contrast = float(np.max(local_gray[core]))-float(np.median(local_gray[background]))
            if contrast < 55:
                reject('low_local_contrast'); continue
            (circle_x,circle_y),circle_radius = cv2.minEnclosingCircle(contour)
            circle_center = [circle_x+x0,circle_y+y0]
            disagreement = float(np.linalg.norm(np.array(circle_center)-[cx,cy]))
            if disagreement > 2.5:
                reject('asymmetric_core'); continue
            local_frame = frame[y0:y1,x0:x1]
            saturation = float(np.mean(np.min(local_frame[core],axis=1) >= 245))
            used_reference=changed_component or not primary_halo or large_red_patch
            candidate = dict(valid=True,center_px=[float(cx),float(cy)],
                reason='tracked_reference_change' if used_reference else 'red_halo_bright_core',
                reference_fallback_used=bool(used_reference),
                reference_evidence=reference_evidence if used_reference else None,
                method='positive_change_core_centroid' if changed_component else 'bright_core_centroid',
                core_area_px=int(area),core_radius_px=float(circle_radius),
                circle_center_px=circle_center,center_disagreement_px=disagreement,
                halo_red_excess=halo_excess,halo_support_px=int(np.count_nonzero(support)),
                halo_sectors=sectors,local_contrast=contrast,saturated_core_fraction=saturation,
                quality=dict(saturated_core=saturation>0,optical_center_verified=False,
                             temporal_confirmation_required=True),distance_from_previous_px=distance)
            candidates.append(candidate)
        if not candidates:
            return dict(invalid,reason='spot_missing',rejected=rejected)
        if previous is not None:
            candidates.sort(key=lambda c:c['distance_from_previous_px'])
            if len(candidates)>1 and candidates[1]['distance_from_previous_px']-candidates[0]['distance_from_previous_px'] < max(5,.3*max_jump_px):
                return dict(invalid,reason='ambiguous_spots',candidate_count=len(candidates))
        elif len(candidates)>1:
            return dict(invalid,reason='ambiguous_spots',candidate_count=len(candidates))
        result=candidates[0]
        result['candidate_count']=len(candidates)
        return result
