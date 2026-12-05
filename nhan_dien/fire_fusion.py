"""Readable evidence decision tree; probabilities and heuristic strengths stay separate.

This module selects CURRENT YOLO observations for external time confirmation.
It never declares an alarm, emits stale boxes, or treats MAU alone as flame.
"""
import copy
import math

import cv2
import numpy as np

from fire_color import LocMau


def _box(value, shape):
    try:
        if len(value) != 4:
            return None
        x, y, w, h = map(float, value)
        if not all(math.isfinite(v) for v in (x, y, w, h)) or w <= 0 or h <= 0:
            return None
        height, width = shape
        if x < 0 or y < 0 or x + w > width + 1 or y + h > height + 1:
            return None
        return (x, y, w, h)
    except (TypeError, ValueError, OverflowError):
        return None


def _overlap(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    inter = max(0., min(ax+aw,bx+bw)-max(ax,bx))*max(0.,min(ay+ah,by+bh)-max(ay,by))
    # Actual spatial overlap; a large bright window cannot lend evidence to
    # an unrelated tiny box merely because both have nearby centres.
    if inter/min(aw*ah,bw*bh) < .5 or inter/max(aw*ah,bw*bh) < .08:
        return 0.
    return inter/(aw*ah+bw*bh-inter)


def _flag(value):
    """Missing/malformed evidence is unknown, never a successful gate."""
    if isinstance(value,(bool,int,np.integer)) and value in (0,1):
        return bool(value)
    return None


class DecisionTreeFusion:
    MAX_CANDIDATES = 64
    MAX_SOURCE_GAP = 2.

    def __init__(self, low_threshold=.20, normal_threshold=.35,
                 strong_threshold=.65, settling_seconds=.4):
        thresholds = (low_threshold,normal_threshold,strong_threshold)
        if not all(math.isfinite(v) for v in thresholds) or not 0 < low_threshold <= normal_threshold <= strong_threshold <= 1:
            raise ValueError('Require 0 < low <= normal <= strong <= 1')
        if not math.isfinite(settling_seconds) or settling_seconds < 0:
            raise ValueError('settling_seconds must be finite and nonnegative')
        self.low_threshold,self.normal_threshold,self.strong_threshold = map(float,thresholds)
        self.settling_seconds = float(settling_seconds)
        self.dat_lai()

    def dat_lai(self):
        self._time = None
        self._gray = None
        self._shape = None
        self._settle_until = None
        self._last_diagnostics = None

    def _scene(self, gray, now, original_width):
        scene = {'status':'unknown','reason':'first_frame','motion_px':0.,
                 'tracked_points':0,'inlier_points':0,'exposure_delta':0.,
                 'reset_mau':False}
        if self._gray is None:
            return scene
        previous = self._gray
        delta = gray.astype(np.float32)-previous.astype(np.float32)
        absolute = np.abs(delta)
        exposure = float(np.median(delta))
        scene['exposure_delta'] = round(exposure,3)
        changed = float(np.mean(absolute > 20))
        if abs(exposure) > 18 and changed > .55:
            scene.update(status='exposure_jump',reason='global_brightness_change',reset_mau=True)
        else:
            points = cv2.goodFeaturesToTrack(previous,maxCorners=160,qualityLevel=.02,minDistance=8,blockSize=5)
            supported = False
            if points is not None and len(points) >= 12:
                nxt, status, _ = cv2.calcOpticalFlowPyrLK(previous,gray,points,None,winSize=(21,21),maxLevel=3)
                if nxt is not None and status is not None:
                    back, back_status, _ = cv2.calcOpticalFlowPyrLK(gray,previous,nxt,None,winSize=(21,21),maxLevel=3)
                    if back is not None and back_status is not None:
                        keep = (status.ravel()==1)&(back_status.ravel()==1)&(np.linalg.norm(back-points,axis=2).ravel()<1.5)
                        a,b = points[keep].reshape(-1,2),nxt[keep].reshape(-1,2)
                        scene['tracked_points'] = len(a)
                        if len(a) >= 12:
                            matrix,inliers = cv2.estimateAffinePartial2D(a,b,method=cv2.RANSAC,ransacReprojThreshold=2.)
                            if matrix is not None and inliers is not None and np.isfinite(matrix).all():
                                mask = inliers.ravel().astype(bool)
                                a,b = a[mask],b[mask]
                                scene['inlier_points'] = len(a)
                                h,w = gray.shape
                                grid = {(min(3,int(x/w*4)),min(2,int(y/h*3))) for x,y in a}
                                # A moving hand or local flame must not stand in
                                # for camera motion: require background support.
                                supported = (len(a)>=12 and len(grid)>=6
                                    and np.ptp(a[:,0])>=w*.35 and np.ptp(a[:,1])>=h*.35
                                    and len(a)>=scene['tracked_points']*.55)
                                if supported:
                                    scale = original_width/w
                                    movement = float(np.median(np.linalg.norm(b-a,axis=1)))*scale
                                    rotation = abs(math.degrees(math.atan2(matrix[1,0],matrix[0,0])))
                                    zoom = abs(math.hypot(matrix[0,0],matrix[1,0])-1.)
                                    scene['motion_px'] = round(movement,3)
                                    moving = movement > max(3.,original_width*.008) or rotation>1. or zoom>.02
                                    scene.update(status='moving' if moving else 'stable',
                                        reason='global_camera_motion' if moving else 'background_consistent',reset_mau=bool(moving))
            if not supported:
                # Identical/near-identical low-texture frames do not need flow.
                if float(absolute.mean())<2. and changed<.02:
                    scene.update(status='stable',reason='little_global_change')
                else:
                    scene.update(status='unknown',reason='insufficient_background_support')
        if scene['status'] in ('moving','exposure_jump'):
            self._settle_until = now+self.settling_seconds
        elif self._settle_until is not None and now < self._settle_until-1e-9:
            scene.update(status='settling',reason='waiting_after_global_change')
        return scene

    @staticmethod
    def _local_color(image, box):
        x,y,w,h = box
        x0,y0 = int(x),int(y)
        x1,y1 = min(image.shape[1],int(math.ceil(x+w))),min(image.shape[0],int(math.ceil(y+h)))
        if x1-x0<4 or y1-y0<4:
            return {'available':False,'compatible':False,'reason':'box_too_small'}
        hsv = cv2.cvtColor(image[y0:y1,x0:x1],cv2.COLOR_BGR2HSV)
        mask = LocMau._mat_na_hsv(hsv)>0
        if int(np.count_nonzero(mask))<12:
            return {'available':False,'compatible':False,'reason':'few_bright_pixels'}
        spread,saturation = float(hsv[:,:,2][mask].std()),float(hsv[:,:,1][mask].mean())
        return {'available':True,'compatible':bool(spread>10. and saturation>4.),
                'value_spread':round(spread,3),'saturation':round(saturation,3),
                'reason':'color_contrast_hint' if spread>10. and saturation>4. else 'flat_or_white'}

    def tim(self, image, yolo_detections, color_metrics, source_time):
        if not isinstance(image,np.ndarray) or image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3 or min(image.shape[:2])<4:
            raise ValueError('Expected uint8 BGR image at least 4x4')
        now = float(source_time)
        if not math.isfinite(now):
            raise ValueError('source_time must be finite')
        if self._time is not None and abs(now-self._time)<=1e-9:
            diagnostics = copy.deepcopy(self._last_diagnostics)
            diagnostics['duplicate_source'] = True
            diagnostics['reset_source'] = False
            diagnostics['qualified_count'] = 0
            for d in diagnostics['decisions']:
                d.update(qualified=False,reason='duplicate_source')
            return [],diagnostics
        reset = (self._time is not None and (now<self._time or now-self._time>self.MAX_SOURCE_GAP)) or (self._shape is not None and self._shape!=image.shape[:2])
        if reset:
            self.dat_lai()
        factor = min(1.,320./image.shape[1])
        gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        if factor<1:
            gray = cv2.resize(gray,(round(image.shape[1]*factor),max(4,round(image.shape[0]*factor))),interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(gray,(3,3),0)
        scene = self._scene(gray,now,image.shape[1])
        current = []
        dropped = 0
        for raw in yolo_detections if yolo_detections is not None else []:
            try:
                box,score,name = raw
                box,score = _box(box,image.shape[:2]),float(score)
                if box is None or not math.isfinite(score) or not 0<=score<=1:
                    dropped += 1
                    continue
                current.append((box,score,str(name)))
            except (TypeError,ValueError,OverflowError):
                dropped += 1
        current.sort(key=lambda d:(-d[1],d[0],d[2]))
        dropped += max(0,len(current)-self.MAX_CANDIDATES)
        current = current[:self.MAX_CANDIDATES]
        tracks = []
        raw_tracks = color_metrics.get('track_metrics',[]) if isinstance(color_metrics,dict) else []
        for raw in raw_tracks[:self.MAX_CANDIDATES] if isinstance(raw_tracks,list) else []:
            if not isinstance(raw,dict):
                continue
            box = _box(raw.get('box'),image.shape[:2])
            if box is not None:
                tracks.append((box,raw))
        # One-to-one matching only for branches that may consume colour
        # evidence. A strong YOLO box never steals assistance it doesn't need.
        edges = []
        for i,(box,score,_) in enumerate(current):
            if not self.low_threshold<=score<self.strong_threshold:
                continue
            for j,(other,_) in enumerate(tracks):
                overlap = _overlap(box,other)
                if overlap:
                    edges.append((-overlap,-score,i,j))
        assigned,used = {},set()
        for _,_,i,j in sorted(edges):
            if i not in assigned and j not in used:
                assigned[i] = j
                used.add(j)
        qualified,decisions,pending = [],[],[]
        paused = scene['status'] in ('moving','exposure_jump','settling')
        for i,(box,score,name) in enumerate(current):
            local = self._local_color(image,box)
            matched = tracks[assigned[i]][1] if i in assigned else None
            dynamic = bool(matched and _flag(matched.get('confirmed')) is True
                and _flag(matched.get('held')) is False
                and _flag(matched.get('clipped')) is False
                and _flag(matched.get('reported')) is True)
            if score < self.low_threshold:
                branch,reason,accept = 'below_low','yolo_below_low',False
            elif score >= self.strong_threshold:
                # Global motion invalidates colour flicker, not a strong
                # current model observation. The caller separately resets
                # location confirmation when the camera moves.
                branch,reason,accept = 'strong_yolo','strong_yolo_without_color_veto',True
            elif paused:
                branch,reason,accept = 'scene_pause',scene['status'],False
            elif score >= self.normal_threshold:
                accept = bool(local['compatible'] or dynamic)
                branch,reason = 'normal_yolo',('normal_with_dynamic_color' if dynamic else 'normal_with_color_contrast' if local['compatible'] else 'normal_missing_support')
            else:
                accept = bool(dynamic and scene['status']=='stable')
                branch,reason = 'weak_yolo',('weak_with_current_dynamic_color' if accept else 'weak_scene_unknown' if scene['status']!='stable' else 'weak_missing_current_dynamic_color')
            track_id = matched.get('track_id') if matched else None
            track_id = int(track_id) if isinstance(track_id,(int,np.integer)) else None
            d = {'box':list(box),'score':score,'branch':branch,'reason':reason,'qualified':accept,
                 'color_track_id':track_id,'dynamic_color':dynamic,
                 'local_color':local}
            decisions.append(d)
            if accept:
                qualified.append((box,score,name))
            else:
                pending.append({'box':list(box),'score':score,'origin':'yolo','reason':reason})
        for box,raw in tracks:
            # Static bright components are diagnostics, not visual suspects.
            # Show colour-only proposals only with fresh dynamic evidence.
            dynamic_only = (_flag(raw.get('confirmed')) is True
                and _flag(raw.get('held')) is False
                and _flag(raw.get('clipped')) is False
                and _flag(raw.get('reported')) is True)
            if dynamic_only and not any(_overlap(box,d[0]) for d in current):
                pending.append({'box':list(box),'score':None,'origin':'mau','reason':'color_only_no_yolo'})
        diagnostics = {'decisions':decisions,'pending_boxes':pending[:self.MAX_CANDIDATES],
            'scene':scene,'reset_source':bool(reset),'duplicate_source':False,
            'qualified_count':len(qualified),'dropped_invalid_or_excess':dropped,
            'thresholds':{'low':self.low_threshold,'normal':self.normal_threshold,'strong':self.strong_threshold},
            'score_type':'model_confidence_not_calibrated_probability'}
        self._time,self._shape,self._gray = now,image.shape[:2],gray
        self._last_diagnostics = copy.deepcopy(diagnostics)
        return qualified,diagnostics
