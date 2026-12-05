"""Bounded multi-region colour/motion proposals for a rough fire module.

Scores are heuristic strengths, not probabilities. RGB is never presented as an
infrared measurement. Every returned box belongs to a current image component.
"""
from collections import deque
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


def box_iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    inter = max(0, min(ax+aw, bx+bw)-max(ax, bx)) * max(0, min(ay+ah, by+bh)-max(ay, by))
    return inter / max(1, aw*ah+bw*bh-inter)


def same_region(a, b):
    """Spatial association only; this does not verify a fire."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ratio = max(aw*ah, bw*bh) / max(1, min(aw*ah, bw*bh))
    if ratio > 8:
        return False
    gap_x = max(ax-(bx+bw), bx-(ax+aw), 0)
    gap_y = max(ay-(by+bh), by-(ay+ah), 0)
    allowed = max(18., min(60., 1.5*min(max(aw,ah), max(bw,bh))))
    return math.hypot(gap_x,gap_y) <= allowed


@dataclass
class _Track:
    identity: int
    box: tuple
    seen: int
    masks: deque = field(default_factory=deque)
    contours: deque = field(default_factory=deque)
    areas: deque = field(default_factory=deque)
    gates: deque = field(default_factory=deque)
    alarm: bool = False
    evidence_misses: int = 0


class LocMau:
    def __init__(self, dien_tich_toi_thieu=25, so_khung_xac_nhan=4,
                 so_khung_giu=3, dung_ir=False, so_khung_dao_dong=8,
                 ty_le_dao_dong_toi_thieu=0.08):
        self.dien_tich_toi_thieu = dien_tich_toi_thieu
        self.so_khung_xac_nhan = max(1, int(so_khung_xac_nhan))
        self.so_khung_giu = max(0, int(so_khung_giu))
        self.so_khung_dao_dong = max(4, int(so_khung_dao_dong))
        self.ty_le_dao_dong_toi_thieu = float(ty_le_dao_dong_toi_thieu)
        # Retained as an API compatibility flag, deliberately not an RGB gate.
        self.dung_ir = False
        self.dat_lai()

    def dat_lai(self):
        self._tracks = {}
        self._next_id = 1
        self._frame = 0
        self._last_source_time = None
        self._shape = None
        self.lich_su = []
        self.cac_mat_na = []
        self.cac_tam = []
        self.cac_dien_tich = []
        self.mat_na_truoc = None
        self.tam_truoc = self.roi_truoc = self.hop_cuoi = None
        self.dang_bao = False
        self.khung_truot = 0

    @staticmethod
    def _mat_na_hsv(hsv):
        # A near-white core has no reliable hue: do not constrain its H value.
        core = cv2.inRange(hsv, np.array([0,0,220]), np.array([179,110,255]))
        edge = cv2.inRange(hsv, np.array([0,120,180]), np.array([30,255,255]))
        mask = cv2.bitwise_or(core, edge)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3,3),np.uint8))
        return cv2.dilate(mask, np.ones((5,5),np.uint8), iterations=1)

    @staticmethod
    def _mat_na(image):
        return LocMau._mat_na_hsv(cv2.cvtColor(image,cv2.COLOR_BGR2HSV))

    _cung_vung = staticmethod(same_region)

    def _candidates(self, hsv, mask):
        contours, _ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        accepted = []
        rejected = 0
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.dien_tich_toi_thieu:
                continue
            x,y,w,h = cv2.boundingRect(contour)
            local = contour-np.array([[[x,y]]],dtype=contour.dtype)
            fill = np.zeros((h,w),np.uint8)
            cv2.drawContours(fill,[local],-1,255,-1)
            points = fill > 0
            if np.count_nonzero(points) < 12:
                continue
            value_std = float(hsv[y:y+h,x:x+w,2][points].std())
            saturation = float(hsv[y:y+h,x:x+w,1][points].mean())
            # Test every component before ranking; a rejected large lamp must
            # not prevent a smaller qualifying flame from being considered.
            if value_std <= 10. or saturation <= 4.:
                rejected += 1
                continue
            normalized = cv2.resize(fill,(32,32),interpolation=cv2.INTER_NEAREST) > 0
            accepted.append({'box':(x,y,w,h),'area':area,'contour':contour,
                             'normalized':normalized,'value_std':value_std,
                             'saturation':saturation,
                             'clipped':x<=0 or y<=0 or x+w>=mask.shape[1] or y+h>=mask.shape[0]})
        # A practical resource bound, with all colour-qualified components
        # ranked only after filtering. Normal indoor scenes are well below it.
        accepted.sort(key=lambda c:c['area'],reverse=True)
        return accepted[:64],rejected

    def _associate(self, candidates):
        edges = []
        for i,c in enumerate(candidates):
            for identity,track in self._tracks.items():
                if not same_region(track.box,c['box']):
                    continue
                ax,ay,aw,ah = track.box
                bx,by,bw,bh = c['box']
                distance = math.hypot(ax+aw/2-bx-bw/2,ay+ah/2-by-bh/2)
                scale = max(20.,aw,ah,bw,bh)
                cost = (1-box_iou(track.box,c['box']))+distance/scale
                edges.append((cost,identity,i))
        used_tracks = set()
        used_candidates = set()
        assigned = {}
        for _,identity,i in sorted(edges):
            if identity not in used_tracks and i not in used_candidates:
                assigned[i] = self._tracks[identity]
                used_tracks.add(identity)
                used_candidates.add(i)
        for i,c in enumerate(candidates):
            if i not in assigned:
                track = _Track(self._next_id,c['box'],self._frame)
                self._next_id += 1
                self._tracks[track.identity] = track
                assigned[i] = track
        return assigned

    def tim(self, anh, giay_nguon=None):
        if anh is None or anh.ndim != 3:
            raise ValueError('Expected a BGR image')
        if (self._shape is not None and self._shape != anh.shape[:2]) or (
            giay_nguon is not None and self._last_source_time is not None
            and not 0 < giay_nguon-self._last_source_time <= 2.):
            self.dat_lai()
        self._shape = anh.shape[:2]
        if giay_nguon is not None:
            self._last_source_time = float(giay_nguon)
        self._frame += 1
        # Missed components never produce boxes. Their short-lived state is
        # kept only to allow the same component to be associated on return.
        self._tracks = {identity:t for identity,t in self._tracks.items()
                        if self._frame-t.seen <= self.so_khung_giu+1}
        hsv = cv2.cvtColor(anh,cv2.COLOR_BGR2HSV)
        mask = self._mat_na_hsv(hsv)
        candidates,rejected = self._candidates(hsv,mask)
        associations = self._associate(candidates)
        boxes = []
        track_metrics = []
        for i,c in enumerate(candidates):
            track = associations[i]
            # A missed frame breaks consecutive evidence, but does not donate
            # it to another object and never causes an old bbox to be emitted.
            if track.seen < self._frame-1:
                track.gates.clear()
            track.box = c['box']
            track.seen = self._frame
            if c['clipped']:
                # Entering/exiting the field of view changes the contour of
                # a rigid window or lamp. That crop is not flame deformation.
                # Keep association, but restart shape evidence once visible.
                track.masks.clear()
                track.contours.clear()
                track.areas.clear()
                track.gates.clear()
                track.alarm = False
            else:
                track.masks.append(c['normalized'])
                track.contours.append(c['contour'])
                track.areas.append(c['area'])
            for history in [track.masks,track.contours,track.areas]:
                while len(history) > self.so_khung_dao_dong:
                    history.popleft()
            changes = []
            hu_changes = []
            for a,b,ca,cb in zip(list(track.masks),list(track.masks)[1:],
                                  list(track.contours),list(track.contours)[1:]):
                changes.append(float(np.count_nonzero(a != b))/max(1,np.count_nonzero(a | b)))
                # Hu-based contour comparison is translation/scale/rotation
                # invariant. Combined with normalized pixels it avoids treating
                # a rigid bright rectangle that changes size as a flame.
                hu_changes.append(min(1.,cv2.matchShapes(ca,cb,cv2.CONTOURS_MATCH_I1,0.)))
            changing = hu = repeated = 0.
            if changes:
                changing = float(np.mean(changes))
                hu = float(np.mean(hu_changes))
            if len(track.masks) >= 4:
                stack = np.stack(track.masks)
                toggles = np.count_nonzero(stack[1:] != stack[:-1],axis=0)
                repeated = float(np.mean(toggles >= 2))
            areas = np.asarray(track.areas,dtype=float)
            area_cv = float(areas.std()/max(1.,areas.mean())) if areas.size else 0.
            shape_evidence = (len(track.masks) >= 4
                and repeated > self.ty_le_dao_dong_toi_thieu
                and changing > .04 and hu > .01)
            track.gates.append(bool(shape_evidence))
            while len(track.gates) > self.so_khung_xac_nhan:
                track.gates.popleft()
            confirmed = (len(track.gates)==self.so_khung_xac_nhan and all(track.gates))
            if confirmed:
                track.alarm = True
                track.evidence_misses = 0
            elif track.alarm:
                track.evidence_misses += 1
                if track.evidence_misses > self.so_khung_giu:
                    track.alarm = False
            held = bool(track.alarm and not confirmed)
            # Candidate-level persistence must not manufacture fresh evidence
            # for the central alarm gate. Only current confirmation emits a box.
            if confirmed:
                score = min(.99,.5+changing)
                boxes.append((c['box'],score,'fire'))
            track_metrics.append({'track_id':track.identity,'box':c['box'],
                'confirmed':int(confirmed),'held':int(held),
                'shape_change':changing,'shape_hu_change':hu,
                'repeated_change':repeated,'area_cv':area_cv,
                'clipped':bool(c['clipped']),
                'v_lech':c['value_std'],'s_tb':c['saturation'],
                'reported':bool(confirmed),'gates':list(track.gates)})
        # Expose the strongest active candidate through the old diagnostic
        # fields; all individual candidates remain available in track_metrics.
        focus = max(track_metrics,key=lambda m:(m['reported'],m['confirmed'],m['repeated_change']),default=None)
        self.dang_bao = bool(boxes)
        self.lich_su = focus['gates'] if focus else []
        self.cac_dien_tich = list(self._tracks[focus['track_id']].areas) if focus else []
        self.cac_tam = []
        self.mat_na_truoc = mask
        self.cac_mat_na = list(self._tracks[focus['track_id']].masks) if focus else []
        self.hop_cuoi = focus['box'] if focus and focus['reported'] else None
        metrics = {'nhap_nhay_trong':focus['shape_change'] if focus else 0.,
            'nhap_nhay_ngoai':0.,'v_lech':round(focus['v_lech'],1) if focus else 0.,
            's_tb':round(focus['s_tb'],1) if focus else 0.,'ir_vanh':0.,
            'ty_le_dao_dong':focus['repeated_change'] if focus else 0.,
            'dao_dong_ngoai':0.,'ty_le_phu':float(np.count_nonzero(mask))/mask.size,
            'phu_ca_khung':0,'dt_dao_dong':int(bool(focus and focus['area_cv']>.05)),
            'xac_nhan_moi':int(any(m['confirmed'] for m in track_metrics)),
            'bao_giu':0,
            'so_ung_vien':len(candidates),'so_vung_loai':rejected,
            'boundary_uncertain':sum(bool(c['clipped']) for c in candidates),
            'track_metrics':track_metrics,'ir_calibrated':False}
        return boxes,metrics

    def mo_ta_nguong(self):
        return f'dt>={self.dien_tich_toi_thieu},xacnhan={self.so_khung_xac_nhan},giu={self.so_khung_giu},da-vung'
