"""Source-time confirmation for a single consistently selected flame candidate.

This module separates a current observation from a held alarm. The caller must
pass only a box observed in the current frame, or None; never a stale box.
Association is a lightweight geometry heuristic, not a full ByteTrack tracker.
"""
import math


def _valid_box(box):
    if box is None or len(box) != 4:
        return None
    values = tuple(float(v) for v in box)
    if not all(math.isfinite(v) for v in values) or values[2] <= 0 or values[3] <= 0:
        return None
    return values


def same_source(box_a, box_b, frame_width):
    """Match nearby boxes while rejecting far targets and huge size jumps.

    Motion allowance scales with the smaller box, with a small image-relative
    allowance for tiny flames. It does not make a low-quality box a detection.
    """
    a, b = _valid_box(box_a), _valid_box(box_b)
    if a is None or b is None or frame_width <= 0:
        return False
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    area_ratio = max(aw * ah, bw * bh) / min(aw * ah, bw * bh)
    if area_ratio > 12.0:
        return False
    distance = math.hypot((ax + aw / 2) - (bx + bw / 2),
                          (ay + ah / 2) - (by + bh / 2))
    allowance = max(0.06 * float(frame_width),
                    1.5 * min(math.hypot(aw, ah), math.hypot(bw, bh)))
    return distance <= allowance


class XacNhanChay:
    """Confirm one source over time, with bounded absence-only alarm holding.

    Constructor and metrics remain compatible with test_lua.XacNhanChay.
    `last_bbox` is the last *observed* box of the current source and can be used
    by the caller to choose consistently among current candidates. It must not
    be rendered as a new detection while `bao_giu` is true.
    """

    MAX_SOURCE_GAP = 2.0
    _EPS = 1e-9

    def __init__(self, giay_xac_nhan=2.0, ty_le_toi_thieu=0.6,
                 giay_nha=3.0, ban_kinh=0.22, khung_toi_thieu=6):
        if not math.isfinite(giay_xac_nhan) or giay_xac_nhan < 0:
            raise ValueError('giay_xac_nhan must be finite and nonnegative')
        if not 0 <= ty_le_toi_thieu <= 1:
            raise ValueError('ty_le_toi_thieu must be between 0 and 1')
        if not math.isfinite(giay_nha) or giay_nha < 0:
            raise ValueError('giay_nha must be finite and nonnegative')
        if not math.isfinite(ban_kinh) or ban_kinh <= 0:
            raise ValueError('ban_kinh must be finite and positive')
        if int(khung_toi_thieu) != khung_toi_thieu or khung_toi_thieu < 1:
            raise ValueError('khung_toi_thieu must be a positive integer')
        self.giay_xac_nhan = float(giay_xac_nhan)
        self.ty_le_toi_thieu = float(ty_le_toi_thieu)
        self.giay_nha = float(giay_nha)
        self.ban_kinh = float(ban_kinh)
        self.khung_toi_thieu = int(khung_toi_thieu)
        self.giay_ngat_dot = max(0.4, min(1.0, self.giay_xac_nhan * 0.5))
        self._target_serial = 0
        self.dat_lai()

    def _clear_episode(self):
        self.lich_su = []
        self.dang_chay = False
        self.luc_bat_dau = None
        self.luc_thay_cuoi = None
        self.luc_bao = None
        self.last_bbox = None
        self._absence_started = None
        self.target_id = 0

    def dat_lai(self):
        self._clear_episode()
        self._previous_timestamp = None
        self._last_metrics = None

    def nap(self, hop, giay_nguon, rong_khung):
        """Consume one new source frame; return alarm state and diagnostics.

        A source timestamp repeated by a caller is not new evidence. A backward
        timestamp or a >2s inter-frame gap starts a fresh confirmation episode
        before this frame is considered.
        """
        now = float(giay_nguon)
        width = float(rong_khung)
        if not math.isfinite(now) or not math.isfinite(width) or width <= 0:
            raise ValueError('source time and frame width must be finite; width must be positive')
        box = _valid_box(hop)
        source_reset = target_changed = False
        if self._previous_timestamp is not None:
            delta = now - self._previous_timestamp
            if abs(delta) <= self._EPS and self._last_metrics is not None:
                metrics = dict(self._last_metrics)
                metrics['moi_xac_nhan'] = 0
                metrics['doi_muc_tieu'] = 0
                metrics['reset_khoang_nguon'] = 0
                metrics['trung_moc_nguon'] = 1
                return self.dang_chay, metrics
            if delta < 0 or delta > self.MAX_SOURCE_GAP + self._EPS:
                self._clear_episode()
                source_reset = True
        self._previous_timestamp = now

        if box is not None and self.last_bbox is not None:
            target_changed = not same_source(self.last_bbox, box, width)
            if target_changed:
                self._clear_episode()

        # Expire an absence before it can be hidden by a new observation.
        if self.luc_thay_cuoi is not None:
            if self.dang_chay:
                if now - self.luc_thay_cuoi > self.giay_nha + self._EPS:
                    self._clear_episode()
            elif (self._absence_started is not None
                  and now - self._absence_started >= self.giay_ngat_dot - self._EPS):
                self._clear_episode()

        if box is not None:
            if self.luc_bat_dau is None:
                # Leading negatives are not part of an unstarted episode.
                self.lich_su = []
                self.luc_bat_dau = now
                self._target_serial += 1
                self.target_id = self._target_serial
            self.luc_thay_cuoi = now
            self.last_bbox = box
            self._absence_started = None
        elif self._absence_started is None:
            self._absence_started = now

        center = None if box is None else (box[0] + box[2] / 2,
                                          box[1] + box[3] / 2)
        area = 0.0 if box is None else box[2] * box[3]
        self.lich_su.append((now, box is not None, center, area))
        # Retain a real-time window, or enough observations at low frame rates.
        # Duration is measured from episode start, not the trimmed window edge.
        minimum = max(1, self.khung_toi_thieu)
        cutoff = now - self.giay_xac_nhan
        while len(self.lich_su) > minimum and self.lich_su[0][0] < cutoff:
            self.lich_su.pop(0)
        positives = [item for item in self.lich_su if item[1]]
        ratio = len(positives) / max(1, len(self.lich_su))
        duration = (self.luc_thay_cuoi - self.luc_bat_dau
                    if self.luc_bat_dau is not None and self.luc_thay_cuoi is not None
                    else 0.0)
        compact = True
        if len(positives) >= 2:
            mean = (sum(p[2][0] for p in positives) / len(positives),
                    sum(p[2][1] for p in positives) / len(positives))
            compact = max(math.dist(p[2], mean) for p in positives) <= self.ban_kinh * width
        growing_bbox = False
        if len(positives) >= 4:
            half = len(positives) // 2
            first = sum(p[3] for p in positives[:half]) / half
            last = sum(p[3] for p in positives[half:]) / (len(positives) - half)
            growing_bbox = first > 0 and last > first * 1.25

        enough_samples = len(positives) >= self.khung_toi_thieu
        enough_time = duration + self._EPS >= self.giay_xac_nhan
        enough_ratio = ratio + self._EPS >= self.ty_le_toi_thieu
        newly_confirmed = False
        if not self.dang_chay and box is not None:
            immediate = self.giay_xac_nhan == 0
            if immediate or (enough_samples and enough_time and enough_ratio and compact):
                self.dang_chay = True
                self.luc_bao = now
                newly_confirmed = True

        metrics = {
            'so_mau': len(positives),
            'du_mau': int(enough_samples or self.giay_xac_nhan == 0),
            'du_gio': int(enough_time),
            'du_ty_le': int(enough_ratio),
            'ty_le_cua_so': round(ratio, 2),
            'giay_cua_so': round(duration, 1),
            'gon': int(compact),
            # Kept for API compatibility; bbox growth is not proof of fire spread.
            'dang_lan': int(growing_bbox),
            'giay_da_bao': round(max(0.0, now - self.luc_bao), 1) if self.luc_bao is not None else 0.0,
            'bao_giu': int(self.dang_chay and box is None),
            'moi_xac_nhan': int(newly_confirmed),
            'doi_muc_tieu': int(target_changed),
            'reset_khoang_nguon': int(source_reset),
            'trung_moc_nguon': 0,
            'target_id': self.target_id,
        }
        self._last_metrics = metrics
        return self.dang_chay, metrics


class MultiSourceConfirmation:
    """Bounded per-source confirmation; candidate selection cannot starve peers.

    Every associated current detection updates its own gate. Geometry matching
    follows the tracking-by-detection principle, without adding a heavy tracker
    dependency. This is not a full ByteTrack implementation or appearance ReID.
    """

    MAX_SOURCES = 64

    def __init__(self, giay_xac_nhan=2.0, ty_le_toi_thieu=0.6,
                 giay_nha=3.0, ban_kinh=0.22, khung_toi_thieu=6):
        self._arguments = (giay_xac_nhan, ty_le_toi_thieu, giay_nha,
                           ban_kinh, khung_toi_thieu)
        XacNhanChay(*self._arguments)  # Validate before the first candidate.
        self._next_id = 1
        self.dat_lai()

    def dat_lai(self):
        self._sources = {}
        self._previous_timestamp = None
        self._primary_id = None
        self.last_bbox = None
        self.dang_chay = False
        self._last_result = None

    @staticmethod
    def _quality(detection, heuristic):
        box, score, _ = detection
        return score * math.sqrt(box[2] * box[3]) if heuristic else score

    @staticmethod
    def _association_cost(a, b):
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        inter = max(0., min(ax+aw, bx+bw)-max(ax, bx)) * max(0., min(ay+ah, by+bh)-max(ay, by))
        overlap = inter / max(1., aw*ah+bw*bh-inter)
        distance = math.hypot(ax+aw/2-bx-bw/2, ay+ah/2-by-bh/2)
        return 1.-overlap + distance/max(20., aw, ah, bw, bh)

    def nap_many(self, detections, source_time, frame_width, heuristic_scores=False):
        now, width = float(source_time), float(frame_width)
        if not math.isfinite(now) or not math.isfinite(width) or width <= 0:
            raise ValueError('source time and frame width must be finite; width must be positive')
        reset = False
        if self._previous_timestamp is not None:
            delta = now - self._previous_timestamp
            if abs(delta) <= XacNhanChay._EPS and self._last_result is not None:
                alarm, primary, previous = self._last_result
                metrics = dict(previous, moi_xac_nhan=0, doi_muc_tieu=0,
                               reset_khoang_nguon=0, trung_moc_nguon=1)
                return alarm, primary, metrics
            if delta < 0 or delta > XacNhanChay.MAX_SOURCE_GAP + XacNhanChay._EPS:
                self.dat_lai()
                reset = True
        self._previous_timestamp = now
        previous_primary = self._primary_id
        current = []
        for detection in detections:
            try:
                raw_box, score, name = detection
                box = _valid_box(raw_box)
                score = float(score)
                if box is not None and math.isfinite(score):
                    current.append((box, score, str(name)))
            except (TypeError, ValueError, OverflowError):
                continue
        current.sort(key=lambda d: (-self._quality(d, heuristic_scores), d[0], d[2]))
        dropped = max(0, len(current)-self.MAX_SOURCES*4)
        current = current[:self.MAX_SOURCES*4]
        # Match one-to-one, never allowing a source's confirmation to be copied
        # into another candidate in the same frame.
        edges = [(self._association_cost(s['box'], d[0]), identity, i)
                 for identity, s in self._sources.items() for i, d in enumerate(current)
                 if same_source(s['box'], d[0], width)]
        assigned, used = {}, set()
        for _, identity, i in sorted(edges):
            if i not in assigned and identity not in used:
                assigned[i] = identity
                used.add(identity)
        for identity in list(self._sources):
            if identity in used:
                continue
            source = self._sources[identity]
            _, source['metrics'] = source['gate'].nap(None, now, width)
            source['current'] = False
            if not source['gate'].dang_chay and now-source['seen'] > XacNhanChay.MAX_SOURCE_GAP:
                del self._sources[identity]
        for i, detection in enumerate(current):
            identity = assigned.get(i)
            if identity is None:
                if len(self._sources) >= self.MAX_SOURCES:
                    # Prefer current observations under the resource bound;
                    # never evict a source already matched in this frame.
                    stale = [k for k in self._sources if k not in used]
                    if not stale:
                        dropped += 1
                        continue
                    victim = min(stale, key=lambda k: (self._sources[k]['gate'].dang_chay,
                                                       self._sources[k]['seen']))
                    del self._sources[victim]
                identity = self._next_id
                self._next_id += 1
                self._sources[identity] = {'gate': XacNhanChay(*self._arguments)}
            source = self._sources[identity]
            source.update(box=detection[0], score=detection[1], name=detection[2], seen=now, current=True)
            _, source['metrics'] = source['gate'].nap(detection[0], now, width)
            used.add(identity)

        active = [(k,s) for k,s in self._sources.items() if s['current']]
        confirmed = [(k,s) for k,s in active if s['gate'].dang_chay]
        alarms = [(k,s) for k,s in self._sources.items() if s['gate'].dang_chay]
        self.dang_chay = bool(alarms)
        # When only an old alarm is held, pending new sources stay orange and
        # do not become the aiming target by inheriting that global alarm.
        options = confirmed if confirmed else (active if not alarms else [])
        selected = next(((k,s) for k,s in options if k == previous_primary), None)
        if selected is None and options:
            selected = max(options, key=lambda item: self._quality(
                (item[1]['box'],item[1]['score'],item[1]['name']), heuristic_scores))
        self._primary_id = selected[0] if selected else None
        self.last_bbox = selected[1]['box'] if selected else None
        diagnostic = selected or next(((k,s) for k,s in alarms if k == previous_primary), None)
        diagnostic = diagnostic or (alarms[0] if alarms else None)
        metrics = dict(diagnostic[1]['metrics']) if diagnostic else {
            'so_mau':0,'du_mau':0,'du_gio':0,'du_ty_le':0,'ty_le_cua_so':0.,
            'giay_cua_so':0.,'gon':1,'dang_lan':0,'giay_da_bao':0.,
            'bao_giu':0,'moi_xac_nhan':0,'doi_muc_tieu':0,
            'reset_khoang_nguon':0,'trung_moc_nguon':0,'target_id':0}
        details = [{'target_id':k,'box':s['box'] if s['current'] else None,
                    'last_bbox':s['box'],'current':s['current'],'score':s['score'],
                    'confirmed':bool(s['gate'].dang_chay),'held':bool(s['gate'].dang_chay and not s['current']),
                    'samples':s['metrics']['so_mau']} for k,s in sorted(self._sources.items())]
        metrics.update(target_id=self._primary_id or 0,
            moi_xac_nhan=int(any(s['metrics']['moi_xac_nhan'] for _,s in active)),
            bao_giu=int(bool(alarms) and not confirmed),
            doi_muc_tieu=int(previous_primary is not None and self._primary_id is not None
                             and previous_primary != self._primary_id),
            reset_khoang_nguon=int(reset), trung_moc_nguon=0,
            confirmed_boxes=[s['box'] for _,s in confirmed],
            selected_confirmed=bool(selected and selected[1]['gate'].dang_chay),
            held_sources=sum(d['held'] for d in details), source_details=details,
            target_ids=[{'box':s['box'],'target_id':k} for k,s in active],
            source_count=len(self._sources), dropped_detections=dropped)
        self._last_result = (self.dang_chay, self.last_bbox, metrics)
        return self._last_result
