"""Follow one confirmed fire in the robot's combined detector."""
import math
from dataclasses import replace

import cv2
import numpy as np
from app_xe.nhan_dien import BoNhanDien
from fire_confirmation import same_source
from fire_fusion import DecisionTreeFusion
from test_lua import la_lua


def center_distance(a, b):
    return math.hypot(a[0] - b[0] + (a[2] - b[2]) / 2,
                      a[1] - b[1] + (a[3] - b[3]) / 2)


class RobotFireFusion(DecisionTreeFusion):
    # Timed from a confirmed observation by the full-frame detector.
    LOCK_SECONDS = 2.5
    CROP_PAIR_SECONDS = .45

    def __init__(self, yolo, fire_classes, **thresholds):
        self.yolo, self.fire_classes = yolo, fire_classes
        super().__init__(**thresholds)

    def dat_lai(self):
        super().dat_lai()
        self.anchor = None
        self.full_time = None
        self.full_boxes = ()
        self.crop_observation = None
        self.weak_patch = None
        self.reacquire_samples = []

    def matched(self, box, width):
        return (center_distance(box, self.anchor) <= .12 * width
                and same_source(self.anchor, box, width))

    def confirm(self, result):
        if result.canh != "stable":
            self.reacquire_samples.clear()
            return result
        if result.trang_thai == 2:
            if result.hop_tot in self.full_boxes:
                self.anchor, self.full_time = result.hop_tot, result.giay_nguon
            self.reacquire_samples.clear()
            return result
        if not self.anchor:
            return result
        # A camera move restarts the full detector's two-second confirmation.
        # Reacquire only the same recently confirmed region on three qualified
        # full-frame observations. Reacquisition cannot extend the lock lifetime.
        observations = [h for h in result.hop_lua if h.hop in self.full_boxes
                        and h.diem >= self.normal_threshold and self.matched(h.hop, result.rong)]
        if not observations:
            self.reacquire_samples.clear()
            return result
        current = min(observations, key=lambda h: center_distance(h.hop, self.anchor))
        history = self.reacquire_samples
        if history and (not 0 < result.giay_nguon - history[-1][0] <= self.CROP_PAIR_SECONDS
                        or not same_source(history[-1][1], current.hop, result.rong)):
            history.clear()
        history.append((result.giay_nguon, current.hop))
        # At high FPS retain the full time window regardless of sample count.
        while history and result.giay_nguon - history[0][0] > .7:
            history.pop(0)
        if len(history) >= 3 and result.giay_nguon - history[0][0] >= .25:
            return replace(result, trang_thai=2, hop_tot=current.hop, do_tin=current.diem,
                           target_id=current.target_id)
        return result

    def crop_detection(self, image):
        height, width = image.shape[:2]
        x, y, w, h = self.anchor
        # Keep context around the flame. The crop is searched on this frame only.
        side = min(max(width * .50, 2.5 * max(w, h)), width, height)
        size = max(1, int(side))
        x0 = max(0, min(width - size, round(x + w / 2 - size / 2)))
        y0 = max(0, min(height - size, round(y + h / 2 - size / 2)))
        detections, _ = self.yolo.tim(image[y0:y0+size, x0:x0+size], nguong=self.normal_threshold)
        nearby = []
        for (cx, cy, cw, ch), score, name in detections:
            box = (x0 + cx, y0 + cy, cw, ch)
            if (score >= self.normal_threshold and la_lua(name, self.fire_classes)
                    and self.matched(box, width) and self._local_color(image, box)["compatible"]):
                nearby.append((box, score, name))
        return min(nearby, key=lambda d: center_distance(d[0], self.anchor), default=None)

    def bright_target(self, image, decisions):
        # A white-hot center can have too little HSV contrast for the normal
        # color check. This path is available only during the bounded lock.
        weak = [d for d in decisions if not d["qualified"] and d["score"] >= self.low_threshold
                and d["reason"] in ("weak_missing_current_dynamic_color", "normal_missing_support")
                and self.matched(d["box"], image.shape[1])]
        previous, self.weak_patch = self.weak_patch, None
        if not weak:
            return None
        d = min(weak, key=lambda item: center_distance(item["box"], self.anchor))
        x, y, w, h = map(int, d["box"])
        if min(w, h) < 6:
            return None
        patch = image[y:y+h, x:x+w]
        hue, sat, value = cv2.split(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV))
        white = (sat <= 45) & (value >= 230)
        warm = (hue >= 5) & (hue <= 40) & (sat >= 75) & (value >= 170)
        adjacent = warm & (cv2.dilate(white.astype(np.uint8), None, iterations=2) > 0)
        if white.mean() < .10 or warm.mean() < .03 or np.count_nonzero(adjacent) < max(6, .006*w*h):
            return None
        # Compare identical image coordinates so detector-box jitter cannot
        # make an unchanging painted object look like a flickering flame.
        ax, ay, aw, ah = map(int, self.anchor)
        gray = cv2.cvtColor(image[ay:ay+ah, ax:ax+aw], cv2.COLOR_BGR2GRAY)
        self.weak_patch = cv2.resize(gray, (20, 20), interpolation=cv2.INTER_AREA)
        if previous is None or cv2.absdiff(previous, self.weak_patch).mean() < 2.5:
            return None
        return tuple(d["box"]), d["score"], self.fire_classes[0]

    def tim(self, image, detections, color, source_time):
        current, diag = super().tim(image, detections, color, source_time)
        self.full_boxes = ()
        if diag.get("duplicate_source"):
            return [], diag
        if diag.get("reset_source"):
            self.anchor = self.full_time = self.crop_observation = None
        if not self.anchor:
            self.full_boxes = tuple(d[0] for d in current)
            return current, diag
        nearby = [d for d in current if self.matched(d[0], image.shape[1])]
        self.full_boxes = tuple(d[0] for d in nearby)
        for decision in diag["decisions"]:
            if decision["qualified"] and tuple(decision["box"]) not in self.full_boxes:
                decision.update(qualified=False, reason="different_target")
                diag["pending_boxes"].append(dict(box=decision["box"], score=decision["score"],
                                                  origin="yolo", reason="different_target"))
        diag["qualified_count"] = len(nearby)
        if nearby:
            # Ignore a distant competing source even if its confidence is higher.
            self.crop_observation = self.weak_patch = None
            return nearby, diag
        if diag["scene"]["status"] != "stable":
            self.crop_observation = self.weak_patch = None
            return [], diag
        bright = self.bright_target(image, diag["decisions"])
        candidate = bright or self.crop_detection(image)
        previous = self.crop_observation
        self.crop_observation = (source_time, candidate[0]) if candidate else None
        if (not candidate or not previous or not 0 < source_time - previous[0] <= self.CROP_PAIR_SECONDS
                or not same_source(previous[1], candidate[0], image.shape[1])):
            return [], diag
        # Both boxes came from distinct current model inferences. This observation
        # still passes through the detector's normal per-source time confirmation.
        box, score, _ = candidate
        decision = next((d for d in diag["decisions"] if tuple(d["box"]) == box), None)
        if decision is None:
            decision = dict(box=list(box))
            diag["decisions"].append(decision)
        decision.update(score=score, qualified=True, branch="bright_yolo" if bright else "local_yolo",
                        reason="two_current_local_observations")
        diag["pending_boxes"] = [p for p in diag["pending_boxes"] if tuple(p["box"]) != box]
        diag["qualified_count"] = 1
        return [candidate], diag


class BoNhanDienXe(BoNhanDien):
    def _tao_cay(self):
        normal = self.loc_yolo.nguong
        return RobotFireFusion(self.loc_yolo, self.tap_lop,
                               low_threshold=min(float(self.ch["nguong_yeu"]), normal),
                               normal_threshold=normal,
                               strong_threshold=max(float(self.ch["nguong_manh"]), normal))

    def _xu_ly(self, image, seq, source_time):
        tree = self.cay
        if tree and tree.full_time is not None and source_time - tree.full_time > tree.LOCK_SECONDS:
            tree.dat_lai()
            self.xac_nhan.dat_lai()
            self.ngam.dat_lai()
        result = super()._xu_ly(image, seq, source_time)
        if tree and not result.trung_khung:
            return tree.confirm(result)
        return result
