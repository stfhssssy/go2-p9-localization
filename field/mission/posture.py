"""Confirm one Go2 Sit/RiseSit cycle using advancing Sport feedback samples."""
from dataclasses import dataclass
import math

SIT = 1009
RISE_SIT = 1010
SITTING_MODE = 10
STANDING_MODES = (0, 1, 3)  # default stand, balance stand, locomotion
MAX_SAMPLE_GAP = .5
HOLD_SECONDS = 2.0
STAND_SETTLE_SECONDS = .35
ACTION_TIMEOUT = 12.0


@dataclass(frozen=True)
class SportSample:
    stamp_ns: int
    received: float
    mode: int
    height: float
    pitch: float
    speed: float
    angular_speed: float
    error_code: int = 0

    def still(self):
        return self.speed <= .07 and self.angular_speed <= .15


class Posture:
    def __init__(self):
        self.latest = None
        self.phase = None
        self.baseline = None
        self.stable_since = None
        self.deadline = 0.
        self.fault = None

    def observe(self, sample):
        if self.fault:
            return
        if sample.error_code:
            self.fault = f'Sport state error {sample.error_code}'
            return
        if not all(math.isfinite(v) for v in (sample.height, sample.pitch, sample.speed, sample.angular_speed)):
            self.fault = 'Nonfinite Sport posture feedback'
            return
        previous = self.latest
        if previous:
            delta = sample.stamp_ns - previous.stamp_ns
            if delta < 0:
                self.fault = 'Sport state clock moved backwards'
                return
            if delta == 0:
                return
            if delta > MAX_SAMPLE_GAP*1e9 or sample.received-previous.received > MAX_SAMPLE_GAP:
                self.stable_since = None
        self.latest = sample
        if self.phase is None:
            return
        # A mode change can precede the physical motion. Compare measured pitch
        # or height to the standing pose recorded immediately before this Sit.
        lower = self.baseline.height-sample.height >= .04
        tilted = abs(self.baseline.pitch-sample.pitch) >= .15
        if self.phase == SIT:
            matches = sample.mode == SITTING_MODE and (lower or tilted)
        else:
            matches = (sample.mode in STANDING_MODES and
                       abs(self.baseline.height-sample.height) < .04 and not tilted)
        if matches and sample.still():
            if (self.stable_since is None or abs(sample.height-self.stable_since.height) > .015
                    or abs(sample.pitch-self.stable_since.pitch) > .04):
                self.stable_since = sample
        else:
            self.stable_since = None

    def fresh(self, now):
        return self.latest is not None and not self.fault and now-self.latest.received <= MAX_SAMPLE_GAP

    def standing_still(self, now):
        return (self.fresh(now) and self.latest.mode in STANDING_MODES
                and self.latest.height > 0 and self.latest.still())

    def begin(self, action, now):
        if action == SIT:
            self.baseline = self.latest
        self.phase = action
        self.stable_since = None
        self.deadline = now + ACTION_TIMEOUT

    def stable_seconds(self):
        if self.stable_since is None:
            return 0.
        return min(self.latest.received-self.stable_since.received,
                   (self.latest.stamp_ns-self.stable_since.stamp_ns)*1e-9)
