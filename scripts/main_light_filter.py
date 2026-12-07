"""Suppress periodic light bands in the D415 color frames."""
from collections import deque

import cv2
import numpy as np


class MainLightFilter:
    def __init__(self):
        self.history = deque(maxlen=24)
        self.average = None
        self.profile = None
        self.previous_guide = None
        self.flow = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST)
        self.flow.setFinestScale(0)
        self.grid = None
        self.tile_reference = None

    def apply(self, image):
        h, w = image.shape[:2]
        small = cv2.resize(image, (w // 4, h // 4), interpolation=cv2.INTER_AREA)
        row = small.mean(axis=1, dtype=np.float32)
        tiles = cv2.resize(small, (max(16, w // 16), small.shape[0]), interpolation=cv2.INTER_AREA).astype(np.float32)
        if self.tile_reference is None:
            self.tile_reference = tiles.copy()
        self.tile_reference += 0.065 * (tiles - self.tile_reference)
        if self.average is None:
            self.average = image.astype(np.float32)
            self.profile = row.copy()

        # Use exposure phases from the actual feed. The lamp and the frame clock
        # can drift, so a fixed number of frames doesn't define one cycle.
        self.profile += 0.09 * (row - self.profile)
        gain = (self.profile + 1) / (row + 1)
        gain = cv2.resize(gain[:, None, :], (1, h), interpolation=cv2.INTER_LINEAR)
        gain = np.clip(gain, 0.25, 5)
        current = np.empty_like(self.average)
        np.multiply(image, gain, out=current)
        np.clip(current, 0, 255, out=current)

        if len(self.history) >= 6:
            phases = np.stack([p for p, _ in self.history])
            error = np.mean(np.abs(phases - row), axis=(1, 2))
            nearest = np.argsort(error)[:2]
            errors = []
            for i in nearest:
                past_row, past_small = self.history[i]
                scaled = np.clip(past_small * ((row + 1)/(past_row + 1))[:, None, :], 0, 255)
                errors.append(np.max(np.abs(small - scaled), axis=2))
            change = cv2.blur(np.minimum(errors[0], errors[1]), (3, 3))
            change = cv2.dilate(change, np.ones((3, 3), np.uint8))
            # In stationary areas, successive phases give a steady picture.
            # Where something moves, use the latest exposure immediately.
            moving = cv2.resize(np.clip((change - 9) / 15, 0, 1), (w, h))
            # Track the previous exposure into the current frame. Comparing at
            # the same screen coordinate mixes different surfaces during motion.
            # Estimate illumination near a moving surface from the stationary
            # pixels to either side of it, on the same sensor rows.
            weight = cv2.resize(np.clip((20-change)/12, 0, 1), (tiles.shape[1], tiles.shape[0]))
            weight = weight[:, :, None]
            def surround(values):
                return cv2.GaussianBlur(values, (0, 3), sigmaX=max(2,w/105), sigmaY=0.65)
            numerator = surround(self.tile_reference * weight)
            denominator = surround(tiles * weight)
            fallback = (self.profile + 1) / (row + 1)
            local_gain = (numerator + 3*fallback[:, None, :]) / (denominator + 3)
            local_gain = fallback[:, None, :] + (local_gain - fallback[:, None, :]) * (1-weight)
            current = cv2.multiply(image, cv2.resize(local_gain.clip(0.25, 5), (w,h)), dtype=cv2.CV_32F)
            np.clip(current, 0, 255, out=current)
            guide = self.make_guide(current, small.shape[:2])
            if self.previous_guide is not None and np.mean(change > 9) > 0.003:
                flow = self.flow.calc(guide, self.previous_guide, None)
                sh, sw = guide.shape
                if self.grid is None:
                    self.grid = np.dstack(np.meshgrid(np.arange(w, dtype=np.float32),
                                                       np.arange(h, dtype=np.float32)))
                delta = cv2.resize(flow, (w,h))
                delta *= (w/sw, h/sh)
                warped = cv2.remap(self.average, self.grid + delta, None, cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_REPLICATE)
                # Only borrow history where the matched neighborhood still
                # resembles the new exposure. Revealed edges use current detail.
                warped_small = cv2.resize(warped, (sw, sh), interpolation=cv2.INTER_AREA)
                cur_small = cv2.resize(current, (sw, sh), interpolation=cv2.INTER_AREA)
                mismatch = np.mean(np.abs(cur_small - warped_small), axis=2)
                trust = cv2.resize(np.clip((55 - mismatch) / 28, 0, 1), (w,h))
                mix = (moving * trust)[:, :, None]
                self.average += mix * (warped - self.average)
                alpha = 0.065 + moving * (0.935 - 0.78 * trust)
            else:
                alpha = 0.065 + 0.935 * moving
            self.average += alpha[:, :, None] * (current - self.average)
            self.previous_guide = guide
        else:
            self.average += (current - self.average) / (len(self.history) + 1)
        self.history.append((row, small))
        return cv2.convertScaleAbs(self.average)


    @staticmethod
    def make_guide(image, size):
        h, w = size
        reduced = cv2.resize(image, (w,h), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(reduced, cv2.COLOR_BGR2GRAY)
        # Local contrast keeps the flow estimator focused on object edges.
        detail = gray - cv2.GaussianBlur(gray, (0,0), 3)
        return np.clip(0.3 * gray + 1.8 * detail + 85, 0, 255).astype(np.uint8)
