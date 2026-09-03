"""Follower alternativo: palette RGB di blu ombreggiati sul raw stream."""

from scripting.examples.target_follow_rover import TargetFollowRover, _default_drone_blue_palette
from scripting.image_detectors import PaletteBlobDetector


class TargetFollowRoverPalette(TargetFollowRover):
    def on_start(self):
        super().on_start()
        target_palette = self.get_setting("target_palette_rgb", _default_drone_blue_palette())
        self.detector = PaletteBlobDetector(
            target_rgbs=target_palette,
            tolerance=self.detector_tolerance,
            min_pixels=self.detector_min_pixels,
            min_bbox_area=self.min_tracking_bbox_area,
            max_bbox_area=self.max_tracking_bbox_area,
            label='drone',
            entity_type='drone',
        )