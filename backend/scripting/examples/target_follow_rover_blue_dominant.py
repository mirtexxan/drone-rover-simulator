"""Follower alternativo: blob blu dominanti robusti a shading e luce."""

from scripting.examples.target_follow_rover import TargetFollowRover
from scripting.image_detectors import BlueDominantBlobDetector


class TargetFollowRoverBlueDominant(TargetFollowRover):
    def on_start(self):
        super().on_start()
        self.detector = BlueDominantBlobDetector(
            min_pixels=self.detector_min_pixels,
            min_bbox_area=self.min_tracking_bbox_area,
            max_bbox_area=self.max_tracking_bbox_area,
            label='drone',
            entity_type='drone',
        )