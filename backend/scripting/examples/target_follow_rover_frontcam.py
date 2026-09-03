"""Follower alternativo: camera frontale sola, detector ibrido, meno rumore e meno costo."""

from scripting.examples.target_follow_rover import TargetFollowRover


class TargetFollowRoverFrontCam(TargetFollowRover):
    def on_start(self):
        super().on_start()
        self.camera_priority = ["front_cam"]