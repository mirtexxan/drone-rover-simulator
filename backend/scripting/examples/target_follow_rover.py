"""target_follow_rover.py — Rover autonomo che segue un target visibile via raw camera stream."""

from scripting.api import RoverScript
from scripting.image_detectors import BlueDominantBlobDetector, EnsembleDetector, PaletteBlobDetector


def _default_drone_blue_palette():
    return [
        [34, 136, 204],
        [28, 112, 176],
        [20, 84, 136],
        [14, 58, 96],
    ]


class TargetFollowRover(RoverScript):
    """Follower didattico: legge pixel raw, stima bbox lato script e guida sul target."""

    def on_start(self):
        self.max_distance = self.get_float_setting("max_distance", 35.0)
        self.camera_priority = self.get_list_setting("camera_priority", ["front_cam", "up_cam"])
        self.target_bbox_area = self.get_float_setting("target_bbox_area", 0.018)
        self.stop_bbox_area = self.get_float_setting("stop_bbox_area", 0.06)
        self.max_tracking_bbox_area = self.get_float_setting("max_tracking_bbox_area", 0.18)
        self.min_tracking_bbox_area = self.get_float_setting("min_tracking_bbox_area", 0.0001)
        self.steering_gain = self.get_float_setting("steering_gain", 1.15)
        self.max_throttle = self.get_float_setting("max_throttle", 0.82)
        self.search_brake = self.get_float_setting("search_brake", 0.65)
        self.min_alignment_factor = self.get_float_setting("min_alignment_factor", 0.2)
        self.detector_width = self.get_int_setting("detector_width", 320)
        self.detector_height = self.get_int_setting("detector_height", 192)
        self.detector_tolerance = self.get_int_setting("detector_tolerance", 28)
        self.detector_min_pixels = self.get_int_setting("detector_min_pixels", 4)
        self.detector_update_interval = max(0.05, self.get_float_setting("detector_interval", 0.12))
        target_palette = self.get_setting("target_palette_rgb", _default_drone_blue_palette())
        self.detector = EnsembleDetector([
            PaletteBlobDetector(
                target_rgbs=target_palette,
                tolerance=self.detector_tolerance,
                min_pixels=self.detector_min_pixels,
                min_bbox_area=self.min_tracking_bbox_area,
                max_bbox_area=self.max_tracking_bbox_area,
                label='drone',
                entity_type='drone',
            ),
            BlueDominantBlobDetector(
                min_pixels=self.detector_min_pixels,
                min_bbox_area=self.min_tracking_bbox_area,
                max_bbox_area=self.max_tracking_bbox_area,
                label='drone',
                entity_type='drone',
            ),
        ])
        self._empty_camera_detections = {camera_id: [] for camera_id in self.camera_priority}

    def on_update(self, dt):
        camera_detections = self.scan_cameras_with_cached_detector(
            self.camera_priority,
            self.detector,
            interval=self.detector_update_interval,
            width=self.detector_width,
            height=self.detector_height,
            cache_key="target_follow_rover.scan",
            default_on_error=self._empty_camera_detections,
        )

        self._publish_camera_detections(camera_detections)

        detection = self._select_target_detection(camera_detections)
        if detection is None:
            self._stop_tracking()
            return

        self._drive_toward_detection(detection)

    def _publish_camera_detections(self, camera_detections):
        for camera_id, detections in camera_detections.items():
            self.publish_camera_overlay(camera_id, detections, processor='script_cv.vehicle_bboxes')

    def _select_target_detection(self, camera_detections):
        for camera_id in self.camera_priority:
            detections = camera_detections.get(camera_id, [])
            ranked = [
                detection for detection in detections
                if self.min_tracking_bbox_area <= self.get_bbox_area(detection) <= self.max_tracking_bbox_area
            ]
            any_drone = self.select_detection(ranked, entity_type='drone', prefer='highest_confidence')
            if any_drone is not None:
                return any_drone

        return None

    def _drive_toward_detection(self, detection):
        command = self.drive_toward_detection(
            detection,
            steering_gain=self.steering_gain,
            target_bbox_area=self.target_bbox_area,
            stop_bbox_area=self.stop_bbox_area,
            max_throttle=self.max_throttle,
            search_brake=self.search_brake,
            min_alignment_factor=self.min_alignment_factor,
            min_vertical_factor=0.55,
        )
        if command["stopped"]:
            return

    def _stop_tracking(self):
        self.clear_debug_vector()
        self.set_throttle(0.0)
        self.set_steering(0.0)
        self.set_brake(self.search_brake)

    def on_collision(self, other_id, collision_info):
        self.set_throttle(0.0)
        self.set_brake(1.0)