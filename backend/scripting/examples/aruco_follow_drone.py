"""Drone follower basato su marker ArUco letti dal raw camera stream."""

from scripting.api import DroneScript


class ArucoFollowDrone(DroneScript):
    def on_start(self):
        self.target_vehicle_id = self.get_setting("target_vehicle_id", "aruco_target_1")
        configured_marker_id = self.get_setting("target_marker_id", None)
        if configured_marker_id is None:
            self.target_marker_id = self._resolve_target_marker_id()
        else:
            self.target_marker_id = int(configured_marker_id)
        self.search_yaw_rate = self.get_float_setting("search_yaw_rate", 0.16)
        self.search_activation_delay = self.get_float_setting("search_activation_delay", 0.65)
        self.forward_gain = self.get_float_setting("forward_gain", 26.0)
        self.yaw_gain = self.get_float_setting("yaw_gain", 0.9)
        self.vertical_gain = self.get_float_setting("vertical_gain", 0.7)
        self.target_bbox_area = self.get_float_setting("target_bbox_area", 0.045)
        self.stop_bbox_area = self.get_float_setting("stop_bbox_area", 0.08)
        self.cruise_altitude = self.get_float_setting("cruise_altitude", 2.2)
        self.altitude_gain = self.get_float_setting("altitude_gain", 0.35)
        self.detector_width = self.get_int_setting("detector_width", 320)
        self.detector_height = self.get_int_setting("detector_height", 240)
        self.detector_interval = max(0.05, self.get_float_setting("detector_interval", 0.5))
        self.camera_id = self.get_setting("camera_id", "front_cam")
        self._time_since_target = 1e9

    def _resolve_target_marker_id(self) -> int:
        target_vehicle = self.get_scene_vehicle_info(self.target_vehicle_id)
        target_config = (target_vehicle or {}).get("config") or {}
        marker_id = target_config.get("aruco_id")
        if marker_id is not None:
            return int(marker_id)
        return 21

    def on_update(self, dt):
        detections = self.find_aruco_markers(
            self.camera_id,
            interval=self.detector_interval,
            width=self.detector_width,
            height=self.detector_height,
            target_marker_id=self.target_marker_id,
            overlay=True,
            overlay_processor="script_cv.aruco",
            overlay_meta={
                "mode": "follow",
                "target_vehicle_id": self.target_vehicle_id,
            },
            cache_key=f"aruco_follow:{self.camera_id}",
            default_on_error=[],
        )

        target = self.select_detection(
            detections,
            camera_id=self.camera_id,
            predicate=lambda detection: int(detection.get("marker_id", -1)) == self.target_marker_id,
            prefer="largest",
        )
        if target is None:
            self._time_since_target += dt
            self.move_forward(0.0)
            self.move_right(0.0)
            self.rotate(self.search_yaw_rate if self._time_since_target >= self.search_activation_delay else 0.0)
            self.hold_altitude(
                self.cruise_altitude,
                gain=self.altitude_gain,
                max_ascend=0.4,
                max_descend=0.4,
                deadband=0.08,
            )
            self.set_debug_vector([0.8, 0.0, 0.0], frame="local", source_camera=self.camera_id)
            return

        self._time_since_target = 0.0
        self.fly_toward_detection(
            target,
            yaw_gain=self.yaw_gain,
            forward_gain=self.forward_gain,
            vertical_gain=self.vertical_gain,
            target_bbox_area=self.target_bbox_area,
            stop_bbox_area=self.stop_bbox_area,
            target_altitude=self.cruise_altitude,
            altitude_gain=self.altitude_gain,
            altitude_deadband=0.08,
            max_yaw=0.75,
            max_forward=0.85,
            max_thrust=0.55,
        )

    def on_collision(self, other_id, collision_info):
        self.stop()
        self.set_thrust(0.0)