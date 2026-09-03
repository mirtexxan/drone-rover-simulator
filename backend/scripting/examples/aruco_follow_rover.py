"""Rover che segue un marker ArUco visto dalla camera alta e aggira gli ostacoli."""

from scripting.api import RoverScript


class ArucoFollowRover(RoverScript):
    def on_start(self):
        self.camera_id = self.get_setting("camera_id", "up_cam")
        self.target_vehicle_id = self.get_setting("target_vehicle_id", "aruco_target_1")
        configured_marker_id = self.get_setting("target_marker_id", None)
        if configured_marker_id is None:
            self.target_marker_id = self._resolve_target_marker_id()
        else:
            self.target_marker_id = int(configured_marker_id)

        self.detector_width = self.get_int_setting("detector_width", 320)
        self.detector_height = self.get_int_setting("detector_height", 240)
        self.detector_interval = max(0.05, self.get_float_setting("detector_interval", 0.12))
        self.target_bbox_area = self.get_float_setting("target_bbox_area", 0.022)
        self.stop_bbox_area = self.get_float_setting("stop_bbox_area", 0.065)
        self.steering_gain = self.get_float_setting("steering_gain", 1.3)
        self.max_throttle = self.get_float_setting("max_throttle", 0.72)
        self.search_throttle = self.get_float_setting("search_throttle", 0.16)
        self.search_steering = self.get_float_setting("search_steering", 0.38)
        self.search_brake = self.get_float_setting("search_brake", 0.5)
        self.min_alignment_factor = self.get_float_setting("min_alignment_factor", 0.2)
        self.front_proximity_ids = self.get_list_setting(
            "front_proximity_ids",
            ["front_left_proximity", "front_center_proximity", "front_right_proximity"],
        )
        self.avoid_distance = self.get_float_setting("avoid_distance", 0.95)
        self.clear_distance = self.get_float_setting("clear_distance", 1.35)
        self.avoid_throttle = self.get_float_setting("avoid_throttle", 0.24)
        self.avoid_steering = self.get_float_setting("avoid_steering", 0.92)
        self.reverse_throttle = self.get_float_setting("reverse_throttle", -0.3)
        self.reverse_duration = self.get_float_setting("reverse_duration", 0.28)
        self.avoid_min_duration = self.get_float_setting("avoid_min_duration", 0.55)
        self.avoid_max_duration = self.get_float_setting("avoid_max_duration", 2.4)

        self._last_target_offset = 0.0
        self._search_direction = 1.0
        self._reverse_time_left = 0.0
        self._avoid_time = 0.0
        self._avoid_direction = 1.0
        self._avoid_active = False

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
                "mode": "follow_rover",
                "target_vehicle_id": self.target_vehicle_id,
            },
            cache_key=f"aruco_follow_rover:{self.camera_id}",
            default_on_error=[],
        )
        target = self.select_detection(
            detections,
            camera_id=self.camera_id,
            predicate=lambda detection: int(detection.get("marker_id", -1)) == self.target_marker_id,
            prefer="largest",
        )
        if target is not None:
            self._last_target_offset = self.get_detection_summary(target)["horizontal_offset"]

        obstacle_ahead, obstacle_state = self._sense_obstacle_ahead()

        if self._reverse_time_left > 0.0:
            self._update_reverse(dt)
            return

        if obstacle_ahead and (self._avoid_active or target is not None):
            self._start_avoidance(obstacle_state, target)

        if self._avoid_active:
            self._update_avoidance(dt, obstacle_state, target)
            return

        if target is None:
            self._search_target()
            return

        self.drive_toward_detection(
            target,
            steering_gain=self.steering_gain,
            target_bbox_area=self.target_bbox_area,
            stop_bbox_area=self.stop_bbox_area,
            max_throttle=self.max_throttle,
            search_brake=self.search_brake,
            min_alignment_factor=self.min_alignment_factor,
            min_vertical_factor=0.75,
        )

    def _sense_obstacle_ahead(self):
        default_reading = {"distance": 999.0, "hit": False}
        readings = []
        for sensor_id in self.front_proximity_ids[:3]:
            if self.has_sensor(sensor_id):
                readings.append(self.read_proximity_sensor(sensor_id))
            else:
                readings.append(default_reading)
        while len(readings) < 3:
            readings.append(default_reading)

        state = {
            "left_distance": float(readings[0].get("distance", 999.0)),
            "center_distance": float(readings[1].get("distance", 999.0)),
            "right_distance": float(readings[2].get("distance", 999.0)),
        }
        obstacle_ahead = (
            state["center_distance"] < self.avoid_distance or
            min(state.values()) < self.avoid_distance * 0.92
        )
        return obstacle_ahead, state

    def _choose_avoid_direction(self, obstacle_state, target):
        if target is not None:
            offset = self.get_detection_summary(target)["horizontal_offset"]
            desired_direction = 1.0 if offset >= 0.0 else -1.0
            if desired_direction > 0.0 and obstacle_state["right_distance"] >= obstacle_state["left_distance"] * 0.75:
                return 1.0
            if desired_direction < 0.0 and obstacle_state["left_distance"] >= obstacle_state["right_distance"] * 0.75:
                return -1.0

        if obstacle_state["left_distance"] < obstacle_state["right_distance"]:
            return 1.0
        if obstacle_state["right_distance"] < obstacle_state["left_distance"]:
            return -1.0
        return 1.0 if self._last_target_offset >= 0.0 else -1.0

    def _start_avoidance(self, obstacle_state, target):
        self._avoid_active = True
        self._avoid_time = 0.0
        self._avoid_direction = self._choose_avoid_direction(obstacle_state, target)

    def _update_reverse(self, dt):
        self._reverse_time_left = max(0.0, self._reverse_time_left - dt)
        self.set_throttle(self.reverse_throttle)
        self.set_steering(-self._avoid_direction * 0.35)
        self.set_brake(0.0)
        self.set_debug_vector([
            -self._avoid_direction * 0.8,
            0.0,
            -self.reverse_throttle * 2.2,
        ], frame="local", source_camera=self.camera_id)

    def _update_avoidance(self, dt, obstacle_state, target):
        self._avoid_time += dt
        if self._avoid_direction == 0.0:
            self._avoid_direction = self._choose_avoid_direction(obstacle_state, target)

        throttle = self.avoid_throttle
        if obstacle_state["center_distance"] < self.avoid_distance * 0.7:
            throttle *= 0.72

        self.set_throttle(throttle)
        self.set_steering(self._avoid_direction * self.avoid_steering)
        self.set_brake(0.0)
        self.set_debug_vector([
            self._avoid_direction * 1.6,
            0.0,
            -throttle * 2.4,
        ], frame="local", source_camera=self.camera_id)

        front_clear = obstacle_state["center_distance"] >= self.clear_distance
        side_clear = min(obstacle_state["left_distance"], obstacle_state["right_distance"]) >= self.avoid_distance * 0.95
        if self._avoid_time >= self.avoid_min_duration and front_clear and side_clear:
            self._avoid_active = False
            self._avoid_time = 0.0
        elif self._avoid_time >= self.avoid_max_duration:
            self._avoid_active = False
            self._avoid_time = 0.0

    def _search_target(self):
        self._search_direction = 1.0 if self._last_target_offset >= 0.0 else -1.0
        self.set_throttle(self.search_throttle)
        self.set_steering(self.search_steering * self._search_direction)
        self.set_brake(0.0)
        self.set_debug_vector([
            self._search_direction * 1.0,
            0.0,
            -self.search_throttle * 2.0,
        ], frame="local", source_camera=self.camera_id)

    def on_collision(self, other_id, collision_info):
        self._avoid_direction = 1.0 if self._last_target_offset >= 0.0 else -1.0
        self._reverse_time_left = self.reverse_duration
        self._avoid_active = True
        self._avoid_time = 0.0