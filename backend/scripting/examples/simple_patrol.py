"""simple_patrol.py - Drone autonomo che pattuglia in circuito continuo."""

from scripting.api import DroneScript
from scripting.image_detectors import ColorBlobDetector


class SimplePatrol(DroneScript):
    """Decollo, tratte rettilinee e svolte regolari senza dipendere dalla scena."""

    def on_start(self):
        self.target_altitude = self.get_float_setting("target_altitude", 3.0)
        self.cruise_speed = self.get_float_setting("cruise_speed", 0.58)
        self.turn_rate = self.get_float_setting("turn_rate", 0.62)
        self.leg_duration = self.get_float_setting("leg_duration", 2.8)
        self.turn_angle = self.get_float_setting("turn_angle", 88.0)
        self.turn_tolerance = self.get_float_setting("turn_tolerance", 5.0)
        self.avoid_distance = self.get_float_setting("avoid_distance", 1.8)
        self.clear_distance = self.get_float_setting("clear_distance", 2.4)
        self.avoid_turn_rate = self.get_float_setting("avoid_turn_rate", 0.82)
        self.avoid_forward_speed = self.get_float_setting("avoid_forward_speed", 0.18)
        self.camera_track_gain = self.get_float_setting("camera_track_gain", 0.24)
        self.detector_width = int(self.get_float_setting("detector_width", 96))
        self.detector_height = int(self.get_float_setting("detector_height", 72))
        self.detector_tolerance = int(self.get_float_setting("detector_tolerance", 28))
        self.detector_min_pixels = int(self.get_float_setting("detector_min_pixels", 10))
        self.detector_update_interval = max(0.05, self.get_float_setting("detector_interval", 0.15))
        target_color_rgb = self.get_list_setting("target_color_rgb", [34, 136, 204])
        self.detector = ColorBlobDetector(
            target_rgb=target_color_rgb,
            tolerance=self.detector_tolerance,
            min_pixels=self.detector_min_pixels,
            label='drone',
            entity_type='drone',
        )
        self.front_proximity_ids = self.get_list_setting(
            "front_proximity_ids",
            ["front_left_proximity", "front_center_proximity", "front_right_proximity"],
        )
        self.phase = "takeoff"
        self.phase_started_at = 0.0
        self.turn_started_heading = 0.0
        self.legs_completed = 0
        self.avoid_turn_direction = 1.0

        print("[Patrol] Missione di pattugliamento avviata!")

    def on_update(self, dt):
        altitude = self.read_altimeter()
        yaw = self._read_yaw()
        phase_time = self.get_elapsed_time() - self.phase_started_at

        if self.phase == "takeoff":
            self.move_forward(0.0)
            self.rotate(0.0)
            self._hold_altitude(altitude, strong=True)
            if altitude >= self.target_altitude - 0.15:
                self._set_phase("stabilize")
                print(f"[Patrol] Altitudine raggiunta: {altitude:.1f}m, stabilizzazione...")
            self._publish_debug_vector(0.0, 0.0)
            return

        if self.phase == "stabilize":
            self.move_forward(0.0)
            self.rotate(0.0)
            self._hold_altitude(altitude)
            self._publish_debug_vector(0.0, 0.0)
            if phase_time >= 0.45:
                self._set_phase("forward_leg")
                print("[Patrol] Inizio circuito di pattugliamento")
            return

        self._hold_altitude(altitude)

        obstacle_ahead, obstacle_state = self._sense_obstacle_ahead()
        if obstacle_ahead and self.phase != "avoid_obstacle":
            self.avoid_turn_direction = self._choose_avoid_direction(obstacle_state)
            self._set_phase("avoid_obstacle")

        if self.phase == "avoid_obstacle":
            self.move_forward(self.avoid_forward_speed)
            self.rotate(self.avoid_turn_rate * self.avoid_turn_direction)
            self._publish_debug_vector(self.avoid_forward_speed, self.avoid_turn_rate * self.avoid_turn_direction)
            if obstacle_state["center_distance"] >= self.clear_distance:
                self._set_phase("forward_leg")
            return

        if self.phase == "forward_leg":
            self.move_forward(self.cruise_speed)
            yaw_correction = self._camera_reacquisition_yaw()
            self.rotate(yaw_correction)
            self._publish_debug_vector(self.cruise_speed, yaw_correction)
            if phase_time >= self.leg_duration:
                self.turn_started_heading = yaw
                self._set_phase("turn_right")

        elif self.phase == "turn_right":
            self.move_forward(0.12)
            self.rotate(self.turn_rate)
            self._publish_debug_vector(0.12, self.turn_rate)
            turned = abs(self._angle_delta(yaw, self.turn_started_heading))
            if turned >= self.turn_angle - self.turn_tolerance:
                self.legs_completed = (self.legs_completed + 1) % 4
                self._set_phase("forward_leg")
                print(f"[Patrol] Svolta completata, lato {self.legs_completed + 1}/4")

    def _set_phase(self, phase):
        self.phase = phase
        self.phase_started_at = self.get_elapsed_time()

    def _hold_altitude(self, altitude, strong=False):
        error = self.target_altitude - altitude
        gain = 0.55 if strong else 0.4
        thrust = max(-0.45, min(0.55, error * gain))
        if abs(error) < 0.08:
            thrust = 0.0
        self.set_thrust(thrust)

    def _read_yaw(self):
        _, yaw, _ = self.read_orientation_sensor()
        return ((yaw + 180.0) % 360.0) - 180.0

    def _sense_obstacle_ahead(self):
        default_reading = {"distance": 999.0, "hit": False}
        left = self.read_proximity_sensor(self.front_proximity_ids[0]) if len(self.front_proximity_ids) > 0 and self.has_sensor(self.front_proximity_ids[0]) else default_reading
        center = self.read_proximity_sensor(self.front_proximity_ids[1]) if len(self.front_proximity_ids) > 1 and self.has_sensor(self.front_proximity_ids[1]) else default_reading
        right = self.read_proximity_sensor(self.front_proximity_ids[2]) if len(self.front_proximity_ids) > 2 and self.has_sensor(self.front_proximity_ids[2]) else default_reading

        state = {
            "left_distance": float(left.get("distance", 999.0)),
            "center_distance": float(center.get("distance", 999.0)),
            "right_distance": float(right.get("distance", 999.0)),
        }
        obstacle_ahead = state["center_distance"] < self.avoid_distance or min(state.values()) < self.avoid_distance * 0.9
        return obstacle_ahead, state

    def _choose_avoid_direction(self, obstacle_state):
        if obstacle_state["left_distance"] < obstacle_state["right_distance"]:
            return 1.0
        if obstacle_state["right_distance"] < obstacle_state["left_distance"]:
            return -1.0
        return 1.0

    def _camera_reacquisition_yaw(self):
        if not self.has_sensor("front_cam"):
            return 0.0
        detections = self.detect_objects_with_cached_detector(
            "front_cam",
            self.detector,
            interval=self.detector_update_interval,
            width=self.detector_width,
            height=self.detector_height,
            cache_key="simple_patrol.front_cam",
            default_on_error=[],
        )
        if not detections:
            return 0.0
        center_offset_x, _ = self.get_bbox_center_offset(detections[0])
        return max(-0.22, min(0.22, center_offset_x * self.camera_track_gain))

    def _angle_delta(self, current, reference):
        delta = current - reference
        return ((delta + 180.0) % 360.0) - 180.0

    def _publish_debug_vector(self, forward, yaw_rate):
        self.set_debug_vector([
            0.0,
            0.0,
            -max(0.0, forward) * 2.4,
        ], frame="local")

        if self.phase == "turn_right":
            self.set_debug_vector([
                yaw_rate * 1.4,
                0.0,
                -max(0.0, forward) * 2.0,
            ], frame="local")

    def on_collision(self, other_id, collision_info):
        print(f"[Patrol] ATTENZIONE: collisione con {other_id}!")
        self.stop()
        self.set_thrust(0.35)
        self._set_phase("stabilize")
