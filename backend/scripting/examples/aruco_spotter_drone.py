"""Drone manuale che segnala marker ArUco visibili senza prendere il controllo della guida."""

from scripting.api import DroneScript


class ArucoSpotterDrone(DroneScript):
    def on_start(self):
        self.camera_id = self.get_setting("camera_id", "front_cam")
        self.target_marker_id = self.get_int_setting("target_marker_id", -1)
        self.detector_width = self.get_int_setting("detector_width", 480)
        self.detector_height = self.get_int_setting("detector_height", 360)
        self.detector_interval = max(0.05, self.get_float_setting("detector_interval", 0.15))

    def on_update(self, dt):
        detections = self.find_aruco_markers(
            self.camera_id,
            interval=self.detector_interval,
            width=self.detector_width,
            height=self.detector_height,
            target_marker_id=self.target_marker_id if self.target_marker_id >= 0 else None,
            overlay=True,
            overlay_processor="script_cv.aruco.spotter",
            overlay_meta={
                "mode": "spotter",
            },
            cache_key=f"aruco_spotter:{self.camera_id}",
            default_on_error=[],
        )

        target = self.select_detection(
            detections,
            camera_id=self.camera_id,
            predicate=(
                (lambda detection: int(detection.get("marker_id", -1)) == self.target_marker_id)
                if self.target_marker_id >= 0 else None
            ),
            prefer="most_centered",
        )
        if target is None:
            self.clear_debug_vector()
            return

        summary = self.get_detection_summary(target)
        self.set_debug_vector(
            [
                summary["horizontal_offset"] * 1.8,
                -summary["vertical_offset"] * 1.2,
                -max(0.35, summary["area"] * 8.0),
            ],
            frame="local",
            source_camera=self.camera_id,
            target_entity_id=target.get("entity_id") or f"aruco:{target.get('marker_id')}",
            projected=summary["center"],
        )

    def on_collision(self, other_id, collision_info):
        self.clear_debug_vector()