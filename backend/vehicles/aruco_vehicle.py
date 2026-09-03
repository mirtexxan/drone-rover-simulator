import numpy as np

from vehicles.base_vehicle import BaseVehicle
from core.physics_engine import PhysicsEngine


class ArucoVehicle(BaseVehicle):
    """Veicolo volante minimale che mostra un marker ArUco controllabile."""

    def __init__(self, vehicle_id: str, position, config: dict, physics: PhysicsEngine):
        super().__init__(vehicle_id, "aruco_vehicle", position, config, physics)

        phys_cfg = config.get("physical", {})
        control_cfg = config.get("control", {})
        visual_cfg = config.get("visual", {})

        self._dimensions = phys_cfg.get("dimensions", [0.35, 0.08, 0.35])
        self._max_horizontal_speed = control_cfg.get("max_horizontal_speed", 3.2)
        self._max_vertical_speed = control_cfg.get("max_vertical_speed", 2.4)
        self._max_yaw_rate = np.radians(control_cfg.get("max_yaw_rate", 90.0))
        self._responsiveness = control_cfg.get("responsiveness", 4.8)
        self._vertical_responsiveness = control_cfg.get("vertical_responsiveness", 3.2)
        self._yaw_responsiveness = control_cfg.get("yaw_responsiveness", 2.2)
        self._scale_speed = control_cfg.get("scale_speed", 0.7)

        self._aruco_id = int(visual_cfg.get("aruco_id", 0))
        self._dict_name = visual_cfg.get("dict_name", "DICT_4X4_50")
        self._marker_size = visual_cfg.get("marker_size", [0.8, 0.8])
        self._marker_scale = float(visual_cfg.get("initial_scale", 1.0))
        self._min_scale = float(visual_cfg.get("min_scale", 0.45))
        self._max_scale = float(visual_cfg.get("max_scale", 2.4))
        self._double_sided = bool(visual_cfg.get("double_sided", True))
        self._frame_color = visual_cfg.get("frame_color", "#202020")

        self._current_input = {
            "move_forward": 0.0,
            "move_right": 0.0,
            "ascend": 0.0,
            "yaw": 0.0,
            "scale_delta": 0.0,
        }

        self._create_physics_body()

    def _create_physics_body(self):
        half = [float(d) / 2.0 for d in self._dimensions]
        self.physics_id = self._physics.create_box(
            position=self.position.tolist(),
            half_extents=half,
            mass=1.0,
        )
        self._physics.set_damping(self.physics_id, linear=0.0, angular=0.0)

    def update(self, dt: float):
        fwd_input = float(self._current_input.get("move_forward", 0.0))
        right_input = float(self._current_input.get("move_right", 0.0))
        ascend_input = float(self._current_input.get("ascend", 0.0))
        yaw_input = float(self._current_input.get("yaw", 0.0))
        scale_delta = float(self._current_input.get("scale_delta", 0.0))

        lin_vel, ang_vel = self._physics.get_velocity(self.physics_id)
        fwd_dir = self._get_heading_direction()
        right_dir = [-fwd_dir[2], 0, fwd_dir[0]]

        target_vx = (fwd_input * fwd_dir[0] + right_input * right_dir[0]) * self._max_horizontal_speed
        target_vz = (fwd_input * fwd_dir[2] + right_input * right_dir[2]) * self._max_horizontal_speed
        target_vy = ascend_input * self._max_vertical_speed
        target_yaw = -yaw_input * self._max_yaw_rate

        alpha_h = min(1.0, self._responsiveness * dt)
        alpha_v = min(1.0, self._vertical_responsiveness * dt)
        alpha_yaw = min(1.0, self._yaw_responsiveness * dt)

        new_vx = lin_vel[0] + (target_vx - lin_vel[0]) * alpha_h
        new_vy = lin_vel[1] + (target_vy - lin_vel[1]) * alpha_v
        new_vz = lin_vel[2] + (target_vz - lin_vel[2]) * alpha_h
        new_yaw = ang_vel[1] + (target_yaw - ang_vel[1]) * alpha_yaw
        self._physics.set_velocity(
            self.physics_id,
            linear=[new_vx, new_vy, new_vz],
            angular=[0.0, new_yaw, 0.0],
        )

        if abs(scale_delta) > 1e-6:
            self._marker_scale = max(
                self._min_scale,
                min(self._max_scale, self._marker_scale + scale_delta * self._scale_speed * dt),
            )

    def _get_heading_direction(self) -> list:
        qx, qy, qz, qw = self.rotation
        fx = -2 * (qx * qz + qw * qy)
        fz = -(1 - 2 * (qx * qx + qy * qy))
        length = np.sqrt(fx * fx + fz * fz)
        if length > 0.001:
            return [fx / length, 0.0, fz / length]
        return [0.0, 0.0, -1.0]

    def get_state(self) -> dict:
        state = super().get_state()
        lin_vel, _ = self._physics.get_velocity(self.physics_id)
        state["velocity"] = lin_vel
        state["marker_scale"] = self._marker_scale
        return state

    def get_init_data(self) -> dict:
        return {
            "id": self.entity_id,
            "type": "aruco_vehicle",
            "position": self.position.tolist(),
            "rotation": self.rotation.tolist(),
            "config": {
                "dimensions": list(self._dimensions),
                "marker_size": list(self._marker_size),
                "marker_scale": self._marker_scale,
                "min_scale": self._min_scale,
                "max_scale": self._max_scale,
                "aruco_id": self._aruco_id,
                "dict_name": self._dict_name,
                "double_sided": self._double_sided,
                "frame_color": self._frame_color,
                "texture_path": f"/static/aruco/{self._aruco_id}.png",
                "control": {
                    "max_horizontal_speed": self._max_horizontal_speed,
                    "max_vertical_speed": self._max_vertical_speed,
                    "max_yaw_rate": self._max_yaw_rate,
                    "responsiveness": self._responsiveness,
                    "vertical_responsiveness": self._vertical_responsiveness,
                    "yaw_responsiveness": self._yaw_responsiveness,
                    "scale_speed": self._scale_speed,
                },
                "sensors": self.get_sensor_manifest(),
                "cameras": [
                    {
                        "id": cam.camera_id,
                        "name": cam.name,
                        "position": cam.local_position.tolist(),
                        "rotation": cam.local_rotation_euler.tolist(),
                        "fov": cam.fov,
                    }
                    for cam in self.cameras.values()
                ],
            },
        }