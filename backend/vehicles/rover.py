"""
rover.py — Rover terrestre arcade.

Modello arcade: l'input controlla direttamente la velocità.
Nessuna simulazione forze — puro videogioco.

Input:
  throttle  -1..1   avanti/indietro nella direzione corrente
  steering  -1..1   sterzo (D=destra, A=sinistra)
  brake      0..1   freno (Space)

Il rover si ferma immediatamente senza input (alto damping).
"""

import numpy as np

from vehicles.base_vehicle import BaseVehicle
from core.physics_engine import PhysicsEngine


class Rover(BaseVehicle):
    """Rover terrestre controllabile come un videogioco."""

    def __init__(self, vehicle_id: str, position, config: dict,
                 physics: PhysicsEngine):
        super().__init__(vehicle_id, "rover", position, config, physics)

        # ── Parametri dal JSON ──
        phys_cfg = config.get("physical", {})
        self._chassis_dim = phys_cfg.get("chassis_dimensions", [0.5, 0.25, 0.7])

        drive_cfg = config.get("drive", {})
        self._max_speed = drive_cfg.get("max_speed", 2.5)
        self._responsiveness = drive_cfg.get("responsiveness", 3.0)
        self._drive_mode = drive_cfg.get("drive_mode", "rear")  # "front" o "rear"

        steer_cfg = config.get("steering", {})
        self._max_steer_angle = np.radians(steer_cfg.get("max_angle", 30))
        self._steer_responsiveness = steer_cfg.get("responsiveness", 4.0)
        self._wheelbase = steer_cfg.get("wheelbase", 1.0)

        # ── Parametri ruote (visuale) ──
        wheel_cfg = config.get("wheels", {})
        self._wheel_count = wheel_cfg.get("count", 4)
        self._wheel_radius = wheel_cfg.get("radius", 0.08)
        self._wheel_width = wheel_cfg.get("width", 0.05)
        self._wheel_positions = wheel_cfg.get("positions", [
            [0.27, -0.005, -0.28], [-0.27, -0.005, -0.28],
            [0.27, -0.005, 0.28], [-0.27, -0.005, 0.28]
        ])
        self._wheel_rotations = [0.0] * self._wheel_count
        self._collision_boxes = self._build_collision_boxes(
            phys_cfg.get("collision_boxes", []))
        self._collision_dim = self._compute_collision_dimensions(self._collision_boxes)

        # ── Parametri visivi ──
        vis_cfg = config.get("visual", {})
        self._chassis_color = vis_cfg.get("chassis_color", "#cc6622")
        self._wheel_color = vis_cfg.get("wheel_color", "#222222")

        # ── Stato smoothing ──
        self._current_throttle = 0.0
        self._current_steering = 0.0
        self._current_steer_angle = 0.0

        # ── Input correnti ──
        self._current_input = {
            "throttle": 0.0,
            "steering": 0.0,
            "brake": 0.0,
        }

        self._create_physics_body()

    def _create_physics_body(self):
        """Crea il box fisico del chassis."""
        half = [d / 2 for d in self._collision_dim]
        # Forza Y al livello del suolo (centro chassis = metà altezza)
        ground_y = half[1]
        pos = self.position.tolist()
        pos[1] = ground_y
        self.position[1] = ground_y
        self.physics_id = self._physics.create_box(
            position=pos,
            half_extents=half,
            mass=5.0,
            local_collision_boxes=self._collision_boxes,
        )
        # Damping zero: la decelerazione è gestita interamente dal lerp.
        self._physics.set_damping(self.physics_id, linear=0.0, angular=0.0)

    @staticmethod
    def _normalize_collision_box(box: dict) -> dict:
        center = box.get("center", [0.0, 0.0, 0.0])
        if "half_extents" in box:
            half_extents = box["half_extents"]
        else:
            dimensions = box.get("dimensions", [1.0, 1.0, 1.0])
            half_extents = [d / 2.0 for d in dimensions]
        return {
            "center": [float(v) for v in center],
            "half_extents": [float(v) for v in half_extents],
        }

    def _build_collision_boxes(self, configured_boxes):
        if configured_boxes:
            return [self._normalize_collision_box(box) for box in configured_boxes]

        boxes = [{
            "center": [0.0, 0.0, 0.0],
            "half_extents": [float(d) / 2.0 for d in self._chassis_dim],
        }]

        wheel_half = [
            self._wheel_width / 2.0,
            self._wheel_radius,
            self._wheel_radius,
        ]
        for wheel_position in self._wheel_positions:
            boxes.append({
                "center": [float(v) for v in wheel_position],
                "half_extents": [float(v) for v in wheel_half],
            })
        return boxes

    def _compute_collision_dimensions(self, collision_boxes):
        """Bounding box complessiva derivata dai collider locali."""
        bounds_min = None
        bounds_max = None

        for box in collision_boxes:
            center = np.array(box["center"], dtype=float)
            half = np.array(box["half_extents"], dtype=float)
            box_min = center - half
            box_max = center + half
            bounds_min = box_min if bounds_min is None else np.minimum(bounds_min, box_min)
            bounds_max = box_max if bounds_max is None else np.maximum(bounds_max, box_max)

        return (bounds_max - bounds_min).tolist()

    def update(self, dt: float):
        """
        Aggiornamento arcade con modello bicycle steering.
        L'angolo di sterzo determina il raggio di curvatura:
          yaw_rate = speed * tan(steer_angle) / wheelbase
        """
        throttle_in = self._current_input.get("throttle", 0.0)
        steering_in = self._current_input.get("steering", 0.0)
        brake_in = self._current_input.get("brake", 0.0)

        # Velocità attuale
        lin_vel, ang_vel = self._physics.get_velocity(self.physics_id)

        # Smoothing throttle
        alpha = min(1.0, self._responsiveness * dt)
        self._current_throttle += (throttle_in - self._current_throttle) * alpha

        # Smoothing angolo di sterzo (più reattivo dello speed)
        alpha_steer = min(1.0, self._steer_responsiveness * dt)
        target_steer_angle = -steering_in * self._max_steer_angle
        self._current_steer_angle += (target_steer_angle - self._current_steer_angle) * alpha_steer

        # Direzione avanti dal quaternione
        fwd_dir = self._get_forward_direction()

        # Velocità corrente lungo l'asse avanti
        current_speed = lin_vel[0] * fwd_dir[0] + lin_vel[2] * fwd_dir[2]

        # Target speed
        if brake_in > 0.1:
            target_speed = 0.0  # freno
        else:
            target_speed = self._current_throttle * self._max_speed

        # Interpola verso target
        new_speed = current_speed + (target_speed - current_speed) * alpha
        new_vx = fwd_dir[0] * new_speed
        new_vz = fwd_dir[2] * new_speed

        # Bicycle model: yaw_rate = speed * tan(steer_angle) / wheelbase
        if abs(new_speed) > 0.05:
            yaw_rate = new_speed * np.tan(self._current_steer_angle) / self._wheelbase
        else:
            yaw_rate = 0.0

        self._physics.set_velocity(
            self.physics_id,
            linear=[new_vx, 0, new_vz],
            angular=[0, yaw_rate, 0]
        )

        # Ruote visuali
        abs_speed = abs(new_speed)
        if abs_speed > 0.01:
            wheel_angular_speed = abs_speed / self._wheel_radius
            for i in range(self._wheel_count):
                self._wheel_rotations[i] += wheel_angular_speed * dt

    def _get_forward_direction(self) -> list:
        """Direzione 'avanti' dal quaternione (Three.js: -Z)."""
        q = self.rotation
        qx, qy, qz, qw = q
        fx = -2 * (qx * qz + qw * qy)
        fz = -(1 - 2 * (qx * qx + qy * qy))
        length = np.sqrt(fx * fx + fz * fz)
        if length > 0.001:
            return [fx / length, 0, fz / length]
        return [0, 0, -1]

    # ── Serializzazione ──

    def get_state(self) -> dict:
        state = super().get_state()
        lin_vel, _ = self._physics.get_velocity(self.physics_id)
        state["velocity"] = lin_vel
        state["throttle"] = self._current_throttle
        state["steering"] = self._current_steer_angle / self._max_steer_angle if self._max_steer_angle > 0 else 0.0
        state["steer_angle"] = self._current_steer_angle
        state["wheel_rotations"] = self._wheel_rotations.copy()
        return state

    def get_init_data(self) -> dict:
        return {
            "id": self.entity_id,
            "type": "rover",
            "position": self.position.tolist(),
            "rotation": self.rotation.tolist(),
            "config": {
                "chassis_dimensions": self._chassis_dim,
                "collision_dimensions": self._collision_dim,
                "collision_boxes": self._collision_boxes,
                "drive": {
                    "max_speed": self._max_speed,
                    "responsiveness": self._responsiveness,
                    "drive_mode": self._drive_mode,
                },
                "steering": {
                    "max_angle": self._max_steer_angle,
                    "responsiveness": self._steer_responsiveness,
                    "wheelbase": self._wheelbase,
                },
                "chassis_color": self._chassis_color,
                "wheel_positions": self._wheel_positions,
                "wheel_radius": self._wheel_radius,
                "wheel_width": self._wheel_width,
                "wheel_color": self._wheel_color,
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
                ]
            }
        }
