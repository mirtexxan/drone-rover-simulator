"""
drone.py — Drone quadricottero arcade.

Modello arcade: l'input controlla direttamente la velocità.
Nessuna simulazione rotori, nessuna forza — puro videogioco.

Input:
  move_forward  -1..1   avanti/indietro nella direzione di heading
  move_right    -1..1   destra/sinistra
  ascend        -1..1   su/giù
  yaw           -1..1   rotazione (E=CW, Q=CCW)

L'hover è automatico: senza input il drone resta fermo in aria.
"""

import numpy as np

from vehicles.base_vehicle import BaseVehicle
from core.physics_engine import PhysicsEngine


class Drone(BaseVehicle):
    """Drone quadricottero controllabile come un videogioco."""

    def __init__(self, vehicle_id: str, position, config: dict,
                 physics: PhysicsEngine):
        super().__init__(vehicle_id, "drone", position, config, physics)

        # ── Parametri dal JSON ──
        phys_cfg = config.get("physical", {})
        self._dimensions = phys_cfg.get("dimensions", [0.5, 0.15, 0.5])
        ctrl_cfg = config.get("control", {})
        rotor_cfg = config.get("rotors", {})

        # ── Parametri arcade ──
        self._max_horizontal_speed = ctrl_cfg.get("max_horizontal_speed", 3.0)
        self._max_vertical_speed = ctrl_cfg.get("max_vertical_speed", 2.0)
        self._max_yaw_rate = np.radians(ctrl_cfg.get("max_yaw_rate", 90))
        self._responsiveness = ctrl_cfg.get("responsiveness", 4.0)
        self._vertical_responsiveness = ctrl_cfg.get("vertical_responsiveness", 2.0)
        self._yaw_responsiveness = ctrl_cfg.get("yaw_responsiveness", 1.5)

        # ── Dati rotori (solo per animazione frontend) ──
        self._rotor_positions = rotor_cfg.get("positions", [
            [0.15, 0.02, 0.15], [-0.15, 0.02, 0.15],
            [-0.15, 0.02, -0.15], [0.15, 0.02, -0.15]
        ])
        self._rotor_count = rotor_cfg.get("count", 4)
        self._rotor_thrusts = [0.0] * self._rotor_count

        # ── Parametri visivi ──
        vis_cfg = config.get("visual", {})
        self._body_color = vis_cfg.get("body_color", "#2288cc")
        self._rotor_color = vis_cfg.get("rotor_color", "#333333")
        self._rotor_radius = vis_cfg.get("rotor_radius", 0.08)

        # ── Input correnti ──
        self._current_input = {
            "move_forward": 0.0,
            "move_right": 0.0,
            "ascend": 0.0,
            "yaw": 0.0,
        }

        # ── Tilt visuale (pitch/roll in base alla velocità) ──
        self._visual_pitch = 0.0
        self._visual_roll = 0.0
        self._max_tilt = np.radians(15)
        self._collision_boxes = self._build_collision_boxes(
            phys_cfg.get("collision_boxes", []))

        self._create_physics_body()

    def _create_physics_body(self):
        """Crea il box fisico nel motore."""
        half = [d / 2 for d in self._dimensions]
        self.physics_id = self._physics.create_box(
            position=self.position.tolist(),
            half_extents=half,
            mass=1.0,
            local_collision_boxes=self._collision_boxes,
        )
        # Damping zero: la decelerazione è gestita interamente dal lerp.
        self._physics.set_damping(self.physics_id, linear=0.0, angular=0.0)
        # NO gravità: il drone hover è automatico
        # (se vuoi che cada quando "spento", abilita gravità e gestiscila)

    def update(self, dt: float):
        """
        Aggiornamento arcade: input → velocità desiderata → set_velocity.
        """
        fwd_input = self._current_input.get("move_forward", 0.0)
        right_input = self._current_input.get("move_right", 0.0)
        ascend_input = self._current_input.get("ascend", 0.0)
        yaw_input = self._current_input.get("yaw", 0.0)

        # In retromarcia inverti il senso di yaw per mantenerlo intuitivo
        # rispetto alla vista follow sullo schermo.
        if fwd_input < -0.1:
            yaw_input = -yaw_input

        # Velocità attuale
        lin_vel, ang_vel = self._physics.get_velocity(self.physics_id)

        # Heading e direzione laterale
        fwd_dir = self._get_heading_direction()
        right_dir = [-fwd_dir[2], 0, fwd_dir[0]]

        # Velocità orizzontale target
        h_speed = self._max_horizontal_speed
        target_vx = (fwd_input * fwd_dir[0] + right_input * right_dir[0]) * h_speed
        target_vz = (fwd_input * fwd_dir[2] + right_input * right_dir[2]) * h_speed

        # Velocità verticale target (hover se nessun input)
        target_vy = ascend_input * self._max_vertical_speed

        # Yaw target (E=CW → yaw_input +1 → angular_vel Y negativo)
        target_yaw = -yaw_input * self._max_yaw_rate

        # Interpolazione verso il target (responsiveness diversa per asse)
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
            angular=[0, new_yaw, 0]
        )

        # Tilt visuale proporzionale alla velocità
        fwd_dir = self._get_heading_direction()
        right_dir = [-fwd_dir[2], 0, fwd_dir[0]]
        fwd_speed = new_vx * fwd_dir[0] + new_vz * fwd_dir[2]
        right_speed = new_vx * right_dir[0] + new_vz * right_dir[2]
        h = self._max_horizontal_speed
        self._visual_pitch = -(fwd_speed / h) * self._max_tilt if h > 0 else 0.0
        self._visual_roll = -(right_speed / h) * self._max_tilt if h > 0 else 0.0

        # Animazione rotori (cosmetic: più spinta se c'è input)
        activity = max(abs(fwd_input), abs(right_input),
                       abs(ascend_input), abs(yaw_input))
        base_spin = 0.5  # idle spin
        for i in range(self._rotor_count):
            self._rotor_thrusts[i] = base_spin + activity * 0.5

    def _get_heading_direction(self) -> list:
        """Direzione 'avanti' dal quaternione (Three.js: -Z)."""
        q = self.rotation
        qx, qy, qz, qw = q
        fx = -2 * (qx * qz + qw * qy)
        fz = -(1 - 2 * (qx * qx + qy * qy))
        length = np.sqrt(fx * fx + fz * fz)
        if length > 0.001:
            return [fx / length, 0, fz / length]
        return [0, 0, -1]

    def _build_collision_boxes(self, configured_boxes):
        if configured_boxes:
            boxes = []
            for box in configured_boxes:
                center = box.get("center", [0.0, 0.0, 0.0])
                if "half_extents" in box:
                    half_extents = box["half_extents"]
                else:
                    dimensions = box.get("dimensions", self._dimensions)
                    half_extents = [d / 2.0 for d in dimensions]
                boxes.append({
                    "center": [float(v) for v in center],
                    "half_extents": [float(v) for v in half_extents],
                })
            return boxes

        return [{
            "center": [0.0, 0.0, 0.0],
            "half_extents": [float(d) / 2.0 for d in self._dimensions],
        }]

    # ── Serializzazione ──

    def get_state(self) -> dict:
        state = super().get_state()
        lin_vel, _ = self._physics.get_velocity(self.physics_id)
        state["velocity"] = lin_vel
        state["rotation"] = self._get_tilted_rotation().tolist()
        state["rotors"] = self._rotor_thrusts.copy()
        return state

    def _get_tilted_rotation(self):
        """Quaternione con pitch/roll visuale applicato."""
        base = self.rotation.copy()
        hp = self._visual_pitch / 2
        pitch_q = np.array([np.sin(hp), 0, 0, np.cos(hp)])
        hr = self._visual_roll / 2
        roll_q = np.array([0, 0, np.sin(hr), np.cos(hr)])
        result = _quat_mul(base, _quat_mul(pitch_q, roll_q))
        n = np.linalg.norm(result)
        return result / n if n > 0 else result

    def get_init_data(self) -> dict:
        return {
            "id": self.entity_id,
            "type": "drone",
            "position": self.position.tolist(),
            "rotation": self.rotation.tolist(),
            "config": {
                "dimensions": self._dimensions,
                "collision_boxes": self._collision_boxes,
                "control": {
                    "max_horizontal_speed": self._max_horizontal_speed,
                    "max_vertical_speed": self._max_vertical_speed,
                    "max_yaw_rate": self._max_yaw_rate,
                    "responsiveness": self._responsiveness,
                    "vertical_responsiveness": self._vertical_responsiveness,
                    "yaw_responsiveness": self._yaw_responsiveness,
                },
                "rotor_positions": self._rotor_positions,
                "rotor_radius": self._rotor_radius,
                "body_color": self._body_color,
                "rotor_color": self._rotor_color,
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


def _quat_mul(a, b):
    """Moltiplica due quaternioni [x, y, z, w]."""
    return np.array([
        a[3]*b[0] + a[0]*b[3] + a[1]*b[2] - a[2]*b[1],
        a[3]*b[1] - a[0]*b[2] + a[1]*b[3] + a[2]*b[0],
        a[3]*b[2] + a[0]*b[1] - a[1]*b[0] + a[2]*b[3],
        a[3]*b[3] - a[0]*b[0] - a[1]*b[1] - a[2]*b[2],
    ])
