import copy
import math

import numpy as np

from cameras.camera import Camera
from core.entity import Entity


class ArucoMarkerEntity(Entity):
    def __init__(self, cfg: dict):
        self.aruco_id = int(cfg.get("aruco_id", 0))
        self.dict_name = str(cfg.get("dict_name", "DICT_4X4_50"))
        self.size = self._normalize_size(cfg.get("size"))
        self.double_sided = bool(cfg.get("double_sided", True))
        self.attach_to = cfg.get("attach_to")
        self.mount = self._normalize_mount(cfg.get("mount"))
        self.motion = self._normalize_motion(cfg.get("motion"))
        self.base_position = np.array(cfg.get("position") or [0.0, 0.0, 0.0], dtype=float)
        self.base_rotation = self._normalize_rotation(cfg.get("rotation"))
        super().__init__(
            entity_id=cfg["id"],
            entity_type="aruco_marker",
            position=self.base_position.tolist(),
            rotation=self.base_rotation.tolist(),
        )
        self._scene_cfg = copy.deepcopy(cfg)

    @staticmethod
    def _normalize_size(raw_size):
        if isinstance(raw_size, (int, float)):
            edge = max(0.05, float(raw_size))
            return [edge, edge]
        if isinstance(raw_size, (list, tuple)) and len(raw_size) >= 2:
            return [max(0.05, float(raw_size[0])), max(0.05, float(raw_size[1]))]
        return [0.6, 0.6]

    @staticmethod
    def _normalize_rotation(raw_rotation):
        if isinstance(raw_rotation, (list, tuple)) and len(raw_rotation) == 4:
            return np.array([float(v) for v in raw_rotation], dtype=float)
        if isinstance(raw_rotation, (list, tuple)) and len(raw_rotation) >= 3:
            return Camera._euler_to_quaternion([float(raw_rotation[0]), float(raw_rotation[1]), float(raw_rotation[2])])
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)

    @classmethod
    def _normalize_mount(cls, raw_mount):
        mount = dict(raw_mount or {})
        position = mount.get("position") or [0.0, 0.0, 0.0]
        rotation = cls._normalize_rotation(mount.get("rotation") or [0.0, 0.0, 0.0])
        return {
            "position": [float(v) for v in position[:3]],
            "rotation": rotation,
        }

    @staticmethod
    def _normalize_motion(raw_motion):
        motion = dict(raw_motion or {})
        if not motion:
            return None
        pattern = str(motion.get("pattern", "oscillate")).lower()
        if pattern == "circle":
            return {
                "pattern": "circle",
                "radius": max(0.0, float(motion.get("radius", 1.0))),
                "speed": float(motion.get("speed", 0.6)),
                "axis": str(motion.get("axis", "y")).lower(),
                "center": [float(v) for v in (motion.get("center") or [0.0, 0.0, 0.0])[:3]],
                "phase": float(motion.get("phase", 0.0)),
                "face_motion": bool(motion.get("face_motion", False)),
            }
        return {
            "pattern": "oscillate",
            "amplitude": [float(v) for v in (motion.get("amplitude") or [0.0, 0.0, 0.0])[:3]],
            "frequency": max(0.0, float(motion.get("frequency", 0.5))),
            "phase": float(motion.get("phase", 0.0)),
            "spin_rps": float(motion.get("spin_rps", 0.0)),
        }

    def get_scene_config(self) -> dict:
        return copy.deepcopy(self._scene_cfg)

    def is_dynamic(self) -> bool:
        return bool(self.attach_to or self.motion)

    def requires_world_state_updates(self) -> bool:
        return self.attach_to is None and self.is_dynamic()

    def get_init_data(self) -> dict:
        data = self.get_state()
        data.update({
            "aruco_id": self.aruco_id,
            "dict_name": self.dict_name,
            "size": list(self.size),
            "double_sided": self.double_sided,
            "attach_to": self.attach_to,
            "mount": {
                "position": list(self.mount["position"]),
                "rotation": self.mount["rotation"].tolist(),
            },
            "motion": copy.deepcopy(self.motion),
            "texture_path": f"/static/aruco/{self.aruco_id}.png",
        })
        return data

    def get_state(self) -> dict:
        state = super().get_state()
        state.update({
            "aruco_id": self.aruco_id,
            "dict_name": self.dict_name,
            "size": list(self.size),
        })
        return state

    def update(self, sim_time: float, scene):
        if self.attach_to:
            self._sync_from_anchor(scene)
            return
        if not self.motion:
            return

        pattern = self.motion["pattern"]
        if pattern == "circle":
            self._apply_circle_motion(sim_time)
            return
        self._apply_oscillation(sim_time)

    def _sync_from_anchor(self, scene):
        anchor = scene.entities.get(self.attach_to) or scene.vehicles.get(self.attach_to)
        if anchor is None:
            self.position = self.base_position.copy()
            self.rotation = self.base_rotation.copy()
            return

        anchor_rotation = np.array(anchor.rotation, dtype=float)
        mount_offset = np.array(self.mount["position"], dtype=float)
        rotated_offset = Camera._rotate_vector_by_quaternion(mount_offset, anchor_rotation)
        self.position = np.array(anchor.position, dtype=float) + rotated_offset
        self.rotation = Camera._multiply_quaternions(anchor_rotation, self.mount["rotation"])

    def _apply_circle_motion(self, sim_time: float):
        radius = self.motion["radius"]
        speed = self.motion["speed"]
        phase = self.motion["phase"]
        axis = self.motion["axis"]
        center = self.base_position + np.array(self.motion["center"], dtype=float)
        angle = sim_time * speed * math.tau + phase

        offset = np.zeros(3, dtype=float)
        tangent = np.zeros(3, dtype=float)
        if axis == "x":
            offset[1] = math.cos(angle) * radius
            offset[2] = math.sin(angle) * radius
            tangent[1] = -math.sin(angle)
            tangent[2] = math.cos(angle)
        elif axis == "z":
            offset[0] = math.cos(angle) * radius
            offset[1] = math.sin(angle) * radius
            tangent[0] = -math.sin(angle)
            tangent[1] = math.cos(angle)
        else:
            offset[0] = math.cos(angle) * radius
            offset[2] = math.sin(angle) * radius
            tangent[0] = -math.sin(angle)
            tangent[2] = math.cos(angle)

        self.position = center + offset
        if self.motion.get("face_motion"):
            yaw = math.degrees(math.atan2(tangent[0], -tangent[2]))
            self.rotation = Camera._euler_to_quaternion([0.0, yaw, 0.0])
        else:
            self.rotation = self.base_rotation.copy()

    def _apply_oscillation(self, sim_time: float):
        amplitude = np.array(self.motion["amplitude"], dtype=float)
        frequency = self.motion["frequency"]
        phase = self.motion["phase"]
        wave = math.sin(sim_time * frequency * math.tau + phase)
        self.position = self.base_position + amplitude * wave

        spin_rps = self.motion.get("spin_rps", 0.0)
        if abs(spin_rps) < 1e-6:
            self.rotation = self.base_rotation.copy()
            return
        yaw = sim_time * spin_rps * 360.0
        spin = Camera._euler_to_quaternion([0.0, yaw, 0.0])
        self.rotation = Camera._multiply_quaternions(spin, self.base_rotation)