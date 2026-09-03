"""
base_vehicle.py — Classe base astratta per tutti i veicoli.

Definisce l'interfaccia che OGNI veicolo deve implementare:
  - apply_input()  — riceve comandi dall'utente o dallo script
  - update()       — aggiornamento per tick (applica forze alla fisica)
  - get_state()    — stato serializzabile per il frontend
  - get_init_data() — dati completi per l'inizializzazione

Ogni nuovo tipo di veicolo (es. barca, aereo) deve estendere
questa classe e implementare i metodi astratti.
"""

from abc import ABC, abstractmethod
import copy
import math
import numpy as np

from core.entity import Entity
from core.physics_engine import PhysicsEngine
from cameras.camera import Camera


class BaseVehicle(Entity, ABC):
    """
    Classe base astratta per veicoli controllabili.
    
    Estende Entity aggiungendo:
    - Sistema di input (azioni dal controller/script)
    - Telecamere montate sul veicolo
    - Callback collisioni
    - Configurazione specifica del veicolo
    """

    def __init__(self, vehicle_id: str, vehicle_type: str,
                 position, config: dict, physics: PhysicsEngine):
        super().__init__(vehicle_id, vehicle_type, position=position)

        self._physics = physics
        self._config = config
        self._scene = None

        # Telecamere montate su questo veicolo
        # { camera_id: Camera }
        self.cameras: dict[str, Camera] = {}
        self._scalar_sensors: dict[str, dict] = {}
        self._camera_sensor_sources: dict[str, dict] = {}
        self._proximity_sensors: dict[str, dict] = {}

        self._debug_vector = {
            "active": False,
            "vector": [0.0, 0.0, 0.0],
            "frame": "world",
            "source_camera": None,
            "target_entity_id": None,
            "projected": None,
            "distance": None,
        }
        self._camera_overlays: dict[str, dict] = {}

        # Input correnti (aggiornati da apply_input)
        # Le chiavi dipendono dal tipo di veicolo
        self._current_input: dict[str, float] = {}

        # Inizializza telecamere dalla configurazione
        self._setup_cameras()
        self._setup_sensors()

    def _setup_cameras(self):
        """
        Crea le telecamere definite nella configurazione del veicolo.
        Ogni telecamera ha posizione e rotazione relative al veicolo.
        """
        for cam_cfg in self._config.get("cameras", []):
            cam = Camera(
                camera_id=cam_cfg["id"],
                name=cam_cfg.get("name", cam_cfg["id"]),
                local_position=cam_cfg.get("position", [0, 0, 0]),
                local_rotation=cam_cfg.get("rotation", [0, 0, 0]),
                fov=cam_cfg.get("fov", 90)
            )
            self.cameras[cam.camera_id] = cam

    def _setup_sensors(self):
        sensors_cfg = self._config.get("sensors") or {}

        for sensor_name in ["position", "velocity", "orientation", "altimeter", "speedometer", "heading"]:
            normalized = self._normalize_scalar_sensor(sensor_name, sensors_cfg.get(sensor_name))
            if normalized is not None:
                self._scalar_sensors[sensor_name] = normalized

        for camera_source_cfg in sensors_cfg.get("camera_sources", []):
            if isinstance(camera_source_cfg, str):
                camera_source_cfg = {"id": camera_source_cfg, "camera_id": camera_source_cfg}

            source_id = camera_source_cfg.get("id")
            camera_id = camera_source_cfg.get("camera_id", source_id)
            if not isinstance(source_id, str) or not isinstance(camera_id, str):
                continue
            camera = self.cameras.get(camera_id)
            if not source_id or camera is None:
                continue

            self._camera_sensor_sources[source_id] = {
                "id": source_id,
                "camera_id": camera_id,
                "name": camera_source_cfg.get("name", camera.name),
                "source": camera_source_cfg.get("source", "mounted_camera"),
                "max_distance": float(camera_source_cfg.get("max_distance", 40.0)),
                "fov": float(camera_source_cfg.get("fov", camera.fov)),
            }

        for proximity_cfg in sensors_cfg.get("proximity_sensors", []):
            if isinstance(proximity_cfg, str):
                proximity_cfg = {"id": proximity_cfg}

            sensor_id = proximity_cfg.get("id")
            if not isinstance(sensor_id, str) or not sensor_id:
                continue

            self._proximity_sensors[sensor_id] = {
                "id": sensor_id,
                "name": proximity_cfg.get("name", sensor_id),
                "source": proximity_cfg.get("source", "geometry_cast"),
                "position": [float(v) for v in proximity_cfg.get("position", [0.0, 0.0, 0.0])],
                "rotation": [float(v) for v in proximity_cfg.get("rotation", [0.0, 0.0, 0.0])],
                "max_distance": float(proximity_cfg.get("max_distance", 4.0)),
                "radius": float(proximity_cfg.get("radius", 0.3)),
                "entity_types": list(proximity_cfg.get("entity_types") or []),
            }

    @staticmethod
    def _normalize_scalar_sensor(sensor_name: str, raw_value) -> dict | None:
        if raw_value in (None, False):
            return None
        if raw_value is True:
            return {
                "id": sensor_name,
                "enabled": True,
                "source": "physics",
            }
        if isinstance(raw_value, dict) and raw_value.get("enabled", True):
            normalized = copy.deepcopy(raw_value)
            normalized.setdefault("id", sensor_name)
            normalized.setdefault("enabled", True)
            normalized.setdefault("source", "physics")
            return normalized
        return None

    # ─────────────────────────────────────────────────────────────
    # Metodi astratti — da implementare nelle classi concrete
    # ─────────────────────────────────────────────────────────────

    @abstractmethod
    def _create_physics_body(self):
        """
        Crea il corpo fisico nel motore PyBullet.
        Deve impostare self.physics_id con l'ID restituito.
        """
        pass

    @abstractmethod
    def update(self, dt: float):
        """
        Aggiornamento per tick. Applica forze/coppie alla fisica
        in base all'input corrente e alla propria logica interna.
        
        Args:
            dt: Intervallo di tempo del tick (secondi)
        """
        pass

    @abstractmethod
    def get_init_data(self) -> dict:
        """
        Dati completi per l'inizializzazione del frontend.
        Include configurazione visiva (colori, dimensioni, etc.)
        """
        pass

    # ─────────────────────────────────────────────────────────────
    # Input
    # ─────────────────────────────────────────────────────────────

    def apply_input(self, actions: dict):
        """
        Riceve un dizionario di azioni e aggiorna lo stato input.
        
        Esempio per drone: {"move_forward": 0.5, "ascend": 1.0, "yaw": -0.3}
        Esempio per rover: {"throttle": 0.8, "steering": -0.5, "brake": 0.0}
        
        I valori sono tipicamente compresi tra -1.0 e 1.0.
        """
        self._current_input.update(actions)

    def set_scene(self, scene):
        """Collega il veicolo alla scena attiva per query contestuali."""
        self._scene = scene

    def has_sensor(self, sensor_id: str) -> bool:
        if sensor_id in self._camera_sensor_sources:
            return True
        if sensor_id in self._proximity_sensors:
            return True
        return bool(self._scalar_sensors.get(sensor_id, {}).get("enabled"))

    def get_sensor_manifest(self) -> dict:
        return {
            "scalars": copy.deepcopy(self._scalar_sensors),
            "camera_sources": [self.get_camera_sensor_descriptor(sensor_id) for sensor_id in self.get_camera_sensor_ids()],
            "proximity_sensors": [self.get_proximity_sensor_descriptor(sensor_id) for sensor_id in self.get_proximity_sensor_ids()],
        }

    def get_camera_sensor_ids(self) -> list[str]:
        return list(self._camera_sensor_sources.keys())

    def get_camera_sensor_descriptor(self, sensor_id: str) -> dict | None:
        source_cfg = self._camera_sensor_sources.get(sensor_id)
        if source_cfg is None:
            return None
        camera = self.cameras.get(source_cfg["camera_id"])
        if camera is None:
            return None

        descriptor = copy.deepcopy(source_cfg)
        descriptor["mount"] = {
            "position": camera.local_position.tolist(),
            "rotation": camera.local_rotation_euler.tolist(),
            "fov": camera.fov,
        }
        return descriptor

    def get_proximity_sensor_ids(self) -> list[str]:
        return list(self._proximity_sensors.keys())

    def get_proximity_sensor_descriptor(self, sensor_id: str) -> dict | None:
        sensor_cfg = self._proximity_sensors.get(sensor_id)
        if sensor_cfg is None:
            return None
        return copy.deepcopy(sensor_cfg)

    def get_proximity_sensor_reading(self, sensor_id: str) -> dict | None:
        sensor_cfg = self._proximity_sensors.get(sensor_id)
        if sensor_cfg is None:
            return None

        local_quaternion = Camera._euler_to_quaternion(sensor_cfg["rotation"])
        sensor_position = np.array(sensor_cfg["position"], dtype=float)
        world_offset = Camera._rotate_vector_by_quaternion(sensor_position, self.rotation)
        world_position = np.array(self.position, dtype=float) + world_offset
        world_rotation = Camera._multiply_quaternions(np.array(self.rotation, dtype=float), local_quaternion)
        world_direction = Camera._rotate_vector_by_quaternion(np.array([0.0, 0.0, -1.0], dtype=float), world_rotation)
        direction_norm = np.linalg.norm(world_direction)
        if direction_norm > 1e-6:
            world_direction /= direction_norm
        else:
            world_direction = np.array([0.0, 0.0, -1.0], dtype=float)

        best_hit = None
        allowed_types = set(sensor_cfg.get("entity_types") or []) or None
        max_distance = float(sensor_cfg["max_distance"])
        sweep_radius = float(sensor_cfg.get("radius", 0.3))

        if self._scene is not None:
            for entity in self._scene.entities.values():
                if entity is self:
                    continue
                if allowed_types is not None and entity.entity_type not in allowed_types:
                    continue

                to_target = np.array(entity.position, dtype=float) - world_position
                forward_distance = float(np.dot(world_direction, to_target))
                if forward_distance <= 0.0 or forward_distance > max_distance:
                    continue

                closest_offset = to_target - world_direction * forward_distance
                perpendicular_distance = float(np.linalg.norm(closest_offset))
                entity_radius = self._estimate_detection_radius(entity)
                hit_margin = entity_radius + sweep_radius
                if perpendicular_distance > hit_margin:
                    continue

                hit_distance = max(0.0, forward_distance - entity_radius)
                if best_hit is None or hit_distance < best_hit["distance"]:
                    best_hit = {
                        "distance": hit_distance,
                        "entity_id": entity.entity_id,
                        "entity_type": entity.entity_type,
                        "perpendicular_distance": perpendicular_distance,
                    }

        distance = max_distance if best_hit is None else float(best_hit["distance"])
        return {
            "id": sensor_id,
            "name": sensor_cfg.get("name", sensor_id),
            "source": sensor_cfg.get("source", "geometry_cast"),
            "position": world_position.tolist(),
            "direction": world_direction.tolist(),
            "max_distance": max_distance,
            "distance": distance,
            "normalized_distance": 0.0 if max_distance <= 1e-6 else max(0.0, min(1.0, distance / max_distance)),
            "hit": best_hit is not None,
            "target_entity_id": None if best_hit is None else best_hit["entity_id"],
            "target_entity_type": None if best_hit is None else best_hit["entity_type"],
        }

    def get_camera_sensor_frame(self,
                                sensor_id: str,
                                entity_types: list[str] | tuple[str, ...] | None = None,
                                max_distance: float | None = None) -> dict | None:
        source_cfg = self._camera_sensor_sources.get(sensor_id)
        if source_cfg is None:
            return None

        camera = self.cameras.get(source_cfg["camera_id"])
        if camera is None:
            return None

        effective_distance = float(max_distance) if max_distance is not None else source_cfg["max_distance"]
        observations = []
        if self._scene is not None:
            allowed_types = set(entity_types) if entity_types else None
            for entity in self._scene.entities.values():
                if entity is self:
                    continue
                if allowed_types is not None and entity.entity_type not in allowed_types:
                    continue
                observation = self._project_entity_into_camera(camera, entity, effective_distance)
                if observation is not None:
                    observations.append(observation)

        observations.sort(key=lambda observation: (
            observation["distance"],
            abs(observation["projected"][0]) + abs(observation["projected"][1]),
        ))

        frame = self.get_camera_sensor_descriptor(sensor_id)
        if frame is None:
            return None
        frame["world_state"] = camera.get_world_state(self.position, self.rotation)
        frame["vehicle_id"] = self.entity_id
        frame["vehicle_type"] = self.entity_type
        frame["observations"] = observations
        return frame

    # ─────────────────────────────────────────────────────────────
    # Telecamere
    # ─────────────────────────────────────────────────────────────

    def get_cameras_state(self) -> dict:
        """
        Restituisce le posizioni/rotazioni mondiali di tutte le telecamere.
        Il frontend usa questi dati per posizionare la vista FPV.
        """
        cameras_state = {}
        for sensor_id in self.get_camera_sensor_ids():
            frame = self.get_camera_sensor_frame(sensor_id)
            if frame is None:
                continue
            cameras_state[sensor_id] = frame["world_state"]
        return cameras_state

    def observe_visible_entities(self,
                                 camera_ids: list[str] | tuple[str, ...] | None = None,
                                 entity_types: list[str] | tuple[str, ...] | None = None,
                                 max_distance: float = 40.0) -> list[dict]:
        """Restituisce le osservazioni visive correnti disponibili dalle camere del veicolo."""
        if self._scene is None:
            return []

        candidate_camera_ids = list(camera_ids) if camera_ids else list(self.cameras.keys())
        allowed_types = set(entity_types) if entity_types else None
        observations = []
        for camera_id in candidate_camera_ids:
            camera = self.cameras.get(camera_id)
            if camera is None:
                continue
            for entity in self._scene.entities.values():
                if entity is self:
                    continue
                if allowed_types is not None and entity.entity_type not in allowed_types:
                    continue
                observation = self._project_entity_into_camera(camera, entity, max_distance)
                if observation is not None:
                    observations.append(observation)

        observations.sort(key=lambda observation: (
            observation["distance"],
            abs(observation["projected"][0]) + abs(observation["projected"][1]),
        ))
        return observations

    def set_debug_vector(self, vector, frame: str = "world",
                         source_camera: str | None = None,
                         target_entity_id: str | None = None,
                         projected: list[float] | tuple[float, float] | None = None,
                         distance: float | None = None):
        world_vector = np.array(vector, dtype=float)
        self._debug_vector = {
            "active": bool(np.linalg.norm(world_vector) > 1e-4),
            "vector": world_vector.tolist(),
            "frame": frame if frame in {"world", "local"} else "world",
            "source_camera": source_camera,
            "target_entity_id": target_entity_id,
            "projected": list(projected) if projected is not None else None,
            "distance": float(distance) if distance is not None else None,
        }

    def clear_debug_vector(self):
        self._debug_vector = {
            "active": False,
            "vector": [0.0, 0.0, 0.0],
            "frame": "world",
            "source_camera": None,
            "target_entity_id": None,
            "projected": None,
            "distance": None,
        }

    def set_camera_overlay(self, sensor_id: str, detections: list[dict],
                           processor: str = "script_cv",
                           meta: dict | None = None):
        if not isinstance(sensor_id, str) or not sensor_id:
            return
        self._camera_overlays[sensor_id] = {
            "processor": processor,
            "detections": copy.deepcopy(detections),
            "meta": copy.deepcopy(meta or {}),
        }

    def clear_camera_overlay(self, sensor_id: str | None = None):
        if sensor_id is None:
            self._camera_overlays = {}
            return
        self._camera_overlays.pop(sensor_id, None)

    def _project_entity_into_camera(self, camera: Camera, entity, max_distance: float) -> dict | None:
        camera_state = camera.get_world_state(self.position, self.rotation)
        camera_position = np.array(camera_state["position"], dtype=float)
        camera_rotation = np.array(camera_state["rotation"], dtype=float)

        to_target_world = np.array(entity.position, dtype=float) - camera_position
        distance = float(np.linalg.norm(to_target_world))
        if distance <= 1e-6 or distance > max_distance:
            return None

        camera_local = self._quat_rotate_inverse_vector(camera_rotation, to_target_world)
        if camera_local[2] >= -1e-4:
            return None

        depth = -camera_local[2]
        half_fov_tan = math.tan(math.radians(camera.fov) * 0.5)
        if half_fov_tan <= 1e-6:
            return None

        projected_x = camera_local[0] / (depth * half_fov_tan)
        projected_y = camera_local[1] / (depth * half_fov_tan)
        projected_radius = self._estimate_detection_radius(entity) / max(depth * half_fov_tan, 1e-6)
        if abs(projected_x) > 1.0 + projected_radius or abs(projected_y) > 1.0 + projected_radius:
            return None

        ray_local = np.array([projected_x * half_fov_tan, projected_y * half_fov_tan, -1.0], dtype=float)
        ray_local_norm = np.linalg.norm(ray_local)
        if ray_local_norm <= 1e-6:
            return None
        ray_local /= ray_local_norm

        world_direction = self._quat_rotate_vector(camera_rotation, ray_local)
        world_direction_norm = np.linalg.norm(world_direction)
        if world_direction_norm <= 1e-6:
            return None
        world_direction /= world_direction_norm

        ground_direction = world_direction.copy()
        ground_direction[1] = 0.0
        ground_direction_norm = np.linalg.norm(ground_direction)
        if ground_direction_norm > 1e-6:
            ground_direction /= ground_direction_norm
        else:
            ground_direction = np.zeros(3, dtype=float)

        tags = []
        entity_config = self._scene.get_entity_config_entry(entity.entity_id) if self._scene else None
        if entity_config:
            tags = list(entity_config.get("perception_tags") or [])

        return {
            "entity_id": entity.entity_id,
            "entity_type": entity.entity_type,
            "camera_id": camera.camera_id,
            "camera_name": camera.name,
            "projected": [float(projected_x), float(projected_y)],
            "apparent_radius": float(projected_radius),
            "distance": distance,
            "world_direction": world_direction.tolist(),
            "ground_direction": ground_direction.tolist(),
            "tags": tags,
        }

    def get_scalar_sensor_snapshot(self) -> dict:
        snapshot = {}

        if self.has_sensor("position"):
            snapshot["position"] = self.position.tolist()

        velocity = None
        if self.physics_id is not None:
            velocity, _ = self._physics.get_velocity(self.physics_id)

        if self.has_sensor("velocity"):
            snapshot["velocity"] = list(velocity) if velocity is not None else [0.0, 0.0, 0.0]

        if self.has_sensor("orientation"):
            snapshot["orientation"] = list(self._get_sensor_orientation_euler())

        if self.has_sensor("altimeter"):
            snapshot["altimeter"] = float(self.position[1])

        if self.has_sensor("speedometer"):
            if velocity is None:
                speed = 0.0
            else:
                speed = float(math.sqrt(velocity[0] * velocity[0] + velocity[2] * velocity[2]))
            snapshot["speedometer"] = speed

        if self.has_sensor("heading"):
            snapshot["heading"] = float(self._get_sensor_orientation_euler()[1])

        if self._proximity_sensors:
            snapshot["proximity"] = {
                sensor_id: self.get_proximity_sensor_reading(sensor_id)
                for sensor_id in self.get_proximity_sensor_ids()
            }

        return snapshot

    def _get_sensor_orientation_euler(self) -> tuple[float, float, float]:
        qx, qy, qz, qw = self.rotation

        sinp = 2 * (qw * qx - qy * qz)
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))

        siny = 2 * (qw * qy + qx * qz)
        cosy = 1 - 2 * (qx * qx + qy * qy)
        yaw = math.degrees(math.atan2(siny, cosy))

        sinr = 2 * (qw * qz + qx * qy)
        cosr = 1 - 2 * (qx * qx + qz * qz)
        roll = math.degrees(math.atan2(sinr, cosr))

        return (pitch, yaw, roll)

    def _estimate_detection_radius(self, vehicle) -> float:
        if self._scene is not None:
            entity_cfg = self._scene.get_entity_config_entry(vehicle.entity_id)
            if entity_cfg is not None:
                if entity_cfg.get("type") == "box" and entity_cfg.get("size"):
                    return float(np.linalg.norm(np.array(entity_cfg["size"], dtype=float) * 0.5))
                if entity_cfg.get("type") == "sphere" and entity_cfg.get("radius") is not None:
                    return float(entity_cfg.get("radius"))
                if entity_cfg.get("type") == "cylinder":
                    radius = float(entity_cfg.get("radius", 0.4))
                    height = float(entity_cfg.get("height", radius * 2.0))
                    return float(math.sqrt(radius * radius + (height * 0.5) * (height * 0.5)))

        physical_cfg = vehicle._config.get("physical", {}) if hasattr(vehicle, "_config") else {}
        dims = None
        if "dimensions" in physical_cfg:
            dims = physical_cfg.get("dimensions")
        elif "chassis_dimensions" in physical_cfg:
            dims = physical_cfg.get("chassis_dimensions")

        if dims:
            return float(np.linalg.norm(np.array(dims, dtype=float) * 0.5))

        collision_boxes = physical_cfg.get("collision_boxes", [])
        if collision_boxes:
            best = 0.4
            for box in collision_boxes:
                half_extents = box.get("half_extents")
                if half_extents is None:
                    dimensions = box.get("dimensions", [0.8, 0.8, 0.8])
                    half_extents = [float(v) * 0.5 for v in dimensions]
                best = max(best, float(np.linalg.norm(np.array(half_extents, dtype=float))))
            return best

        return 0.4

    @staticmethod
    def _quat_rotate_vector(quaternion, vector) -> np.ndarray:
        return Camera._rotate_vector_by_quaternion(vector, quaternion)

    @staticmethod
    def _quat_rotate_inverse_vector(quaternion, vector) -> np.ndarray:
        qx, qy, qz, qw = quaternion
        inverse = np.array([-qx, -qy, -qz, qw], dtype=float)
        return Camera._rotate_vector_by_quaternion(vector, inverse)

    # ─────────────────────────────────────────────────────────────
    # Collisioni
    # ─────────────────────────────────────────────────────────────

    def on_collision(self, other_entity_id: str, collision_data: dict):
        """
        Chiamato quando questo veicolo collide con un'altra entità.
        Può essere sovrascritta per comportamenti specifici.
        
        Args:
            other_entity_id:  ID dell'altra entità coinvolta
            collision_data:   Dati della collisione (posizione, normale, forza)
        """
        pass  # Default: nessuna reazione speciale

    # ─────────────────────────────────────────────────────────────
    # Stato
    # ─────────────────────────────────────────────────────────────

    def get_state(self) -> dict:
        """
        Stato corrente per gli aggiornamenti periodici al frontend.
        Estende Entity.get_state() con eventuali campi dinamici del veicolo.
        """
        state = super().get_state()
        state["debug_vector"] = dict(self._debug_vector)
        state["camera_overlays"] = copy.deepcopy(self._camera_overlays)
        state["sensor_snapshot"] = self.get_scalar_sensor_snapshot()
        return state
