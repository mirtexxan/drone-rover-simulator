"""
scene.py — Gestore della scena.

Responsabilità:
  - Carica la scena da un file JSON di configurazione
  - Crea le entità corrispondenti nel motore fisico (PhysicsEngine)
  - Crea i veicoli con le loro configurazioni specifiche
  - Mantiene il registro di tutte le entità attive
  - Serializza lo stato completo per il protocollo WebSocket

La scena è l'unico punto di accesso per aggiungere/rimuovere entità.
"""

import json
import os
import copy

from core.raw_camera_utils import clone_raw_camera_frame
from core.aruco_marker import ArucoMarkerEntity

from core.entity import Entity
from core.physics_engine import PhysicsEngine
from vehicles.aruco_vehicle import ArucoVehicle
from vehicles.drone import Drone
from vehicles.rover import Rover


class Scene:
    """
    Contenitore di tutte le entità nella simulazione.
    
    Uso:
        scene = Scene(physics_engine)
        scene.load_from_file("config/default_scene.json")
        # oppure
        scene.load_from_dict(scene_dict)
    """

    def __init__(self, physics_engine: PhysicsEngine, config_dir: str = "config"):
        self._physics = physics_engine
        self._config_dir = config_dir

        # Registro entità: { entity_id: Entity }
        self.entities: dict[str, Entity] = {}

        # Registro veicoli (sottoinsieme di entities): { vehicle_id: Drone|Rover }
        self.vehicles: dict = {}

        # Dati della scena per il frontend (inviati una volta alla connessione)
        self._scene_data = {}
        self._raw_camera_frames: dict[str, dict[str, dict]] = {}
        self._aruco_markers: dict[str, ArucoMarkerEntity] = {}

    # ─────────────────────────────────────────────────────────────
    # Caricamento scena
    # ─────────────────────────────────────────────────────────────

    def load_from_file(self, filepath: str):
        """Carica una scena da file JSON."""
        with open(filepath, "r", encoding="utf-8") as f:
            data = json.load(f)
        self.load_from_dict(data)

    def load_from_dict(self, data: dict):
        """
        Carica una scena da un dizionario (già parsato da JSON).
        Crea il terreno, gli ostacoli e i veicoli nel motore fisico.
        """
        self._scene_data = self._with_default_perimeter_walls(copy.deepcopy(data))
        self._aruco_markers = {}

        self._ensure_aruco_assets()

        # ── Terreno ──
        ground_cfg = self._scene_data.get("ground") or {}
        outer_floor = bool(ground_cfg.get("outer_floor", False))
        if outer_floor:
            self._physics.create_ground_plane()
        else:
            self._physics.create_ground_plane(
                width=float(ground_cfg.get("width", 50.0)),
                depth=float(ground_cfg.get("depth", 50.0)),
            )

        # ── Ostacoli ──
        for obs_cfg in self._scene_data.get("obstacles", []):
            self._create_obstacle(obs_cfg)

        # ── Veicoli ──
        for veh_cfg in self._scene_data.get("vehicles", []):
            self._create_vehicle(veh_cfg)

        # ── Marker ArUco ──
        self._create_aruco_markers()

    def _ensure_aruco_assets(self):
        marker_ids = self._collect_aruco_ids()
        if not marker_ids:
            return
        try:
            from scripting.aruco import ensure_aruco_images
        except Exception:
            return

        backend_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        output_dir = os.path.normpath(os.path.join(backend_dir, "..", "frontend", "static", "aruco"))
        ensure_aruco_images(output_dir, marker_ids=marker_ids)

    def _collect_aruco_ids(self) -> list[int]:
        marker_ids = []
        for marker_cfg in self._scene_data.get("aruco_markers", []):
            if "aruco_id" in marker_cfg:
                marker_ids.append(int(marker_cfg["aruco_id"]))
        for vehicle_cfg in self._scene_data.get("vehicles", []):
            for marker_cfg in vehicle_cfg.get("aruco_markers", []):
                if "aruco_id" in marker_cfg:
                    marker_ids.append(int(marker_cfg["aruco_id"]))
        return sorted(set(marker_ids))

    def _create_aruco_markers(self):
        for marker_cfg in self._scene_data.get("aruco_markers", []):
            self._create_aruco_marker(marker_cfg)

        for vehicle_cfg in self._scene_data.get("vehicles", []):
            for index, marker_cfg in enumerate(vehicle_cfg.get("aruco_markers", []), start=1):
                resolved_cfg = copy.deepcopy(marker_cfg)
                resolved_cfg.setdefault("id", f"{vehicle_cfg['id']}_aruco_{index}")
                resolved_cfg["attach_to"] = vehicle_cfg["id"]
                self._create_aruco_marker(resolved_cfg)

    def _create_aruco_marker(self, cfg: dict):
        marker = ArucoMarkerEntity(cfg)
        self.entities[marker.entity_id] = marker
        self._aruco_markers[marker.entity_id] = marker
        return marker

    def _with_default_perimeter_walls(self, data: dict) -> dict:
        ground_cfg = data.get("ground") or {}
        width = max(8.0, float(ground_cfg.get("width", 50.0)))
        depth = max(8.0, float(ground_cfg.get("depth", 50.0)))
        perimeter_cfg = data.get("perimeter_walls")
        if perimeter_cfg is False:
            return data

        perimeter_cfg = dict(perimeter_cfg or {})
        if perimeter_cfg.get("enabled") is False:
            return data
        thickness = max(0.4, float(perimeter_cfg.get("thickness", 1.2)))
        extend_to_sky = bool(perimeter_cfg.get("extend_to_sky", False) or perimeter_cfg.get("infinite_height", False))
        height = 250.0 if extend_to_sky else max(1.0, float(perimeter_cfg.get("height", 3.2)))
        color = perimeter_cfg.get("color", "#8a4b32")
        visible = bool(perimeter_cfg.get("visible", True))
        inset = max(0.0, float(perimeter_cfg.get("inset", thickness * 0.5)))
        y_pos = max(0.5, height * 0.5)

        existing_obstacles = list(data.get("obstacles") or [])
        filtered_obstacles = [
            obstacle for obstacle in existing_obstacles
            if not str(obstacle.get("id", "")).startswith("default_edge_wall_")
        ]

        half_w = width * 0.5 - inset
        half_d = depth * 0.5 - inset
        perimeter_walls = [
            {
                "id": "default_edge_wall_north",
                "type": "box",
                "position": [0.0, y_pos, -half_d],
                "size": [width, height, thickness],
                "color": color,
                "visible": visible,
                "mass": 0,
                "generated": "default_perimeter_wall",
            },
            {
                "id": "default_edge_wall_south",
                "type": "box",
                "position": [0.0, y_pos, half_d],
                "size": [width, height, thickness],
                "color": color,
                "visible": visible,
                "mass": 0,
                "generated": "default_perimeter_wall",
            },
            {
                "id": "default_edge_wall_west",
                "type": "box",
                "position": [-half_w, y_pos, 0.0],
                "size": [thickness, height, depth],
                "color": color,
                "visible": visible,
                "mass": 0,
                "generated": "default_perimeter_wall",
            },
            {
                "id": "default_edge_wall_east",
                "type": "box",
                "position": [half_w, y_pos, 0.0],
                "size": [thickness, height, depth],
                "color": color,
                "visible": visible,
                "mass": 0,
                "generated": "default_perimeter_wall",
            },
        ]

        data.setdefault("ground", {})
        data["ground"].setdefault("outer_floor", False)
        data["perimeter_walls"] = {
            "enabled": True,
            "thickness": thickness,
            "height": height,
            "color": color,
            "inset": inset,
            "visible": visible,
            "extend_to_sky": extend_to_sky,
        }
        data["obstacles"] = filtered_obstacles + perimeter_walls
        return data

    def _create_obstacle(self, cfg: dict):
        """
        Crea un ostacolo statico nella scena.
        Supporta: box, cylinder, sphere.
        """
        obs_id = cfg["id"]
        obs_type = cfg["type"]
        position = cfg["position"]
        mass = cfg.get("mass", 0)  # Default statico

        # Crea il body fisico a seconda del tipo
        if obs_type == "box":
            # size è [larghezza, altezza, profondità], half_extents è la metà
            size = cfg["size"]
            half = [s / 2 for s in size]
            physics_id = self._physics.create_box(position, half, mass)
        elif obs_type == "cylinder":
            physics_id = self._physics.create_cylinder(
                position, cfg["radius"], cfg["height"], mass)
        elif obs_type == "sphere":
            physics_id = self._physics.create_sphere(
                position, cfg["radius"], mass)
        else:
            print(f"[Scene] Tipo ostacolo sconosciuto: {obs_type}, ignoro '{obs_id}'")
            return

        # Crea l'entità logica
        entity = Entity(obs_id, obs_type, position=position)
        entity.physics_id = physics_id
        self.entities[obs_id] = entity

    def _create_vehicle(self, cfg: dict):
        """
        Crea un veicolo (drone o rover) con la sua configurazione specifica.
        """
        veh_id = cfg["id"]
        veh_type = cfg["type"]
        position = cfg["position"]

        # Carica la configurazione specifica del modello di veicolo
        config_file = cfg.get("config_file")
        vehicle_config = {}
        if config_file:
            config_path = os.path.join(self._config_dir, config_file)
            if os.path.exists(config_path):
                with open(config_path, "r", encoding="utf-8") as f:
                    vehicle_config = json.load(f)
            else:
                print(f"[Scene] Config non trovato: {config_path}, uso default")

        # Crea il veicolo specifico
        if veh_type == "drone":
            vehicle = Drone(veh_id, position, vehicle_config, self._physics)
        elif veh_type == "rover":
            vehicle = Rover(veh_id, position, vehicle_config, self._physics)
        elif veh_type == "aruco_vehicle":
            vehicle = ArucoVehicle(veh_id, position, vehicle_config, self._physics)
        else:
            print(f"[Scene] Tipo veicolo sconosciuto: {veh_type}, ignoro '{veh_id}'")
            return

        vehicle.set_scene(self)
        self.entities[veh_id] = vehicle
        self.vehicles[veh_id] = vehicle
        return vehicle

    def get_vehicle_config_entry(self, vehicle_id: str) -> dict | None:
        for vehicle_cfg in self._scene_data.get("vehicles", []):
            if vehicle_cfg.get("id") == vehicle_id:
                return vehicle_cfg
        return None

    def get_entity_config_entry(self, entity_id: str) -> dict | None:
        vehicle_cfg = self.get_vehicle_config_entry(entity_id)
        if vehicle_cfg is not None:
            return vehicle_cfg
        for marker_cfg in self._scene_data.get("aruco_markers", []):
            if marker_cfg.get("id") == entity_id:
                return marker_cfg
        for vehicle_cfg in self._scene_data.get("vehicles", []):
            for marker_cfg in vehicle_cfg.get("aruco_markers", []):
                if marker_cfg.get("id") == entity_id or f"{vehicle_cfg.get('id')}_aruco_" in entity_id:
                    return marker_cfg
        for obstacle_cfg in self._scene_data.get("obstacles", []):
            if obstacle_cfg.get("id") == entity_id:
                return obstacle_cfg
        return None

    def get_vehicle_init_data(self, vehicle_id: str) -> dict | None:
        vehicle = self.vehicles.get(vehicle_id)
        if vehicle is None:
            return None
        data = vehicle.get_init_data()
        vehicle_cfg = self.get_vehicle_config_entry(vehicle_id) or {}
        data["script"] = vehicle_cfg.get("script")
        data["perception_tags"] = list(vehicle_cfg.get("perception_tags") or [])
        return data

    def set_raw_camera_frame(self, vehicle_id: str, sensor_id: str, frame: dict):
        if not vehicle_id or not sensor_id or frame is None:
            return
        cloned = clone_raw_camera_frame(frame)
        if cloned is None:
            return
        vehicle_frames = self._raw_camera_frames.setdefault(vehicle_id, {})
        vehicle_frames[sensor_id] = cloned

    def get_raw_camera_frame(self, vehicle_id: str, sensor_id: str) -> dict | None:
        vehicle_frames = self._raw_camera_frames.get(vehicle_id)
        if not vehicle_frames:
            return None
        return clone_raw_camera_frame(vehicle_frames.get(sensor_id))

    def clear_raw_camera_frame(self, vehicle_id: str | None = None, sensor_id: str | None = None):
        if vehicle_id is None:
            self._raw_camera_frames = {}
            return

        vehicle_frames = self._raw_camera_frames.get(vehicle_id)
        if not vehicle_frames:
            return

        if sensor_id is None:
            self._raw_camera_frames.pop(vehicle_id, None)
            return

        vehicle_frames.pop(sensor_id, None)
        if not vehicle_frames:
            self._raw_camera_frames.pop(vehicle_id, None)

    # ─────────────────────────────────────────────────────────────
    # Serializzazione stato
    # ─────────────────────────────────────────────────────────────

    def get_init_data(self) -> dict:
        """
        Restituisce i dati completi della scena per l'inizializzazione del frontend.
        Inviato una sola volta quando il client si connette.
        Include: configurazione terreno, ostacoli (con forme/colori), veicoli.
        """
        return {
            "type": "scene_init",
            "data": {
                "ground": self._scene_data.get("ground", {}),
                "ambient_light": self._scene_data.get("ambient_light", {}),
                "directional_light": self._scene_data.get("directional_light", {}),
                "obstacles": self._scene_data.get("obstacles", []),
                "aruco_markers": self._get_aruco_markers_init_data(),
                "vehicles": self._get_vehicles_init_data(),
            }
        }

    def _get_aruco_markers_init_data(self) -> list:
        return [marker.get_init_data() for marker in self._aruco_markers.values()]

    def _get_vehicles_init_data(self) -> list:
        """
        Dati iniziali completi dei veicoli (includono config visiva).
        """
        vehicles_data = []
        for veh_id, vehicle in self.vehicles.items():
            vehicles_data.append(self.get_vehicle_init_data(veh_id) or vehicle.get_init_data())
        return vehicles_data

    def get_state_update(self) -> dict:
        """
        Restituisce lo stato corrente di tutti i veicoli.
        Inviato ad ogni tick (~60 Hz) a tutti i client connessi.
        Contiene solo dati che cambiano: posizione, rotazione, stato motori.
        """
        vehicles_state = {}
        for veh_id, vehicle in self.vehicles.items():
            vehicles_state[veh_id] = vehicle.get_state()
        marker_state = {}
        for marker_id, marker in self._aruco_markers.items():
            if marker.requires_world_state_updates():
                marker_state[marker_id] = marker.get_state()
        return {
            "type": "state_update",
            "data": {
                "vehicles": vehicles_state,
                "aruco_markers": marker_state,
            }
        }

    def get_scene_config(self, include_live_state: bool = False) -> dict:
        """Restituisce una copia serializzabile della configurazione scena corrente."""
        scene_data = copy.deepcopy(self._scene_data)
        if not include_live_state:
            return scene_data

        live_by_id = {}
        for vehicle_id, vehicle in self.vehicles.items():
            live_by_id[vehicle_id] = {
                "position": vehicle.position.tolist(),
                "rotation": vehicle.rotation.tolist(),
            }

        for vehicle_cfg in scene_data.get("vehicles", []):
            live_state = live_by_id.get(vehicle_cfg.get("id"))
            if not live_state:
                continue
            vehicle_cfg["position"] = live_state["position"]
            vehicle_cfg["rotation"] = live_state["rotation"]

        marker_live_by_id = {
            marker_id: {
                "position": marker.position.tolist(),
                "rotation": marker.rotation.tolist(),
            }
            for marker_id, marker in self._aruco_markers.items()
        }
        for marker_cfg in scene_data.get("aruco_markers", []):
            live_state = marker_live_by_id.get(marker_cfg.get("id"))
            if not live_state:
                continue
            marker_cfg["position"] = live_state["position"]
            marker_cfg["rotation"] = live_state["rotation"]

        return scene_data

    def add_vehicle(self, cfg: dict):
        vehicle = self._create_vehicle(cfg)
        if vehicle is None:
            return None
        self._scene_data.setdefault("vehicles", []).append(copy.deepcopy(cfg))
        return vehicle

    def remove_vehicle(self, vehicle_id: str) -> bool:
        vehicle = self.vehicles.pop(vehicle_id, None)
        entity = self.entities.pop(vehicle_id, None)
        target = vehicle or entity
        if target is None:
            return False
        if target.physics_id is not None:
            self._physics.remove_body(target.physics_id)
        self._scene_data["vehicles"] = [
            vehicle_cfg
            for vehicle_cfg in self._scene_data.get("vehicles", [])
            if vehicle_cfg.get("id") != vehicle_id
        ]
        return True

    # ─────────────────────────────────────────────────────────────
    # Aggiornamento
    # ─────────────────────────────────────────────────────────────

    def sync_all_from_physics(self):
        """
        Sincronizza tutte le entità con il motore fisico.
        Chiamato dopo ogni step fisico.
        """
        for entity in self.entities.values():
            entity.sync_from_physics(self._physics)

    def update_dynamic_entities(self, sim_time: float):
        for marker in self._aruco_markers.values():
            marker.update(sim_time, self)

    def get_vehicle(self, vehicle_id: str):
        """Restituisce un veicolo per ID, o None."""
        return self.vehicles.get(vehicle_id)

    def get_vehicle_ids(self) -> list:
        """Lista degli ID di tutti i veicoli nella scena."""
        return list(self.vehicles.keys())

    def get_metrics(self) -> dict:
        """Metriche sintetiche della scena corrente per debug/performance."""
        return {
            "entity_count": len(self.entities),
            "vehicle_count": len(self.vehicles),
            "obstacle_count": len(self.entities) - len(self.vehicles) - len(self._aruco_markers),
            "aruco_marker_count": len(self._aruco_markers),
        }
