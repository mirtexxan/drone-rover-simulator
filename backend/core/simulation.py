"""
simulation.py — Loop principale di simulazione.

Orchestratore centrale: coordina fisica, veicoli, scripting e rete.

Il loop gira a tick rate fisso (default 60 Hz). Ad ogni tick:
  1. Processa gli input ricevuti dai client
  2. Esegue gli script degli studenti (ScriptManager)
  3. Aggiorna i veicoli (applicano forze al motore fisico)
  4. Step del motore fisico (PyBullet)
  5. Sincronizza le entità con lo stato fisico
  6. Rileva e notifica collisioni
  7. Prepara l'aggiornamento stato da inviare ai client

Il loop è asincrono (asyncio) per integrarsi con il WebSocket server.
"""

import asyncio
import copy
import json
import os
import time

from core.physics_engine import create_physics_engine
from core.scene import Scene
from core.timing_profiler import TimingProfiler
from scripting.script_manager import ScriptManager


class Simulation:
    """
    Orchestratore della simulazione.
    
    Uso:
        sim = Simulation()
        sim.load_scene("config/default_scene.json")
        await sim.run()  # Avvia il loop (bloccante)
    """

    # Tick rate della simulazione in Hz
    TICK_RATE = 60
    TICK_DT = 1.0 / TICK_RATE
    TIMING_ENV_FLAG = "SIM_TIMING"
    TIMING_OUTPUT_ENV = "SIM_TIMING_OUTPUT"
    VEHICLE_TEMPLATES = {
        "drone_default": {
            "label": "Drone Standard",
            "type": "drone",
            "config_file": "drone_default.json",
            "base_id": "drone",
            "description": "Quadricottero bilanciato per test generici.",
        },
        "drone_racer": {
            "label": "Drone Racer",
            "type": "drone",
            "config_file": "drone_racer.json",
            "base_id": "racer",
            "description": "Drone piu rapido e nervoso, assetto compatto.",
        },
        "drone_patrol": {
            "label": "Drone Patrol",
            "type": "drone",
            "config_file": "drone_default.json",
            "base_id": "patrol",
            "description": "Drone autonomo in pattugliamento per test dinamici di tracking.",
            "script": "scripting/examples/simple_patrol.py",
            "script_config": {
                "detector_interval": 0.18,
                "raw_camera_sources": ["front_cam"],
            },
        },
        "rover_default": {
            "label": "Rover Explorer",
            "type": "rover",
            "config_file": "rover_default.json",
            "base_id": "rover",
            "description": "Rover standard stabile e versatile.",
        },
        "rover_scout": {
            "label": "Rover Scout",
            "type": "rover",
            "config_file": "rover_scout.json",
            "base_id": "scout",
            "description": "Rover corto e sterzante, piu agile ma meno composto.",
        },
        "rover_target_follower": {
            "label": "Rover Follower",
            "type": "rover",
            "config_file": "rover_default.json",
            "base_id": "follower",
            "description": "Rover autonomo: segue un drone visibile usando le camere frontale e alta.",
            "script": "scripting/examples/target_follow_rover.py",
            "script_config": {
                "target_bbox_area": 0.02,
                "stop_bbox_area": 0.055,
                "max_throttle": 0.82,
                "search_brake": 0.65,
                "detector_interval": 0.14,
                "raw_camera_sources": ["front_cam", "up_cam"],
            },
        },
        "rover_target_palette": {
            "label": "Rover Follower Palette",
            "type": "rover",
            "config_file": "rover_default.json",
            "base_id": "palette",
            "description": "Follower raw-camera con detector a palette RGB ombreggiata.",
            "script": "scripting/examples/target_follow_rover_palette.py",
            "script_config": {
                "target_bbox_area": 0.02,
                "stop_bbox_area": 0.055,
                "max_throttle": 0.82,
                "search_brake": 0.65,
                "detector_interval": 0.14,
                "raw_camera_sources": ["front_cam", "up_cam"],
            },
        },
        "rover_target_blue": {
            "label": "Rover Follower Blue",
            "type": "rover",
            "config_file": "rover_default.json",
            "base_id": "blue",
            "description": "Follower raw-camera con detector blue-dominant robusto alla luce.",
            "script": "scripting/examples/target_follow_rover_blue_dominant.py",
            "script_config": {
                "target_bbox_area": 0.02,
                "stop_bbox_area": 0.055,
                "max_throttle": 0.82,
                "search_brake": 0.65,
                "detector_interval": 0.14,
                "raw_camera_sources": ["front_cam", "up_cam"],
            },
        },
        "rover_target_frontcam": {
            "label": "Rover Follower FrontCam",
            "type": "rover",
            "config_file": "rover_default.json",
            "base_id": "frontfollow",
            "description": "Follower raw-camera con sola camera frontale per ridurre rumore e costo.",
            "script": "scripting/examples/target_follow_rover_frontcam.py",
            "script_config": {
                "target_bbox_area": 0.02,
                "stop_bbox_area": 0.055,
                "max_throttle": 0.82,
                "search_brake": 0.65,
                "detector_interval": 0.14,
                "raw_camera_sources": ["front_cam"],
            },
        },
        "rover_aruco_top_follower": {
            "label": "Rover ArUco Top",
            "type": "rover",
            "config_file": "rover_default.json",
            "base_id": "arucorover",
            "description": "Rover autonomo: segue un marker ArUco con la camera alta e prova ad aggirare gli ostacoli.",
            "script": "scripting/examples/aruco_follow_rover.py",
            "script_config": {
                "camera_id": "up_cam",
                "target_vehicle_id": "aruco_target_1",
                "target_bbox_area": 0.02,
                "stop_bbox_area": 0.06,
                "detector_interval": 0.12,
                "raw_camera_sources": ["up_cam"],
            },
        },
        "rover_zigzag": {
            "label": "Rover ZigZag",
            "type": "rover",
            "config_file": "rover_scout.json",
            "base_id": "zigzag",
            "description": "Rover dimostrativo: avanza facendo zig-zag con parametri modificabili.",
            "script": "scripting/examples/rover_zigzag.py",
            "script_config": {
                "cruise_throttle": 0.72,
                "steering_amplitude": 0.82,
                "switch_interval": 1.35,
            },
        },
        "drone_takeoff_spin": {
            "label": "Drone Takeoff Spin",
            "type": "drone",
            "config_file": "drone_default.json",
            "base_id": "spin",
            "description": "Drone dimostrativo: decollo semplice e rotazione continua.",
            "script": "scripting/examples/drone_takeoff_spin.py",
            "script_config": {
                "target_altitude": 2.8,
                "yaw_rate": 0.45,
                "forward_speed": 0.18,
            },
        },
        "drone_aruco_spotter": {
            "label": "Drone ArUco Spotter",
            "type": "drone",
            "config_file": "drone_default.json",
            "base_id": "aruco_spotter",
            "description": "Drone a guida manuale con script che legge il raw stream e segnala marker ArUco visibili.",
            "script": "scripting/examples/aruco_spotter_drone.py",
            "script_config": {
                "camera_id": "front_cam",
                "detector_interval": 0.15,
                "detector_width": 480,
                "detector_height": 360,
                "raw_camera_resolution": [640, 360],
                "raw_camera_fps": 12,
                "raw_camera_sources": ["front_cam"],
            },
        },
        "aruco_target": {
            "label": "ArUco Target",
            "type": "aruco_vehicle",
            "config_file": "aruco_vehicle_default.json",
            "base_id": "aruco_target",
            "description": "Marker ArUco volante controllabile come bersaglio mobile.",
        },
    }

    def __init__(self, config_dir: str = "config"):
        self._config_dir = config_dir
        self._timing_enabled = self._env_flag(self.TIMING_ENV_FLAG)
        self._timing_output_path = self._resolve_timing_output_path() if self._timing_enabled else None

        # Motore fisico (PyBullet se disponibile, altrimenti fallback numpy)
        self.physics = create_physics_engine()
        self.physics.initialize()
        self.physics.set_timing_enabled(self._timing_enabled)

        # Scena (gestisce entità e veicoli)
        self.scene = Scene(self.physics, config_dir=config_dir)

        # Gestore script studenti
        self.script_manager = ScriptManager()

        # Stato simulazione
        self._running = False
        self._paused = False
        self._tick_count = 0
        self._sim_time = 0.0

        # Callback per inviare aggiornamenti ai client
        # Impostato da ws_server.py: broadcast_fn(message_dict)
        self._broadcast_fn = None

        # Coda input ricevuti dai client (thread-safe non necessario
        # perché tutto gira nello stesso event loop asyncio)
        self._input_queue: list[dict] = []
        self._scene_refresh_requested = False
        self._current_scene_file = None
        self._pending_messages: list[dict] = []
        self._recent_collision_alerts: dict[tuple[str, str], float] = {}
        self._timing_profiler = TimingProfiler(self._timing_enabled, self._timing_output_path)

        if self._timing_enabled:
            print(f"[Timing] Profiling attivo -> {self._timing_output_path}")
            self._timing_profiler.log_event("session_start", {
                "tick_rate": self.TICK_RATE,
                "tick_dt": self.TICK_DT,
                "config_dir": self._config_dir,
            })

    # ─────────────────────────────────────────────────────────────
    # Setup
    # ─────────────────────────────────────────────────────────────

    def load_scene(self, scene_path: str):
        """Carica una scena da file JSON."""
        resolved_path = self._resolve_config_path(scene_path)
        with open(resolved_path, "r", encoding="utf-8") as f:
            scene_data = json.load(f)

        self._current_scene_file = os.path.basename(resolved_path)
        self._rebuild_world(scene_data)
        print(f"[Sim] Scena caricata: {self._current_scene_file}")
        print(f"[Sim] Veicoli: {self.scene.get_vehicle_ids()}")
        if self._timing_enabled:
            self._timing_profiler.log_event("scene_loaded", {
                "scene_file": self._current_scene_file,
                **self._get_scene_runtime_metrics(),
                **self.physics.get_body_counts(),
            })

    def _resolve_config_path(self, scene_path: str) -> str:
        if os.path.isabs(scene_path):
            return scene_path
        normalized_path = os.path.normpath(scene_path)
        if os.path.exists(normalized_path):
            return normalized_path
        return os.path.normpath(os.path.join(self._config_dir, normalized_path))

    @staticmethod
    def _env_flag(name: str) -> bool:
        value = os.environ.get(name, "")
        return value.lower() in {"1", "true", "yes", "on"}

    def _resolve_timing_output_path(self) -> str:
        configured = os.environ.get(self.TIMING_OUTPUT_ENV)
        if configured:
            return configured
        backend_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        return os.path.join(backend_dir, "output", "timing")

    def _rebuild_world(self, scene_data: dict):
        self.physics.shutdown()
        self.physics = create_physics_engine()
        self.physics.initialize()
        self.physics.set_timing_enabled(self._timing_enabled)
        self.scene = Scene(self.physics, config_dir=self._config_dir)
        self.script_manager = ScriptManager()
        self.scene.load_from_dict(scene_data)
        self._load_configured_scripts()

    def _get_backend_root(self) -> str:
        return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    def _resolve_script_path(self, script_path: str) -> str:
        if os.path.isabs(script_path):
            return script_path
        normalized_path = os.path.normpath(script_path)
        if os.path.exists(normalized_path):
            return normalized_path

        backend_path = os.path.join(self._get_backend_root(), normalized_path)
        if os.path.exists(backend_path):
            return backend_path

        return os.path.normpath(os.path.join(self._config_dir, normalized_path))

    def _load_vehicle_script(self, vehicle_cfg: dict) -> bool:
        script_path = vehicle_cfg.get("script")
        vehicle_id = vehicle_cfg.get("id")
        if not script_path or not vehicle_id:
            return False

        return self.script_manager.load_script(
            vehicle_id,
            self._resolve_script_path(script_path),
            vehicle_cfg.get("script_class"),
            vehicle_cfg.get("script_config"),
        )

    def _get_vehicle_script_status(self, vehicle_id: str) -> dict:
        has_script = self.script_manager.has_script(vehicle_id)
        return {
            "has_script": has_script,
            "script_enabled": self.script_manager.is_script_enabled(vehicle_id) if has_script else False,
        }

    def _annotate_vehicle_payload(self, vehicle_data: dict | None) -> dict | None:
        if vehicle_data is None:
            return None
        vehicle_id = vehicle_data.get("id") or vehicle_data.get("vehicle_id")
        if not vehicle_id:
            return vehicle_data
        vehicle_cfg = self.scene.get_vehicle_config_entry(vehicle_id) or {}
        vehicle_data["script_config"] = copy.deepcopy(vehicle_cfg.get("script_config") or {})
        vehicle_data.update(self._get_vehicle_script_status(vehicle_id))
        return vehicle_data

    def _set_vehicle_script_enabled(self, vehicle_id: str, enabled: bool):
        if not vehicle_id:
            return
        changed = self.script_manager.set_script_enabled(vehicle_id, enabled)
        if not changed:
            return
        self._queue_message({
            "type": "scene_vehicle_script_changed",
            "data": {
                "vehicle_id": vehicle_id,
                **self._get_vehicle_script_status(vehicle_id),
            }
        })

    def _load_configured_scripts(self):
        for vehicle_cfg in self.scene.get_scene_config().get("vehicles", []):
            self._load_vehicle_script(vehicle_cfg)

    def _request_scene_refresh(self):
        self._scene_refresh_requested = True

    def _queue_message(self, message: dict):
        self._pending_messages.append(message)

    def _load_runtime_scene(self, scene_file: str):
        requested_scene = os.path.basename(scene_file)
        previous_scene = self._current_scene_file
        if requested_scene == previous_scene:
            return
        self.load_scene(scene_file)
        if self._timing_enabled:
            self._timing_profiler.log_event("scene_changed", {
                "tick": self._tick_count,
                "sim_time": self._sim_time,
                "from_scene_file": previous_scene,
                "to_scene_file": self._current_scene_file,
                **self._get_scene_runtime_metrics(),
                **self.physics.get_body_counts(),
            })
        self._request_scene_refresh()

    def _get_scene_definition(self, live_state: bool = False) -> dict:
        return self.scene.get_scene_config(include_live_state=live_state)

    def _next_vehicle_id(self, prefix: str) -> str:
        existing_ids = set(self.scene.vehicles.keys())
        index = 1
        candidate = f"{prefix}_{index}"
        while candidate in existing_ids:
            index += 1
            candidate = f"{prefix}_{index}"
        return candidate

    def _get_spawn_position(self, vehicle_type: str) -> list[float]:
        same_type = sum(1 for vehicle in self.scene.vehicles.values()
                        if vehicle.entity_type == vehicle_type)
        lane = same_type % 4
        row = same_type // 4
        x = -6.0 + lane * 3.5
        z = 8.0 + row * 3.5
        y = 2.0 if vehicle_type in {"drone", "aruco_vehicle"} else 0.1
        return [x, y, z]

    def _add_vehicle_from_template(self, template_id: str):
        template = self.VEHICLE_TEMPLATES.get(template_id)
        if not template:
            return

        vehicle_cfg = {
            "id": self._next_vehicle_id(template["base_id"]),
            "type": template["type"],
            "position": self._get_spawn_position(template["type"]),
            "rotation": [0, 0, 0],
            "config_file": template["config_file"],
            "script": template.get("script"),
            "script_config": copy.deepcopy(template.get("script_config") or {}),
        }
        vehicle = self.scene.add_vehicle(vehicle_cfg)
        if not vehicle:
            return
        self._load_vehicle_script(vehicle_cfg)
        if self._timing_enabled:
            self._timing_profiler.log_event("vehicle_added", {
                "template_id": template_id,
                "vehicle_id": vehicle.entity_id,
                **self._get_scene_runtime_metrics(),
                **self.physics.get_body_counts(),
            })
        self._queue_message({
            "type": "scene_vehicle_added",
            "data": {
                "vehicle": self._annotate_vehicle_payload(self.scene.get_vehicle_init_data(vehicle.entity_id)),
            }
        })

    def _remove_vehicle(self, vehicle_id: str):
        self.script_manager.unload_script(vehicle_id)
        if not self.scene.remove_vehicle(vehicle_id):
            return
        if self._timing_enabled:
            self._timing_profiler.log_event("vehicle_removed", {
                "vehicle_id": vehicle_id,
                **self._get_scene_runtime_metrics(),
                **self.physics.get_body_counts(),
            })
        self._queue_message({
            "type": "scene_vehicle_removed",
            "data": {
                "vehicle_id": vehicle_id,
            }
        })

    def _log_debug_note(self, data: dict):
        note = str(data.get("note", "")).strip()
        if not note:
            return

        note = note[:500]
        print(f"[DebugNote] {note}")

        if not self._timing_enabled:
            return

        self._timing_profiler.log_event("debug_note", {
            "tick": self._tick_count,
            "sim_time": self._sim_time,
            "note": note,
            "scene_file": data.get("scene_file") or self._current_scene_file,
            "selected_vehicle_id": data.get("selected_vehicle_id"),
            "ui_debug_mode": bool(data.get("ui_debug_mode")),
            **self._get_scene_runtime_metrics(),
            **self.physics.get_body_counts(),
        })

    def _log_perf_metrics(self, data: dict):
        source = str(data.get("source", "frontend")).strip() or "frontend"
        label = str(data.get("label", "perf")).strip() or "perf"
        summary = data.get("summary") or {}

        if self._timing_enabled:
            self._timing_profiler.log_event("perf_metrics", {
                "tick": self._tick_count,
                "sim_time": self._sim_time,
                "source": source,
                "label": label,
                "scene_file": data.get("scene_file") or self._current_scene_file,
                "selected_vehicle_id": data.get("selected_vehicle_id"),
                "summary": summary,
                "details": data.get("details") or {},
                **self._get_scene_runtime_metrics(),
                **self.physics.get_body_counts(),
            })

    def _get_available_scenes(self) -> list[dict]:
        scenes = []
        for filename in sorted(os.listdir(self._config_dir)):
            if not filename.endswith("_scene.json"):
                continue
            path = os.path.join(self._config_dir, filename)
            try:
                with open(path, "r", encoding="utf-8") as f:
                    data = json.load(f)
            except (OSError, json.JSONDecodeError):
                continue
            scenes.append({
                "id": filename,
                "name": data.get("name", filename),
                "description": data.get("description", ""),
            })
        return scenes

    def _get_vehicle_templates(self) -> list[dict]:
        templates = []
        for template_id, template in self.VEHICLE_TEMPLATES.items():
            templates.append({
                "id": template_id,
                "label": template["label"],
                "type": template["type"],
                "description": template["description"],
                "config_file": template["config_file"],
            })
        return templates

    def set_broadcast_fn(self, fn):
        """
        Imposta la funzione per inviare messaggi a tutti i client WebSocket.
        Chiamato dal server di rete all'avvio.
        """
        self._broadcast_fn = fn

    def store_raw_camera_frame(self, vehicle_id: str, sensor_id: str, frame: dict):
        self.scene.set_raw_camera_frame(vehicle_id, sensor_id, frame)

    def get_raw_camera_frame(self, vehicle_id: str, sensor_id: str) -> dict | None:
        return self.scene.get_raw_camera_frame(vehicle_id, sensor_id)

    # ─────────────────────────────────────────────────────────────
    # Input
    # ─────────────────────────────────────────────────────────────

    def queue_input(self, message: dict):
        """
        Accoda un messaggio di input ricevuto da un client.
        Verrà processato al prossimo tick.
        """
        self._input_queue.append(message)

    def _process_inputs(self) -> dict:
        """Processa tutti gli input in coda."""
        processed = 0
        by_type = {
            "input": 0,
            "select_vehicle": 0,
            "camera_mode": 0,
            "load_scene": 0,
            "add_vehicle": 0,
            "remove_vehicle": 0,
            "set_script_enabled": 0,
            "debug_note": 0,
            "perf_metrics": 0,
            "other": 0,
        }

        while self._input_queue:
            msg = self._input_queue.pop(0)
            msg_type = msg.get("type", "")
            processed += 1
            if msg_type in by_type:
                by_type[msg_type] += 1
            else:
                by_type["other"] += 1

            if msg_type == "input":
                # Input di controllo veicolo
                data = msg.get("data", {})
                vehicle_id = data.get("vehicle_id")
                actions = data.get("actions", {})
                vehicle = self.scene.get_vehicle(vehicle_id)
                if vehicle:
                    vehicle.apply_input(actions)

            elif msg_type == "select_vehicle":
                # Cambio veicolo selezionato (gestito lato client)
                pass

            elif msg_type == "camera_mode":
                # Cambio camera (gestito lato client)
                pass

            elif msg_type == "load_scene":
                data = msg.get("data", {})
                scene_file = data.get("scene_file")
                if scene_file:
                    self._load_runtime_scene(scene_file)

            elif msg_type == "add_vehicle":
                data = msg.get("data", {})
                template_id = data.get("template_id")
                if template_id:
                    self._add_vehicle_from_template(template_id)

            elif msg_type == "remove_vehicle":
                data = msg.get("data", {})
                vehicle_id = data.get("vehicle_id")
                if vehicle_id:
                    self._remove_vehicle(vehicle_id)

            elif msg_type == "set_script_enabled":
                data = msg.get("data", {})
                vehicle_id = data.get("vehicle_id")
                enabled = data.get("enabled")
                if vehicle_id is not None and isinstance(enabled, bool):
                    self._set_vehicle_script_enabled(vehicle_id, enabled)

            elif msg_type == "debug_note":
                data = msg.get("data", {})
                self._log_debug_note(data)

            elif msg_type == "perf_metrics":
                data = msg.get("data", {})
                self._log_perf_metrics(data)

        return {
            "processed_input_messages": processed,
            "input_message_counts": by_type,
        }

    # ─────────────────────────────────────────────────────────────
    # Collisioni
    # ─────────────────────────────────────────────────────────────

    def _process_collisions(self) -> dict:
        """
        Legge le collisioni dal motore fisico e notifica i veicoli coinvolti.
        """
        collisions = self.physics.get_collisions()
        vehicle_callbacks = 0
        script_notifications = 0
        resolved_collisions = 0

        # Mappa physics_id → entity_id per risolvere le collisioni
        id_map = {}
        for entity in self.scene.entities.values():
            if entity.physics_id is not None:
                id_map[entity.physics_id] = entity.entity_id

        for col in collisions:
            entity_a_id = id_map.get(col["body_a"])
            entity_b_id = id_map.get(col["body_b"])

            if entity_a_id is None or entity_b_id is None:
                continue  # Collisione con il terreno o body non tracciato

            resolved_collisions += 1

            # Notifica i veicoli coinvolti
            vehicle_a = self.scene.vehicles.get(entity_a_id)
            vehicle_b = self.scene.vehicles.get(entity_b_id)

            if vehicle_a:
                vehicle_a.on_collision(entity_b_id, col)
                vehicle_callbacks += 1
            if vehicle_b:
                vehicle_b.on_collision(entity_a_id, col)
                vehicle_callbacks += 1

            # Notifica anche gli script
            self.script_manager.notify_collision(entity_a_id, entity_b_id, col)
            script_notifications += 1
            self._queue_collision_alert(entity_a_id, entity_b_id, col)

        return {
            "collision_count": len(collisions),
            "resolved_collision_count": resolved_collisions,
            "vehicle_collision_callbacks": vehicle_callbacks,
            "script_collision_notifications": script_notifications,
        }

    def _queue_collision_alert(self, entity_a_id: str, entity_b_id: str, collision_data: dict):
        if not entity_a_id or not entity_b_id:
            return
        ordered_ids = sorted((entity_a_id, entity_b_id))
        pair = (ordered_ids[0], ordered_ids[1])
        now = time.perf_counter()
        last_alert_at = self._recent_collision_alerts.get(pair, 0.0)
        if now - last_alert_at < 1.0:
            return
        self._recent_collision_alerts[pair] = now

        self._queue_message({
            "type": "collision",
            "data": {
                "entity_a_id": entity_a_id,
                "entity_b_id": entity_b_id,
                "message": f"Collisione: {entity_a_id} contro {entity_b_id}. Attento!",
                "position": collision_data.get("position"),
                "normal": collision_data.get("normal"),
            }
        })

    def _get_scene_runtime_metrics(self) -> dict:
        scene_metrics = self.scene.get_metrics()
        type_counts = {}
        for vehicle in self.scene.vehicles.values():
            type_counts[vehicle.entity_type] = type_counts.get(vehicle.entity_type, 0) + 1

        return {
            **scene_metrics,
            "vehicle_type_counts": type_counts,
            "current_scene_file": self._current_scene_file,
        }

    # ─────────────────────────────────────────────────────────────
    # Loop principale
    # ─────────────────────────────────────────────────────────────

    async def run(self):
        """
        Loop principale della simulazione. Gira a TICK_RATE Hz.

        Usa un accumulator pattern: misura il tempo reale trascorso,
        esegue tick fissi e dorme per il resto. Manda lo stato ai client
        una volta per iterazione del loop esterno.
        """
        self._running = True
        print(f"[Sim] Simulazione avviata a {self.TICK_RATE} Hz")

        last_time = time.perf_counter()
        accumulator = 0.0

        while self._running:
            now = time.perf_counter()
            frame_time = now - last_time
            last_time = now

            # Cap frame_time per evitare spiral of death dopo pause debugger
            if frame_time > 0.1:
                frame_time = 0.1

            accumulator += frame_time
            did_step = False

            while accumulator >= self.TICK_DT and not self._paused:
                tick_index = self._tick_count + 1
                if self._timing_enabled:
                    tick_started_at = time.perf_counter()
                    accumulator_before = accumulator
                    queued_inputs_before = len(self._input_queue)

                    section_start = time.perf_counter()
                    input_metrics = self._process_inputs()
                    process_inputs_ms = (time.perf_counter() - section_start) * 1000.0

                    section_start = time.perf_counter()
                    script_metrics = self.script_manager.tick(self.TICK_DT, self.scene.vehicles)
                    script_tick_ms = (time.perf_counter() - section_start) * 1000.0

                    section_start = time.perf_counter()
                    for vehicle in self.scene.vehicles.values():
                        vehicle.update(self.TICK_DT)
                    vehicle_update_ms = (time.perf_counter() - section_start) * 1000.0

                    section_start = time.perf_counter()
                    self.physics.step()
                    physics_step_ms = (time.perf_counter() - section_start) * 1000.0
                    physics_step_metrics = self.physics.get_last_step_metrics()

                    section_start = time.perf_counter()
                    self.scene.sync_all_from_physics()
                    self.scene.update_dynamic_entities(self._sim_time + self.TICK_DT)
                    sync_all_from_physics_ms = (time.perf_counter() - section_start) * 1000.0

                    section_start = time.perf_counter()
                    collision_metrics = self._process_collisions()
                    process_collisions_ms = (time.perf_counter() - section_start) * 1000.0
                else:
                    self._process_inputs()
                    self.script_manager.tick(self.TICK_DT, self.scene.vehicles)
                    for vehicle in self.scene.vehicles.values():
                        vehicle.update(self.TICK_DT)
                    self.physics.step()
                    self.scene.sync_all_from_physics()
                    self.scene.update_dynamic_entities(self._sim_time + self.TICK_DT)
                    self._process_collisions()

                self._tick_count += 1
                self._sim_time += self.TICK_DT
                accumulator -= self.TICK_DT
                did_step = True

                if self._timing_enabled:
                    self._timing_profiler.log_event("tick", {
                        "tick": tick_index,
                        "sim_time": self._sim_time,
                        "frame_time_ms": frame_time * 1000.0,
                        "accumulator_before_ms": accumulator_before * 1000.0,
                        "accumulator_after_ms": accumulator * 1000.0,
                        "queued_inputs_before": queued_inputs_before,
                        "queued_inputs_after": len(self._input_queue),
                        **self._get_scene_runtime_metrics(),
                        **self.physics.get_body_counts(),
                        **input_metrics,
                        **collision_metrics,
                        "script_metrics": script_metrics,
                        "timings_ms": {
                            "tick_total_ms": (time.perf_counter() - tick_started_at) * 1000.0,
                            "process_inputs": process_inputs_ms,
                            "script_tick": script_tick_ms,
                            "vehicle_update": vehicle_update_ms,
                            "physics_step_wrapper": physics_step_ms,
                            "sync_all_from_physics": sync_all_from_physics_ms,
                            "process_collisions": process_collisions_ms,
                        },
                        "physics_step_metrics": physics_step_metrics,
                    })

            # ── 7. Invia stato aggiornato ai client (una volta per frame) ──
            if self._broadcast_fn and self._pending_messages:
                pending_count = len(self._pending_messages)
                broadcast_started_at = time.perf_counter() if self._timing_enabled else 0.0
                while self._pending_messages:
                    await self._broadcast_fn(self._pending_messages.pop(0))
                if self._timing_enabled:
                    pending_messages_ms = (time.perf_counter() - broadcast_started_at) * 1000.0
                    self._timing_profiler.log_event("broadcast", {
                        "tick": self._tick_count,
                        **self._get_scene_runtime_metrics(),
                        "broadcast_type": "pending_messages",
                        "message_count": pending_count,
                        "duration_ms": pending_messages_ms,
                    })

            if did_step and self._broadcast_fn and self._scene_refresh_requested:
                section_start = time.perf_counter() if self._timing_enabled else 0.0
                await self._broadcast_fn(self.get_scene_init_data())
                self._scene_refresh_requested = False
                if self._timing_enabled:
                    scene_refresh_ms = (time.perf_counter() - section_start) * 1000.0
                    self._timing_profiler.log_event("broadcast", {
                        "tick": self._tick_count,
                        **self._get_scene_runtime_metrics(),
                        "broadcast_type": "scene_refresh",
                        "message_count": 1,
                        "duration_ms": scene_refresh_ms,
                    })

            if did_step and self._broadcast_fn:
                section_start = time.perf_counter() if self._timing_enabled else 0.0
                state = self.scene.get_state_update()
                for vehicle_id, vehicle_state in state.get("data", {}).get("vehicles", {}).items():
                    vehicle_state.update(self._get_vehicle_script_status(vehicle_id))
                if self._timing_enabled:
                    state_serialize_ms = (time.perf_counter() - section_start) * 1000.0
                    section_start = time.perf_counter()
                await self._broadcast_fn(state)
                if self._timing_enabled:
                    state_broadcast_ms = (time.perf_counter() - section_start) * 1000.0
                    self._timing_profiler.log_event("broadcast", {
                        "tick": self._tick_count,
                        **self._get_scene_runtime_metrics(),
                        "broadcast_type": "state_update",
                        "message_count": 1,
                        "state_vehicle_count": len(state.get("data", {}).get("vehicles", {})),
                        "duration_ms": state_broadcast_ms,
                        "serialize_ms": state_serialize_ms,
                    })

            # Dormi fino al prossimo tick. asyncio.sleep cede al WS event loop.
            sleep_time = self.TICK_DT - accumulator
            if sleep_time > 0.001:
                await asyncio.sleep(sleep_time)
            else:
                await asyncio.sleep(0)

    def stop(self):
        """Ferma il loop di simulazione."""
        self._running = False
        if self._timing_enabled:
            self._timing_profiler.log_event("session_end", {
                "tick": self._tick_count,
                "sim_time": self._sim_time,
                **self._get_scene_runtime_metrics(),
            })
            self._timing_profiler.close()
        self.physics.shutdown()
        print("[Sim] Simulazione fermata")

    def pause(self):
        """Mette in pausa la simulazione."""
        self._paused = True
        print("[Sim] Simulazione in pausa")

    def resume(self):
        """Riprende la simulazione."""
        self._paused = False
        print("[Sim] Simulazione ripresa")

    def get_scene_init_data(self) -> dict:
        """Restituisce i dati di inizializzazione scena per un nuovo client."""
        scene_init = copy.deepcopy(self.scene.get_init_data())
        vehicles = scene_init["data"].get("vehicles", [])
        scene_init["data"]["vehicles"] = [
            self._annotate_vehicle_payload(vehicle) for vehicle in vehicles
        ]
        scene_init["data"]["scene_name"] = self.scene.get_scene_config().get("name", "Scena")
        scene_init["data"]["scene_description"] = self.scene.get_scene_config().get("description", "")
        scene_init["data"]["scene_file"] = self._current_scene_file
        scene_init["data"]["available_scenes"] = self._get_available_scenes()
        scene_init["data"]["vehicle_templates"] = self._get_vehicle_templates()
        return scene_init
