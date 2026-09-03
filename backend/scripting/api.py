"""
api.py — API pubblica per lo scripting di droni e rover.

QUESTO È IL FILE CHE GLI STUDENTI USANO.
Fornisce classi semplici e ben documentate per controllare i veicoli.

Ogni script dello studente estende DroneScript o RoverScript e
sovrascrive i metodi callback:
  - on_start()     : chiamato una volta all'avvio
  - on_update(dt)  : chiamato ogni tick della simulazione
  - on_collision() : chiamato quando avviene una collisione

I metodi di azione (move_forward, set_throttle, etc.) comunicano
con il veicolo sottostante in modo trasparente.

IMPORTANTE: Questa API è intenzionalmente semplificata per uso didattico.
Non espone concetti complessi come quaternioni, forze raw, etc.
"""

import time
import warnings

from core.raw_camera_utils import build_resized_raw_camera_frame
from scripting.aruco import detect_aruco_in_frame


def _clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, float(value)))


class VehicleScript:
    """
    Classe base per tutti gli script di veicoli.
    Non usare direttamente — usa DroneScript o RoverScript.
    """

    def __init__(self):
        # Riferimento al veicolo controllato (impostato da ScriptManager)
        self._vehicle = None
        # Configurazione opzionale del comportamento letta da scena/template.
        self._script_config = {}
        # Flag per sapere se on_start è già stato chiamato
        self._started = False
        # Tempo locale accumulato dallo script
        self._elapsed_time = 0.0
        self._perf_metrics = {}
        self._detector_cache = {}
        self._last_camera_frame_meta = {}
        self._last_detector_debug = {}

    def _reset_perf_metrics(self):
        self._perf_metrics = {
            "camera_read_calls": 0,
            "camera_read_ms": 0.0,
            "camera_pixels_read": 0,
            "detector_calls": 0,
            "detector_ms": 0.0,
            "detector_detections": 0,
            "scan_camera_calls": 0,
            "scan_camera_count": 0,
            "overlay_publish_calls": 0,
            "overlay_detection_count": 0,
        }

    def _perf_add(self, key: str, value):
        self._perf_metrics[key] = self._perf_metrics.get(key, 0) + value

    def get_perf_metrics(self) -> dict:
        return dict(self._perf_metrics)

    def _bind_vehicle(self, vehicle):
        """Collegamento interno al veicolo. NON chiamare dagli script."""
        self._vehicle = vehicle

    def _bind_script_config(self, script_config):
        """Collegamento interno alla configurazione dello script."""
        self._script_config = dict(script_config or {})

    def _require_vehicle(self):
        if self._vehicle is None:
            raise RuntimeError("Script non collegato a un veicolo")
        return self._vehicle

    def _require_sensor(self, sensor_id: str):
        vehicle = self._require_vehicle()
        if not vehicle.has_sensor(sensor_id):
            raise RuntimeError(
                f"Il veicolo '{vehicle.entity_id}' non dichiara il sensore '{sensor_id}'"
            )
        return vehicle

    def get_script_config(self) -> dict:
        """Restituisce la configurazione dello script letta dalla scena/template."""
        return dict(self._script_config)

    def get_setting(self, key: str, default=None):
        """Legge un parametro di comportamento da `script_config`."""
        value = self._script_config
        for part in str(key).split('.'):
            if not isinstance(value, dict) or part not in value:
                return default
            value = value[part]
        return value

    def get_float_setting(self, key: str, default: float) -> float:
        """Legge un parametro numerico convertendolo a float in modo sicuro."""
        value = self.get_setting(key, default)
        if isinstance(value, (int, float, str)):
            return float(value)
        return float(default)

    def get_int_setting(self, key: str, default: int) -> int:
        """Legge un parametro intero convertendolo a int in modo sicuro."""
        value = self.get_setting(key, default)
        if isinstance(value, bool):
            return int(value)
        if isinstance(value, (int, float, str)):
            return int(float(value))
        return int(default)

    def get_bool_setting(self, key: str, default: bool = False) -> bool:
        """Legge un parametro booleano accettando anche stringhe comuni."""
        value = self.get_setting(key, default)
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)):
            return bool(value)
        if isinstance(value, str):
            normalized = value.strip().lower()
            if normalized in {"1", "true", "yes", "on", "si"}:
                return True
            if normalized in {"0", "false", "no", "off"}:
                return False
        return bool(default)

    def get_list_setting(self, key: str, default: list) -> list:
        """Legge un parametro lista restituendo sempre una copia modificabile."""
        value = self.get_setting(key, default)
        if isinstance(value, (list, tuple)):
            return list(value)
        return list(default)

    def get_scene_vehicle(self, vehicle_id: str):
        """Restituisce un veicolo della scena per leggerne stato o configurazione."""
        vehicle = self._require_vehicle()
        scene = getattr(vehicle, "_scene", None)
        if scene is None or not vehicle_id:
            return None
        return scene.get_vehicle(vehicle_id)

    def get_scene_vehicle_info(self, vehicle_id: str) -> dict | None:
        """Restituisce i dati iniziali pubblici di un veicolo presente nella scena."""
        target_vehicle = self.get_scene_vehicle(vehicle_id)
        if target_vehicle is None:
            return None
        return dict(target_vehicle.get_init_data() or {})

    # ── Callback da sovrascrivere ──────────────────────────────

    def on_start(self):
        """
        Chiamato UNA VOLTA quando lo script viene attivato.
        Usa per inizializzazioni, takeoff, etc.
        """
        pass

    def on_update(self, dt: float):
        """
        Chiamato ad OGNI TICK della simulazione (~60 volte al secondo).
        
        Args:
            dt: Tempo trascorso dall'ultimo tick (in secondi, ~0.016)
        
        Qui va la logica principale del tuo script.
        """
        pass

    def on_collision(self, other_id: str, collision_info: dict):
        """
        Chiamato quando il veicolo collide con un altro oggetto.
        
        Args:
            other_id: ID dell'oggetto con cui si è verificata la collisione
            collision_info: Dizionario con dettagli (position, normal, force)
        """
        pass

    # ── Sensori (lettura stato) ────────────────────────────────

    def get_position(self) -> tuple:
        """
        Restituisce la posizione corrente del veicolo.
        
        Returns:
            (x, y, z) coordinate nel mondo.
            Y è l'altezza. X e Z sono il piano orizzontale.
        """
        vehicle = self._require_sensor("position")
        return tuple(vehicle.position.tolist())

    def read_position_sensor(self) -> tuple:
        """Sensore di posizione/odometria del veicolo."""
        return self.get_position()

    def get_velocity(self) -> tuple:
        """
        Restituisce la velocità corrente del veicolo.
        
        Returns:
            (vx, vy, vz) velocità in m/s per ogni asse.
        """
        vehicle = self._require_sensor("velocity")
        if vehicle.physics_id is not None:
            lin_vel, _ = vehicle._physics.get_body_velocity(
                vehicle.physics_id)
            return tuple(lin_vel)
        return (0, 0, 0)

    def read_velocity_sensor(self) -> tuple:
        """Sensore inerziale: velocita lineare del veicolo."""
        return self.get_velocity()

    def get_rotation(self) -> tuple:
        """
        Restituisce la rotazione corrente come angoli di Eulero.
        
        Returns:
            (pitch, yaw, roll) in gradi.
        """
        vehicle = self._require_sensor("orientation")
        if vehicle:
            import math
            q = vehicle.rotation
            qx, qy, qz, qw = q

            # Conversione quaternione → Eulero (YXZ)
            sinp = 2 * (qw * qx - qy * qz)
            pitch = math.degrees(math.asin(max(-1, min(1, sinp))))

            siny = 2 * (qw * qy + qx * qz)
            cosy = 1 - 2 * (qx * qx + qy * qy)
            yaw = math.degrees(math.atan2(siny, cosy))

            sinr = 2 * (qw * qz + qx * qy)
            cosr = 1 - 2 * (qx * qx + qz * qz)
            roll = math.degrees(math.atan2(sinr, cosr))

            return (pitch, yaw, roll)
        return (0, 0, 0)

    def read_orientation_sensor(self) -> tuple:
        """Sensore di orientamento (pitch, yaw, roll)."""
        return self.get_rotation()

    def get_elapsed_time(self) -> float:
        """Tempo locale trascorso dall'avvio dello script."""
        return self._elapsed_time

    def has_sensor(self, sensor_id: str) -> bool:
        if not self._vehicle:
            return False
        return self._vehicle.has_sensor(sensor_id)

    def list_available_sensors(self) -> dict:
        vehicle = self._require_vehicle()
        return vehicle.get_sensor_manifest()

    def list_camera_sensor_ids(self) -> list[str]:
        vehicle = self._require_vehicle()
        return vehicle.get_camera_sensor_ids()

    def list_proximity_sensor_ids(self) -> list[str]:
        vehicle = self._require_vehicle()
        return vehicle.get_proximity_sensor_ids()

    def read_camera_sensor(self,
                           sensor_id: str,
                           entity_types: list[str] | tuple[str, ...] | None = None,
                           max_distance: float | None = None) -> dict:
        vehicle = self._require_sensor(sensor_id)
        frame = vehicle.get_camera_sensor_frame(
            sensor_id,
            entity_types=entity_types,
            max_distance=max_distance,
        )
        if frame is None:
            raise RuntimeError(
                f"Il source camera '{sensor_id}' non e disponibile per '{vehicle.entity_id}'"
            )
        return frame

    def read_camera_pixels(self,
                           sensor_id: str,
                           width: int = 320,
                           height: int = 240,
                           entity_types: list[str] | tuple[str, ...] | None = None,
                           max_distance: float | None = None) -> dict:
        """Restituisce il raw camera stream reale, senza overlay o CV baked-in.

        Il frame proviene dal renderer Three.js del frontend e viene solo ridimensionato.
        La risoluzione nativa di cattura si controlla nella scena con `raw_camera_resolution`.
        La frequenza massima di cattura si controlla con `raw_camera_fps`.
        I parametri `width` e `height` di questa funzione NON cambiano la cattura nativa:
        ridimensionano soltanto l'ultimo frame gia disponibile.
        I parametri `entity_types` e `max_distance` sono ignorati per compatibilita,
        perche il raw stream non filtra la scena.
        """
        started_at = time.perf_counter()
        vehicle = self._require_sensor(sensor_id)
        scene = getattr(vehicle, "_scene", None)
        frame = scene.get_raw_camera_frame(vehicle.entity_id, sensor_id) if scene is not None else None
        if frame is None:
            raise RuntimeError(
                f"Il raw camera stream '{sensor_id}' non e disponibile per '{vehicle.entity_id}'. "
                "Apri l'app frontend per attivare la cattura raw delle camere."
            )
        resized = build_resized_raw_camera_frame(frame, width=width, height=height)
        self._last_camera_frame_meta[sensor_id] = {
            "sensor_id": sensor_id,
            "source_width": int(frame.get("width", 0)),
            "source_height": int(frame.get("height", 0)),
            "output_width": int(resized.get("width", 0)),
            "output_height": int(resized.get("height", 0)),
            "source": frame.get("source", "frontend_raw_capture"),
            "captured_at": float(frame.get("captured_at", 0.0) or 0.0),
            "channels": int(frame.get("channels", 3)),
            "color_space": frame.get("color_space", "rgb"),
        }
        self._perf_add("camera_read_calls", 1)
        self._perf_add("camera_read_ms", (time.perf_counter() - started_at) * 1000.0)
        self._perf_add("camera_pixels_read", int(resized.get("width", 0)) * int(resized.get("height", 0)))
        return resized

    def get_last_camera_frame_meta(self, sensor_id: str | None = None) -> dict:
        if sensor_id is None:
            return {key: dict(value) for key, value in self._last_camera_frame_meta.items()}
        return dict(self._last_camera_frame_meta.get(sensor_id, {}))

    def read_camera_image(self,
                          sensor_id: str,
                          width: int = 320,
                          height: int = 240,
                          entity_types: list[str] | tuple[str, ...] | None = None,
                          max_distance: float | None = None):
        """Restituisce solo l'immagine RGB del source camera richiesto."""
        frame = self.read_camera_pixels(
            sensor_id,
            width=width,
            height=height,
            entity_types=entity_types,
            max_distance=max_distance,
        )
        return frame["image"]

    def read_ground_truth_camera_pixels(self,
                                        sensor_id: str,
                                        width: int = 320,
                                        height: int = 240,
                                        entity_types: list[str] | tuple[str, ...] | None = None,
                                        max_distance: float | None = None) -> dict:
        """DEBUG/TESTING ONLY: immagine sintetica costruita da ground truth di scena."""
        vehicle = self._require_sensor(sensor_id)

        from scripting.pixel_camera import render_camera_pixels

        frame = render_camera_pixels(
            vehicle,
            sensor_id,
            width=width,
            height=height,
            entity_types=entity_types,
            max_distance=max_distance,
        )
        if frame is None:
            raise RuntimeError(
                f"Il source camera '{sensor_id}' non e disponibile per '{vehicle.entity_id}'"
            )
        return frame

    def read_ground_truth_camera_image(self,
                                       sensor_id: str,
                                       width: int = 320,
                                       height: int = 240,
                                       entity_types: list[str] | tuple[str, ...] | None = None,
                                       max_distance: float | None = None):
        frame = self.read_ground_truth_camera_pixels(
            sensor_id,
            width=width,
            height=height,
            entity_types=entity_types,
            max_distance=max_distance,
        )
        return frame["image"]

    def run_image_detector(self,
                           sensor_id: str,
                           detector,
                           width: int = 320,
                           height: int = 240,
                           entity_types: list[str] | tuple[str, ...] | None = None,
                           max_distance: float | None = None):
        """Passa il frame immagine a un detector Python esterno fornito dallo studente.

        `detector` deve essere chiamabile come `detector(image, frame)` e puo restituire
        qualunque struttura dati utile allo script.
        """
        frame = self.read_camera_pixels(
            sensor_id,
            width=width,
            height=height,
            entity_types=entity_types,
            max_distance=max_distance,
        )
        started_at = time.perf_counter()
        detections = detector(frame["image"], frame)
        self._perf_add("detector_calls", 1)
        self._perf_add("detector_ms", (time.perf_counter() - started_at) * 1000.0)
        self._perf_add("detector_detections", len(detections or []))
        return detections

    def detect_objects_with_detector(self,
                                     sensor_id: str,
                                     detector,
                                     width: int = 320,
                                     height: int = 240,
                                     entity_types: list[str] | tuple[str, ...] | None = None,
                                     max_distance: float | None = None) -> list[dict]:
        """Esegue un detector lato script sui pixel raw e normalizza le bbox risultanti."""
        frame = self.read_camera_pixels(
            sensor_id,
            width=width,
            height=height,
            entity_types=entity_types,
            max_distance=max_distance,
        )
        started_at = time.perf_counter()
        detections = detector(frame["image"], frame)
        self._perf_add("detector_calls", 1)
        self._perf_add("detector_ms", (time.perf_counter() - started_at) * 1000.0)
        self._perf_add("detector_detections", len(detections or []))
        return self._normalize_detector_detections(detections, sensor_id)

    def scan_cameras_with_detector(self,
                                   camera_ids: list[str] | tuple[str, ...] | None,
                                   detector,
                                   width: int = 320,
                                   height: int = 240,
                                   entity_types: list[str] | tuple[str, ...] | None = None,
                                   max_distance: float | None = None) -> dict[str, list[dict]]:
        selected_camera_ids = list(camera_ids) if camera_ids is not None else self.list_camera_sensor_ids()
        self._perf_add("scan_camera_calls", 1)
        self._perf_add("scan_camera_count", len(selected_camera_ids))
        return {
            camera_id: self.detect_objects_with_detector(
                camera_id,
                detector,
                width=width,
                height=height,
                entity_types=entity_types,
                max_distance=max_distance,
            )
            for camera_id in selected_camera_ids
        }

    def detect_objects_with_cached_detector(self,
                                            sensor_id: str,
                                            detector,
                                            interval: float,
                                            width: int = 320,
                                            height: int = 240,
                                            entity_types: list[str] | tuple[str, ...] | None = None,
                                            max_distance: float | None = None,
                                            cache_key: str | None = None,
                                            default_on_error: list[dict] | None = None) -> list[dict]:
        """Aggiorna il detector alla frequenza richiesta e riusa l'ultimo risultato tra i tick."""
        resolved_key = cache_key or f"detect:{sensor_id}:{id(detector)}:{width}x{height}"
        cached_entry = self._detector_cache.get(resolved_key)
        now = self.get_elapsed_time()

        if cached_entry is not None and now < cached_entry["next_update_at"]:
            return list(cached_entry["value"])

        try:
            detections = self.detect_objects_with_detector(
                sensor_id,
                detector,
                width=width,
                height=height,
                entity_types=entity_types,
                max_distance=max_distance,
            )
        except RuntimeError:
            detections = list(default_on_error or [])

        self._detector_cache[resolved_key] = {
            "next_update_at": now + max(0.0, float(interval)),
            "value": list(detections or []),
        }
        return list(detections or [])

    def scan_cameras_with_cached_detector(self,
                                          camera_ids: list[str] | tuple[str, ...] | None,
                                          detector,
                                          interval: float,
                                          width: int = 320,
                                          height: int = 240,
                                          entity_types: list[str] | tuple[str, ...] | None = None,
                                          max_distance: float | None = None,
                                          cache_key: str | None = None,
                                          default_on_error: dict[str, list[dict]] | None = None) -> dict[str, list[dict]]:
        """Versione multi-camera del detector cached, utile quando lo script gira a 60 Hz."""
        selected_camera_ids = list(camera_ids) if camera_ids is not None else self.list_camera_sensor_ids()
        resolved_key = cache_key or f"scan:{','.join(selected_camera_ids)}:{id(detector)}:{width}x{height}"
        cached_entry = self._detector_cache.get(resolved_key)
        now = self.get_elapsed_time()

        if cached_entry is not None and now < cached_entry["next_update_at"]:
            return {
                camera_id: list(cached_entry["value"].get(camera_id, []))
                for camera_id in selected_camera_ids
            }

        try:
            detections = self.scan_cameras_with_detector(
                selected_camera_ids,
                detector,
                width=width,
                height=height,
                entity_types=entity_types,
                max_distance=max_distance,
            )
        except RuntimeError:
            detections = {
                camera_id: list((default_on_error or {}).get(camera_id, []))
                for camera_id in selected_camera_ids
            }

        normalized = {
            camera_id: list(detections.get(camera_id, []))
            for camera_id in selected_camera_ids
        }
        self._detector_cache[resolved_key] = {
            "next_update_at": now + max(0.0, float(interval)),
            "value": normalized,
        }
        return {
            camera_id: list(normalized.get(camera_id, []))
            for camera_id in selected_camera_ids
        }

    def detect_aruco_markers(self,
                             sensor_id: str,
                             width: int = 320,
                             height: int = 240,
                             dict_name: str = "DICT_4X4_50") -> list[dict]:
        frame = self.read_camera_pixels(sensor_id, width=width, height=height)
        started_at = time.perf_counter()
        detections = detect_aruco_in_frame(frame, dict_name=dict_name)
        detector_ms = (time.perf_counter() - started_at) * 1000.0
        self._perf_add("detector_calls", 1)
        self._perf_add("detector_ms", detector_ms)
        self._perf_add("detector_detections", len(detections or []))
        frame_meta = self.get_last_camera_frame_meta(sensor_id)
        self._last_detector_debug[sensor_id] = {
            "sensor_id": sensor_id,
            "dict_name": dict_name,
            "detection_count": len(detections or []),
            "detector_ms": detector_ms,
            "ran_at": time.time(),
            **frame_meta,
        }
        return self._normalize_detector_detections(detections, sensor_id)

    def get_last_detector_debug(self, sensor_id: str | None = None) -> dict:
        if sensor_id is None:
            return {key: dict(value) for key, value in self._last_detector_debug.items()}
        return dict(self._last_detector_debug.get(sensor_id, {}))

    def detect_aruco_with_cached_detector(self,
                                          sensor_id: str,
                                          interval: float,
                                          width: int = 320,
                                          height: int = 240,
                                          dict_name: str = "DICT_4X4_50",
                                          cache_key: str | None = None,
                                          default_on_error: list[dict] | None = None) -> list[dict]:
        resolved_key = cache_key or f"aruco:{sensor_id}:{dict_name}:{width}x{height}"
        cached_entry = self._detector_cache.get(resolved_key)
        now = self.get_elapsed_time()

        if cached_entry is not None and now < cached_entry["next_update_at"]:
            return list(cached_entry["value"])

        try:
            detections = self.detect_aruco_markers(
                sensor_id,
                width=width,
                height=height,
                dict_name=dict_name,
            )
        except RuntimeError:
            detections = list(default_on_error or [])

        self._detector_cache[resolved_key] = {
            "next_update_at": now + max(0.0, float(interval)),
            "value": list(detections or []),
        }
        return list(detections or [])

    def find_aruco_markers(self,
                           sensor_id: str,
                           interval: float | None = None,
                           width: int = 320,
                           height: int = 240,
                           dict_name: str = "DICT_4X4_50",
                           target_marker_id: int | None = None,
                           overlay: bool = False,
                           overlay_processor: str = "script_cv.aruco",
                           overlay_meta: dict | None = None,
                           cache_key: str | None = None,
                           default_on_error: list[dict] | None = None,
                           target_color: str = "#00d1ff",
                           other_color: str = "#ffb703") -> list[dict]:
        """Rileva marker ArUco, aggiunge label/color leggibili e opzionalmente pubblica overlay."""
        if interval is None:
            try:
                detections = self.detect_aruco_markers(
                    sensor_id,
                    width=width,
                    height=height,
                    dict_name=dict_name,
                )
            except RuntimeError:
                detections = list(default_on_error or [])
        else:
            detections = self.detect_aruco_with_cached_detector(
                sensor_id,
                interval=interval,
                width=width,
                height=height,
                dict_name=dict_name,
                cache_key=cache_key,
                default_on_error=default_on_error,
            )

        styled = []
        target_marker_value = int(target_marker_id) if target_marker_id is not None else None
        for detection in detections or []:
            marker_id = detection.get("marker_id")
            is_target = target_marker_value is not None and marker_id is not None and int(marker_id) == target_marker_value
            marker_label = detection.get("label")
            if marker_label in {None, "", "aruco"}:
                marker_label = f"aruco:{marker_id if marker_id is not None else '?'}"
            styled.append({
                **detection,
                "label": marker_label,
                "color": detection.get("color") or (target_color if is_target else other_color),
            })

        if overlay:
            meta = {
                **self.get_last_detector_debug(sensor_id),
                **(overlay_meta or {}),
            }
            if target_marker_value is not None:
                meta["target_marker_id"] = target_marker_value
            self.publish_camera_overlay(
                sensor_id,
                styled,
                processor=overlay_processor,
                meta=meta,
            )

        return styled

    def find_aruco_marker(self,
                          sensor_id: str,
                          marker_id: int,
                          interval: float | None = None,
                          width: int = 320,
                          height: int = 240,
                          dict_name: str = "DICT_4X4_50",
                          prefer: str = "largest",
                          overlay: bool = False,
                          overlay_processor: str = "script_cv.aruco",
                          overlay_meta: dict | None = None,
                          cache_key: str | None = None,
                          default_on_error: list[dict] | None = None) -> dict | None:
        """Restituisce direttamente il marker ArUco richiesto, se visibile."""
        detections = self.find_aruco_markers(
            sensor_id,
            interval=interval,
            width=width,
            height=height,
            dict_name=dict_name,
            target_marker_id=marker_id,
            overlay=overlay,
            overlay_processor=overlay_processor,
            overlay_meta=overlay_meta,
            cache_key=cache_key,
            default_on_error=default_on_error,
        )
        return self.select_detection(
            detections,
            camera_id=sensor_id,
            predicate=lambda detection: int(detection.get("marker_id", -1)) == int(marker_id),
            prefer=prefer,
        )

    def read_proximity_sensor(self, sensor_id: str) -> dict:
        """Restituisce una misura di prossimita frontale/laterale in metri."""
        vehicle = self._require_sensor(sensor_id)
        reading = vehicle.get_proximity_sensor_reading(sensor_id)
        if reading is None:
            raise RuntimeError(
                f"Il sensore di prossimita '{sensor_id}' non e disponibile per '{vehicle.entity_id}'"
            )
        return reading

    def run_camera_ground_truth_cv(self,
                                   sensor_id: str,
                                   entity_types: list[str] | tuple[str, ...] | None = None,
                                   max_distance: float | None = None) -> list[dict]:
        """DEBUG/TESTING ONLY: CV geometrica privilegiata da ground truth di scena."""
        vehicle = self._require_sensor(sensor_id)

        from scripting.cv import detect_camera_bboxes

        return detect_camera_bboxes(
            vehicle,
            sensor_id,
            entity_types=entity_types,
            max_distance=max_distance,
        )

    def run_camera_cv(self,
                      sensor_id: str,
                      entity_types: list[str] | tuple[str, ...] | None = None,
                      max_distance: float | None = None) -> list[dict]:
        warnings.warn(
            "run_camera_cv() usa ground-truth geometrica, non pixel reali. "
            "Usa detect_objects_with_detector() sui raw camera pixels per CV reale.",
            stacklevel=2,
        )
        return self.run_camera_ground_truth_cv(
            sensor_id,
            entity_types=entity_types,
            max_distance=max_distance,
        )

    def detect_objects_ground_truth(self,
                                    sensor_id: str,
                                    entity_types: list[str] | tuple[str, ...] | None = None,
                                    max_distance: float | None = None) -> list[dict]:
        """DEBUG/TESTING ONLY: detections 2D ottenute da osservazioni geometriche note.

        Ogni detection espone sempre:
          - entity_id, entity_type, camera_id
          - bbox: {x, y, width, height} in coordinate 0..1
          - bbox_center: [cx, cy] in coordinate 0..1
          - bbox_center_offset: [ox, oy] in coordinate -1..1
          - bbox_size: [width, height]
          - bbox_area: area normalizzata 0..1
        """
        return self.run_camera_ground_truth_cv(
            sensor_id,
            entity_types=entity_types,
            max_distance=max_distance,
        )

    def detect_objects(self,
                       sensor_id: str,
                       entity_types: list[str] | tuple[str, ...] | None = None,
                       max_distance: float | None = None) -> list[dict]:
        warnings.warn(
            "detect_objects() usa ground-truth geometrica, non pixel reali. "
            "Usa detect_objects_with_detector() per CV reale su raw camera stream.",
            stacklevel=2,
        )
        return self.detect_objects_ground_truth(
            sensor_id,
            entity_types=entity_types,
            max_distance=max_distance,
        )

    def scan_cameras_ground_truth(self,
                                  camera_ids: list[str] | tuple[str, ...] | None = None,
                                  entity_types: list[str] | tuple[str, ...] | None = None,
                                  max_distance: float | None = None) -> dict[str, list[dict]]:
        """DEBUG/TESTING ONLY: legge detections ground-truth da piu camere."""
        selected_camera_ids = list(camera_ids) if camera_ids is not None else self.list_camera_sensor_ids()
        return {
            camera_id: self.detect_objects_ground_truth(
                camera_id,
                entity_types=entity_types,
                max_distance=max_distance,
            )
            for camera_id in selected_camera_ids
        }

    def scan_cameras(self,
                     camera_ids: list[str] | tuple[str, ...] | None = None,
                     entity_types: list[str] | tuple[str, ...] | None = None,
                     max_distance: float | None = None) -> dict[str, list[dict]]:
        warnings.warn(
            "scan_cameras() usa ground-truth geometrica, non pixel reali. "
            "Usa scan_cameras_with_detector() per CV reale su raw camera stream.",
            stacklevel=2,
        )
        return self.scan_cameras_ground_truth(
            camera_ids=camera_ids,
            entity_types=entity_types,
            max_distance=max_distance,
        )

    def _normalize_detector_detections(self,
                                       detections,
                                       sensor_id: str) -> list[dict]:
        normalized = []
        for raw_detection in detections or []:
            if not isinstance(raw_detection, dict):
                continue
            bbox = self.get_bbox(raw_detection)
            center_x = bbox["x"] + bbox["width"] * 0.5
            center_y = bbox["y"] + bbox["height"] * 0.5
            normalized.append({
                **raw_detection,
                "camera_id": raw_detection.get("camera_id", sensor_id),
                "bbox": bbox,
                "bbox_center": [center_x, center_y],
                "bbox_size": [bbox["width"], bbox["height"]],
                "bbox_area": bbox["width"] * bbox["height"],
                "bbox_center_offset": [
                    (center_x - 0.5) * 2.0,
                    (center_y - 0.5) * 2.0,
                ],
            })
        return normalized

    def select_detection(self,
                         detections: list[dict] | tuple[dict, ...] | None,
                         entity_id: str | None = None,
                         entity_type: str | None = None,
                         tag: str | None = None,
                         camera_id: str | None = None,
                         predicate=None,
                         prefer: str = "first") -> dict | None:
        """Seleziona una detection con filtri opzionali e criteri semplici di priorita.

        `prefer` puo essere:
          - `first`: prima detection compatibile
          - `largest`: bbox piu grande
          - `highest_confidence`: confidence maggiore, poi bbox piu grande
          - `most_centered`: target piu vicino al centro immagine
        """
        matches = []
        for detection in detections or []:
            if entity_id is not None and detection.get("entity_id") != entity_id:
                continue
            if entity_type is not None and detection.get("entity_type") != entity_type:
                continue
            if camera_id is not None and detection.get("camera_id") != camera_id:
                continue
            if tag is not None and tag not in (detection.get("tags") or []):
                continue
            if predicate is not None and not predicate(detection):
                continue
            matches.append(detection)

        if not matches:
            return None
        if prefer == "first":
            return matches[0]
        if prefer == "largest":
            return max(matches, key=lambda detection: (self.get_bbox_area(detection), float(detection.get("confidence", 0.0) or 0.0)))
        if prefer == "highest_confidence":
            return max(matches, key=lambda detection: (float(detection.get("confidence", 0.0) or 0.0), self.get_bbox_area(detection)))
        if prefer == "most_centered":
            return min(
                matches,
                key=lambda detection: (
                    abs(self.get_bbox_center_offset(detection)[0]) + abs(self.get_bbox_center_offset(detection)[1]),
                    -self.get_bbox_area(detection),
                ),
            )
        raise ValueError(f"Criterio prefer non supportato: {prefer}")

    def get_bbox(self, detection: dict) -> dict:
        """Restituisce sempre una bbox normalizzata 0..1 anche se la detection e minimale."""
        bbox = detection.get("bbox") or {}
        x = float(bbox.get("x", 0.0))
        y = float(bbox.get("y", 0.0))
        width = float(bbox.get("width", 0.0))
        height = float(bbox.get("height", 0.0))
        return {
            "x": max(0.0, min(1.0, x)),
            "y": max(0.0, min(1.0, y)),
            "width": max(0.0, min(1.0, width)),
            "height": max(0.0, min(1.0, height)),
        }

    def get_bbox_center(self, detection: dict) -> tuple[float, float]:
        """Centro bbox in coordinate immagine 0..1."""
        center = detection.get("bbox_center")
        if isinstance(center, (list, tuple)) and len(center) == 2:
            return (float(center[0]), float(center[1]))

        bbox = self.get_bbox(detection)
        return (
            bbox["x"] + bbox["width"] * 0.5,
            bbox["y"] + bbox["height"] * 0.5,
        )

    def get_bbox_size(self, detection: dict) -> tuple[float, float]:
        """Dimensione bbox (width, height) in coordinate normalizzate 0..1."""
        size = detection.get("bbox_size")
        if isinstance(size, (list, tuple)) and len(size) == 2:
            return (float(size[0]), float(size[1]))

        bbox = self.get_bbox(detection)
        return (bbox["width"], bbox["height"])

    def get_bbox_area(self, detection: dict) -> float:
        """Area bbox normalizzata, utile come stima semplice di vicinanza."""
        if detection.get("bbox_area") is not None:
            return max(0.0, float(detection["bbox_area"]))

        width, height = self.get_bbox_size(detection)
        return width * height

    def get_bbox_center_offset(self, detection: dict) -> tuple[float, float]:
        """Scostamento del centro bbox rispetto al centro immagine, in -1..1."""
        offset = detection.get("bbox_center_offset")
        if isinstance(offset, (list, tuple)) and len(offset) == 2:
            return (float(offset[0]), float(offset[1]))

        center_x, center_y = self.get_bbox_center(detection)
        return (
            (center_x - 0.5) * 2.0,
            (center_y - 0.5) * 2.0,
        )

    def get_detection_summary(self, detection: dict) -> dict:
        """Raccoglie in un solo dizionario i dati piu utili di una detection."""
        center_x, center_y = self.get_bbox_center(detection)
        offset_x, offset_y = self.get_bbox_center_offset(detection)
        width, height = self.get_bbox_size(detection)
        area = self.get_bbox_area(detection)
        return {
            "camera_id": detection.get("camera_id"),
            "entity_id": detection.get("entity_id"),
            "entity_type": detection.get("entity_type"),
            "center": [center_x, center_y],
            "size": [width, height],
            "area": area,
            "horizontal_offset": offset_x,
            "vertical_offset": offset_y,
            "distance": detection.get("distance"),
        }

    def publish_camera_overlay(self,
                               sensor_id: str,
                               detections: list[dict],
                               processor: str = "script_cv",
                               meta: dict | None = None):
        vehicle = self._require_vehicle()
        self._perf_add("overlay_publish_calls", 1)
        self._perf_add("overlay_detection_count", len(detections or []))
        vehicle.set_camera_overlay(sensor_id, detections, processor=processor, meta=meta)

    def clear_camera_overlay(self, sensor_id: str | None = None):
        vehicle = self._require_vehicle()
        vehicle.clear_camera_overlay(sensor_id)

    def set_debug_vector(self, vector,
                         frame: str = "world",
                         source_camera: str | None = None,
                         target_entity_id: str | None = None,
                         projected: list[float] | tuple[float, float] | None = None,
                         distance: float | None = None):
        """Pubblica un vettore debug opzionale nel mondo per visualizzare la logica dello script."""
        if self._vehicle:
            self._vehicle.set_debug_vector(
                vector,
                frame=frame,
                source_camera=source_camera,
                target_entity_id=target_entity_id,
                projected=projected,
                distance=distance,
            )

    def clear_debug_vector(self):
        """Nasconde il vettore debug del veicolo."""
        if self._vehicle:
            self._vehicle.clear_debug_vector()


class DroneScript(VehicleScript):
    """
    Script per controllare un drone.
    
    Esempio di utilizzo:
    
        class MioDrone(DroneScript):
            def on_start(self):
                self.takeoff(altitude=3.0)
            
            def on_update(self, dt):
                if self.get_altitude() >= 3.0:
                    self.move_forward(speed=0.5)
    """

    # ── Azioni di volo ─────────────────────────────────────────

    def takeoff(self, altitude: float = 2.0):
        """
        Comando di decollo. Il drone sale fino all'altitudine specificata.
        
        Args:
            altitude: Altezza target in metri (default: 2.0)
        """
        if self._vehicle:
            # Imposta un ascend proporzionale alla distanza dall'obiettivo
            current_alt = self.get_altitude()
            if current_alt < altitude:
                self._vehicle.apply_input({"ascend": 0.5})

    def land(self):
        """Atterra gradualmente riducendo la spinta."""
        if self._vehicle:
            self._vehicle.apply_input({"ascend": -0.3})

    def set_thrust(self, value: float):
        """
        Imposta la spinta verticale complessiva.
        
        Args:
            value: da -1.0 (scendi) a 1.0 (sali).
                   0.0 = hover (se stabilizzato).
        """
        if self._vehicle:
            self._vehicle.apply_input({"ascend": max(-1, min(1, value))})

    def set_rotor_thrust(self, rotor_id: int, value: float):
        """
        Imposta la spinta di un singolo rotore (controllo avanzato).
        
        Args:
            rotor_id: Indice del rotore (0-3 per quadricottero)
            value: 0.0 a 1.0
        """
        # Per ora mappato attraverso l'input generico
        # In futuro: accesso diretto ai rotori
        pass

    def move_forward(self, speed: float = 0.5):
        """
        Muove il drone in avanti (tilt forward).
        
        Args:
            speed: da -1.0 (indietro) a 1.0 (avanti)
        """
        if self._vehicle:
            self._vehicle.apply_input({"move_forward": max(-1, min(1, speed))})

    def move_right(self, speed: float = 0.5):
        """
        Muove il drone lateralmente verso destra (tilt right).
        
        Args:
            speed: da -1.0 (sinistra) a 1.0 (destra)
        """
        if self._vehicle:
            self._vehicle.apply_input({"move_right": max(-1, min(1, speed))})

    def rotate(self, yaw_rate: float = 0.5):
        """
        Ruota il drone sull'asse verticale.
        
        Args:
            yaw_rate: da -1.0 (antiorario) a 1.0 (orario)
        """
        if self._vehicle:
            self._vehicle.apply_input({"yaw": max(-1, min(1, yaw_rate))})

    def stop(self):
        """Ferma tutti i movimenti (hover se stabilizzato)."""
        if self._vehicle:
            self._vehicle.apply_input({
                "move_forward": 0,
                "move_right": 0,
                "ascend": 0,
                "yaw": 0,
            })

    # ── Sensori specifici drone ────────────────────────────────

    def get_altitude(self) -> float:
        """
        Restituisce l'altitudine corrente in metri.
        
        Returns:
            Altezza dal suolo (Y coordinate).
        """
        vehicle = self._require_sensor("altimeter")
        return float(vehicle.position[1])

    def read_altimeter(self) -> float:
        """Altimetro semplice: quota corrente del drone."""
        return self.get_altitude()

    def hold_altitude(self,
                      target_altitude: float,
                      gain: float = 0.35,
                      max_ascend: float = 0.4,
                      max_descend: float = 0.4,
                      deadband: float = 0.08) -> float:
        """Mantiene una quota target e restituisce il comando di thrust applicato."""
        if not self.has_sensor("altimeter"):
            return 0.0
        altitude_error = float(target_altitude) - self.read_altimeter()
        if abs(altitude_error) <= deadband:
            thrust = 0.0
        else:
            thrust = altitude_error * gain
            thrust = min(max_ascend, thrust) if thrust >= 0.0 else max(-max_descend, thrust)
        self.set_thrust(thrust)
        return thrust

    def fly_toward_detection(self,
                             detection: dict,
                             yaw_gain: float = 0.9,
                             forward_gain: float = 26.0,
                             vertical_gain: float = 0.7,
                             target_bbox_area: float = 0.045,
                             stop_bbox_area: float = 0.08,
                             target_altitude: float | None = None,
                             altitude_gain: float = 0.35,
                             altitude_deadband: float = 0.08,
                             max_yaw: float = 0.75,
                             max_forward: float = 0.85,
                             max_thrust: float = 0.55) -> dict:
        """Guida il drone verso una detection usando bbox e quota target opzionale."""
        summary = self.get_detection_summary(detection)
        yaw_cmd = _clamp(summary["horizontal_offset"] * yaw_gain, -max_yaw, max_yaw)

        altitude_term = 0.0
        if target_altitude is not None and self.has_sensor("altimeter"):
            altitude_error = float(target_altitude) - self.read_altimeter()
            altitude_term = _clamp(altitude_error * altitude_gain, -max_thrust, max_thrust)
            if abs(altitude_error) <= altitude_deadband:
                altitude_term = 0.0

        thrust_cmd = _clamp(
            altitude_term - summary["vertical_offset"] * vertical_gain,
            -max_thrust,
            max_thrust,
        )

        if summary["area"] >= stop_bbox_area:
            forward_cmd = 0.0
        else:
            forward_error = max(0.0, float(target_bbox_area) - summary["area"])
            forward_cmd = _clamp(forward_error * forward_gain, 0.0, max_forward)

        self.rotate(yaw_cmd)
        self.move_forward(forward_cmd)
        self.move_right(0.0)
        self.set_thrust(thrust_cmd)
        self.set_debug_vector(
            [yaw_cmd * 1.6, thrust_cmd * 1.2, -forward_cmd * 3.0],
            frame="local",
            source_camera=summary["camera_id"],
            target_entity_id=summary["entity_id"] or detection.get("label") or detection.get("marker_id"),
            projected=summary["center"],
            distance=summary["distance"],
        )
        return {
            **summary,
            "yaw": yaw_cmd,
            "forward": forward_cmd,
            "thrust": thrust_cmd,
        }


class RoverScript(VehicleScript):
    """
    Script per controllare un rover terrestre.
    
    Esempio di utilizzo:
    
        class MioRover(RoverScript):
            def on_update(self, dt):
                if self.get_speed() < 2.0:
                    self.set_throttle(0.5)
                else:
                    self.set_throttle(0.0)
    """

    # ── Azioni di guida ────────────────────────────────────────

    def set_throttle(self, value: float):
        """
        Imposta l'acceleratore.
        
        Args:
            value: da -1.0 (retromarcia) a 1.0 (avanti max)
        """
        if self._vehicle:
            self._vehicle.apply_input({"throttle": max(-1, min(1, value))})

    def set_steering(self, value: float):
        """
        Imposta lo sterzo.
        
        Args:
            value: da -1.0 (tutto a sinistra) a 1.0 (tutto a destra)
        """
        if self._vehicle:
            self._vehicle.apply_input({"steering": max(-1, min(1, value))})

    def set_brake(self, value: float):
        """
        Imposta la frenata.
        
        Args:
            value: 0.0 (nessun freno) a 1.0 (freno massimo)
        """
        if self._vehicle:
            self._vehicle.apply_input({"brake": max(0, min(1, value))})

    def stop(self):
        """Frena completamente e azzera lo sterzo."""
        if self._vehicle:
            self._vehicle.apply_input({
                "throttle": 0,
                "steering": 0,
                "brake": 1.0,
            })

    # ── Sensori specifici rover ────────────────────────────────

    def get_speed(self) -> float:
        """
        Restituisce la velocità attuale in m/s.
        Calcolata come modulo della velocità orizzontale.
        """
        vehicle = self._require_sensor("speedometer")
        if vehicle.physics_id is not None:
            vx, vy, vz = vehicle._physics.get_body_velocity(vehicle.physics_id)[0]
        else:
            vx, vy, vz = (0.0, 0.0, 0.0)
        return (vx**2 + vz**2) ** 0.5

    def drive_toward_detection(self,
                               detection: dict,
                               steering_gain: float = 1.15,
                               target_bbox_area: float = 0.018,
                               stop_bbox_area: float = 0.06,
                               max_throttle: float = 0.82,
                               search_brake: float = 0.65,
                               min_alignment_factor: float = 0.2,
                               min_vertical_factor: float = 0.55) -> dict:
        """Guida il rover verso una detection usando offset e area della bbox."""
        summary = self.get_detection_summary(detection)
        if summary["area"] >= stop_bbox_area:
            self.clear_debug_vector()
            self.set_throttle(0.0)
            self.set_steering(0.0)
            self.set_brake(search_brake)
            return {
                **summary,
                "steering": 0.0,
                "throttle": 0.0,
                "brake": search_brake,
                "stopped": True,
            }

        steering = _clamp(summary["horizontal_offset"] * steering_gain, -1.0, 1.0)
        target_area_error = max(0.0, float(target_bbox_area) - summary["area"])
        area_factor = _clamp(target_area_error / max(float(target_bbox_area), 1e-6), 0.0, 1.0)
        alignment_factor = max(min_alignment_factor, 1.0 - min(abs(summary["horizontal_offset"]), 1.0) * 0.7)
        vertical_factor = max(min_vertical_factor, 1.0 - min(abs(summary["vertical_offset"]), 1.0) * 0.2)
        throttle = max_throttle * area_factor * alignment_factor * vertical_factor
        brake = 0.0 if throttle > 0.04 else search_brake

        visual_size = max(summary["size"])
        arrow_scale = max(0.75, min(visual_size * 18.0, 3.5))
        self.set_debug_vector(
            [steering * arrow_scale * 0.8, 0.0, -throttle * arrow_scale],
            frame="local",
            source_camera=summary["camera_id"],
            target_entity_id=summary["entity_id"],
            projected=summary["center"],
            distance=summary["distance"],
        )

        self.set_steering(steering)
        self.set_throttle(throttle)
        self.set_brake(brake)
        return {
            **summary,
            "steering": steering,
            "throttle": throttle,
            "brake": brake,
            "stopped": False,
        }

    def read_speedometer(self) -> float:
        """Sensore velocita orizzontale del rover."""
        return self.get_speed()

    def get_heading(self) -> float:
        """
        Restituisce la direzione in cui punta il rover.
        
        Returns:
            Angolo in gradi (0 = asse X positivo, 90 = asse Z negativo).
        """
        vehicle = self._require_sensor("heading")
        import math
        qx, qy, qz, qw = vehicle.rotation
        siny = 2 * (qw * qy + qx * qz)
        cosy = 1 - 2 * (qx * qx + qy * qy)
        yaw = math.degrees(math.atan2(siny, cosy))
        return yaw

    def read_heading_sensor(self) -> float:
        """Bussola/heading del rover in gradi."""
        return self.get_heading()
