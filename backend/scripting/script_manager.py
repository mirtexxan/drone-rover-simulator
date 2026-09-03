"""
script_manager.py — Gestore degli script utente.

Responsabilità:
  - Carica script Python degli studenti dinamicamente
  - Assegna script a veicoli specifici
  - Esegue on_start() e on_update() al momento giusto
  - Gestisce on_collision() quando notificato dalla simulazione
  - CATTURA TUTTI GLI ERRORI negli script senza crashare il simulatore

Questo è un punto critico di sicurezza/stabilità: il codice degli studenti
potrebbe avere bug, loop infiniti, eccezioni. ScriptManager isola il
simulatore da tutto ciò.
"""

import importlib.util
import time
import traceback
import os
from typing import Optional


class ScriptManager:
    """
    Carica e gestisce gli script degli studenti.
    
    Uso:
        manager = ScriptManager()
        manager.load_script("drone_1", "scripts/my_drone.py", "MyDroneClass")
        manager.tick(dt, vehicles_dict)
    """

    def __init__(self):
        # Mappa: vehicle_id → istanza dello script studente (VehicleScript)
        self._scripts: dict = {}

        # Mappa: vehicle_id → path dello script (per diagnostica)
        self._script_paths: dict = {}

        # Mappa: vehicle_id → configurazione script proveniente da scena/template
        self._script_configs: dict = {}

        # Mappa: vehicle_id → script abilitato/disabilitato a runtime
        self._script_enabled: dict = {}

    def load_script(self, vehicle_id: str, script_path: str,
                    class_name: Optional[str] = None,
                    script_config: Optional[dict] = None):
        """
        Carica uno script Python e lo associa a un veicolo.
        
        Args:
            vehicle_id:  ID del veicolo a cui associare lo script
            script_path: Percorso del file Python dello script
            class_name:  Nome della classe nello script (se None, usa la prima
                         sottoclasse di VehicleScript trovata)
        """
        if not os.path.exists(script_path):
            print(f"[ScriptManager] File non trovato: {script_path}")
            return False

        try:
            # Carica il modulo dinamicamente
            spec = importlib.util.spec_from_file_location(
                f"user_script_{vehicle_id}", script_path)
            if spec is None or spec.loader is None:
                print(f"[ScriptManager] Impossibile creare loader per: {script_path}")
                return False
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)

            # Trova la classe dello script
            script_class = None
            if class_name:
                script_class = getattr(module, class_name, None)
            else:
                # Cerca la prima sottoclasse di VehicleScript
                from scripting.api import VehicleScript
                for attr_name in dir(module):
                    attr = getattr(module, attr_name)
                    if (isinstance(attr, type) and
                            issubclass(attr, VehicleScript) and
                            attr is not VehicleScript and
                            getattr(attr, "__module__", None) == module.__name__):
                        script_class = attr
                        break

            if script_class is None:
                print(f"[ScriptManager] Nessuna classe script trovata in {script_path}")
                return False

            # Crea l'istanza
            instance = script_class()
            instance._bind_script_config(script_config)
            self._scripts[vehicle_id] = instance
            self._script_paths[vehicle_id] = script_path
            self._script_configs[vehicle_id] = dict(script_config or {})
            self._script_enabled[vehicle_id] = True

            print(f"[ScriptManager] Script caricato per '{vehicle_id}': "
                  f"{script_class.__name__} da {script_path}")
            return True

        except Exception as e:
            print(f"[ScriptManager] Errore caricamento script per '{vehicle_id}': {e}")
            traceback.print_exc()
            return False

    def unload_script(self, vehicle_id: str):
        """Rimuove lo script associato a un veicolo."""
        if vehicle_id in self._scripts:
            del self._scripts[vehicle_id]
            del self._script_paths[vehicle_id]
            self._script_configs.pop(vehicle_id, None)
            self._script_enabled.pop(vehicle_id, None)
            print(f"[ScriptManager] Script rimosso per '{vehicle_id}'")

    def has_script(self, vehicle_id: str) -> bool:
        return vehicle_id in self._scripts

    def is_script_enabled(self, vehicle_id: str) -> bool:
        return bool(self._script_enabled.get(vehicle_id, False))

    def set_script_enabled(self, vehicle_id: str, enabled: bool) -> bool:
        if vehicle_id not in self._scripts:
            return False
        self._script_enabled[vehicle_id] = bool(enabled)
        return True

    def toggle_script_enabled(self, vehicle_id: str) -> bool | None:
        if vehicle_id not in self._scripts:
            return None
        next_state = not self.is_script_enabled(vehicle_id)
        self._script_enabled[vehicle_id] = next_state
        return next_state

    def tick(self, dt: float, vehicles: dict):
        """
        Esegue un ciclo di aggiornamento per tutti gli script attivi.
        
        Per ogni script:
        1. Se non ancora avviato, chiama on_start()
        2. Chiama on_update(dt)
        
        Ogni chiamata è wrappata in try/except per proteggere il simulatore.
        
        Args:
            dt: Intervallo di tempo del tick
            vehicles: Dizionario { vehicle_id: Vehicle } dalla scena
        """
        metrics = {
            "loaded_script_count": len(self._scripts),
            "enabled_script_count": 0,
            "started_script_count": 0,
            "script_error_count": 0,
            "per_script": {},
        }

        for vehicle_id, script in self._scripts.items():
            vehicle = vehicles.get(vehicle_id)
            if vehicle is None:
                continue

            # Collega lo script al veicolo (se non ancora fatto)
            if script._vehicle is None:
                script._bind_vehicle(vehicle)

            if not self.is_script_enabled(vehicle_id):
                continue

            metrics["enabled_script_count"] += 1
            script_metrics = {
                "class": type(script).__name__,
                "started_before_tick": bool(script._started),
                "start_ms": 0.0,
                "update_ms": 0.0,
                "error": None,
            }
            if hasattr(script, "_reset_perf_metrics"):
                script._reset_perf_metrics()

            try:
                # Prima esecuzione: chiama on_start()
                if not script._started:
                    started_at = time.perf_counter()
                    script.on_start()
                    script_metrics["start_ms"] = (time.perf_counter() - started_at) * 1000.0
                    script._started = True

                # Aggiornamento periodico
                script._elapsed_time += dt
                update_started_at = time.perf_counter()
                script.on_update(dt)
                script_metrics["update_ms"] = (time.perf_counter() - update_started_at) * 1000.0

            except Exception as e:
                # CATTURA l'errore senza crashare il simulatore
                metrics["script_error_count"] += 1
                script_metrics["error"] = str(e)
                print(f"[ScriptManager] Errore nello script di '{vehicle_id}': {e}")
                traceback.print_exc()

            script_metrics["started_after_tick"] = bool(script._started)
            if script._started:
                metrics["started_script_count"] += 1
            if hasattr(script, "get_perf_metrics"):
                script_metrics["perf"] = script.get_perf_metrics()
            metrics["per_script"][vehicle_id] = script_metrics

        return metrics

    def notify_collision(self, entity_a_id: str, entity_b_id: str,
                         collision_data: dict):
        """
        Notifica gli script coinvolti di una collisione.
        Chiamato dal loop di simulazione.
        """
        for entity_id, other_id in [
            (entity_a_id, entity_b_id),
            (entity_b_id, entity_a_id)
        ]:
            script = self._scripts.get(entity_id)
            if script:
                try:
                    script.on_collision(other_id, collision_data)
                except Exception as e:
                    print(f"[ScriptManager] Errore in on_collision di '{entity_id}': {e}")

    def get_loaded_scripts(self) -> dict:
        """Restituisce info sugli script caricati (per debug)."""
        return {
            vid: {
                "path": self._script_paths.get(vid, "?"),
                "class": type(script).__name__,
                "started": script._started,
                "enabled": self.is_script_enabled(vid),
                "config": dict(self._script_configs.get(vid, {})),
            }
            for vid, script in self._scripts.items()
        }
