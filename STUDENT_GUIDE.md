# Guida Studenti

Questa guida assume che il simulatore, il server e la fisica esistano gia.
Il tuo lavoro e:

1. scegliere o creare una scena;
2. scegliere o creare un mezzo;
3. scrivere uno script Python che gli dia un comportamento.

L'idea del progetto e proprio questa: il "motore" resta sotto, tu giochi sopra con scene, mezzi e logiche.

## Modello Mentale

- Una scena e un file JSON in `backend/config/`.
- Un mezzo e definito da una entry nella scena piu un file `config_file` JSON.
- Uno script e un file Python che estende `DroneScript` o `RoverScript`.
- Lo script legge sensori dichiarati dal mezzo e scrive comandi attuatori.
- I comportamenti riusabili si parametrizzano con `script_config` nella scena o nei template.

## Avvio Rapido

### Launcher VS Code per studenti

In VS Code puoi premere `F5` e scegliere uno di questi launcher:

- `Studenti: Playground`: apre subito la scena pensata per fare prove.
- `Studenti: Scena Di Default`: apre la scena base del progetto.
- `Studenti: Scegli Scena`: ti fa scegliere da una lista di scene JSON.

Per quasi tutte le esercitazioni la scelta giusta e `Studenti: Playground`.

Per provare subito una scena pronta con piu script:

```powershell
cd backend
python main.py config/student_playground_scene.json
```

Poi apri:

- `http://localhost:8080`
- `http://localhost:8081`

Endpoint raw camera utili:

- `http://localhost:8081/api/cameras`
- `http://localhost:8081/api/<vehicle_id>/<camera_id>`
- `http://localhost:8081/api/<vehicle_id>/<camera_id>/pixels?width=128&height=72`

Nota:

- non c'e un endpoint generico unico tipo `/api/stream`
- il raw stream si legge sempre per coppia `veicolo/camera`
- l'endpoint `/api/raw-camera-frame` sul server principale e interno: serve al frontend per pubblicare i frame raw catturati

Nella scena playground trovi subito:

- un drone lead che pattuglia;
- un rover follower che usa il raw camera stream e un detector lato script per inseguirlo;
- un rover zig-zag;
- un drone che decolla e ruota.

## Come E Fatta Una Scena

File di esempio: `backend/config/student_playground_scene.json`

Ogni veicolo nella scena ha almeno questi campi:

```json
{
  "id": "follower_1",
  "type": "rover",
  "position": [0, 0.1, 6],
  "rotation": [0, 0, 0],
  "config_file": "rover_default.json",
  "script": "scripting/examples/target_follow_rover.py",
  "script_config": {
    "max_throttle": 0.88,
    "target_bbox_area": 0.022
  }
}
```

Significato:

- `type`: tipo di mezzo (`drone` o `rover`)
- `config_file`: modello del mezzo, con fisica, camere e sensori
- `script`: file Python del comportamento
- `script_config`: parametri del comportamento, senza toccare il file Python

## Come Creare Un Mezzo

Per iniziare non devi creare una nuova classe Python di veicolo.
Di solito basta duplicare un file JSON esistente:

- `backend/config/drone_default.json`
- `backend/config/drone_racer.json`
- `backend/config/rover_default.json`
- `backend/config/rover_scout.json`

Dentro cambi:

- velocita massime;
- reattivita;
- sterzo;
- ruote;
- camere;
- sensori dichiarati.

Esempio minimo rover:

```json
{
  "model_name": "My Student Rover",
  "drive": {
    "max_speed": 4.0,
    "responsiveness": 5.0,
    "drive_mode": "rear"
  },
  "steering": {
    "max_angle": 35,
    "responsiveness": 6.0,
    "wheelbase": 1.0
  },
  "sensors": {
    "position": { "enabled": true, "source": "physics" },
    "velocity": { "enabled": true, "source": "physics" },
    "heading": { "enabled": true, "source": "physics" },
    "camera_sources": [
      { "id": "front_cam", "camera_id": "front_cam", "source": "mounted_camera", "max_distance": 40.0 }
    ]
  },
  "cameras": [
    {
      "id": "front_cam",
      "name": "Front Camera",
      "position": [0, 0.2, -0.35],
      "rotation": [0, 0, 0],
      "fov": 80
    }
  ]
}
```

Regola importante: uno script puo leggere solo i sensori che hai dichiarato nel mezzo.

## Come Scrivere Uno Script

### Rover

```python
from scripting.api import RoverScript


class MyRover(RoverScript):
    def on_start(self):
    self.speed = self.get_float_setting("speed", 0.6)

    def on_update(self, dt):
        self.set_throttle(self.speed)
        self.set_steering(0.0)
        self.set_brake(0.0)

    def on_collision(self, other_id, collision_info):
        self.stop()
```

### Drone

```python
from scripting.api import DroneScript


class MyDrone(DroneScript):
    def on_start(self):
    self.target_altitude = self.get_float_setting("target_altitude", 2.5)

    def on_update(self, dt):
    self.hold_altitude(self.target_altitude)
    if self.read_altimeter() >= self.target_altitude - 0.2:
      self.move_forward(0.3)

    def on_collision(self, other_id, collision_info):
        self.stop()
```

### Drone che segue un marker ArUco

```python
from scripting.api import DroneScript


class MyArucoFollower(DroneScript):
  def on_start(self):
    self.camera_id = self.get_setting("camera_id", "front_cam")
    self.target_vehicle_id = self.get_setting("target_vehicle_id", "aruco_target_1")
    target_info = self.get_scene_vehicle_info(self.target_vehicle_id) or {}
    self.marker_id = int(target_info.get("config", {}).get("aruco_id", 21))

  def on_update(self, dt):
    target = self.find_aruco_marker(
      self.camera_id,
      self.marker_id,
      interval=0.15,
      width=320,
      height=240,
      overlay=True,
      overlay_meta={"mode": "follow"},
    )
    if target is None:
      self.rotate(0.15)
      self.hold_altitude(2.2)
      return

    self.fly_toward_detection(
      target,
      target_altitude=2.2,
      target_bbox_area=0.05,
      stop_bbox_area=0.08,
    )
```

Nel demo ArUco puoi quindi far seguire direttamente il mezzo mobile impostando `target_vehicle_id` invece di copiare a mano il numero del marker.

## API Essenziale Da Ricordare

Per tutti i mezzi:

- `get_position()`
- `get_velocity()`
- `read_orientation_sensor()`
- `list_available_sensors()`
- `list_camera_sensor_ids()`
- `read_camera_sensor(camera_id)`
- `read_camera_pixels(camera_id, ...)`
- `read_camera_image(camera_id, ...)`
- `detect_objects_with_detector(camera_id, detector, ...)`
- `scan_cameras_with_detector([...], detector, ...)`
- `find_aruco_markers(camera_id, ...)`
- `find_aruco_marker(camera_id, marker_id, ...)`
- `select_detection(detections, ...)`
- `get_detection_summary(detection)`
- `get_bbox_center(detection)`
- `get_bbox_center_offset(detection)`
- `get_bbox_size(detection)`
- `get_bbox_area(detection)`
- `get_script_config()`
- `get_setting(name, default)`
- `get_float_setting(name, default)`
- `get_int_setting(name, default)`
- `get_bool_setting(name, default)`
- `get_list_setting(name, default)`
- `set_debug_vector(...)`

API debug/ground truth da usare solo per test controllati:

- `read_ground_truth_camera_pixels(camera_id, ...)`
- `read_ground_truth_camera_image(camera_id, ...)`
- `detect_objects_ground_truth(camera_id, ...)`
- `scan_cameras_ground_truth([...])`

Importante:

- `read_camera_pixels()` restituisce la vista reale low-res della camera, senza overlay o bbox gia pronte.
- `read_camera_pixels(width=..., height=...)` ridimensiona il frame disponibile, ma non cambia la cattura nativa della camera.
- La cattura nativa si imposta nella scena con `raw_camera_resolution`.
- La frequenza massima della cattura si imposta nella scena con `raw_camera_fps`.
- Le bbox per CV vera devono essere calcolate nel tuo script a partire da quei pixel, oppure con helper come `find_aruco_marker()`.
- Le API `ground_truth_*` leggono informazione privilegiata della scena e non vanno usate come percezione reale.

Per i droni:

- `takeoff()`
- `set_thrust()`
- `move_forward()`
- `move_right()`
- `rotate()`
- `read_altimeter()`
- `hold_altitude(target_altitude, ...)`
- `fly_toward_detection(detection, ...)`

Per i rover:

- `set_throttle()`
- `set_steering()`
- `set_brake()`
- `read_speedometer()`
- `read_heading_sensor()`
- `drive_toward_detection(detection, ...)`

## Semantica Della Raw Camera

Per evitare confusione, tieni separate queste tre idee:

1. `raw_camera_resolution` nella scena: e la risoluzione nativa con cui il frontend cattura e invia i frame raw al backend.
2. `raw_camera_fps` nella scena: e la frequenza massima con cui quei frame vengono aggiornati.
3. `read_camera_pixels(camera_id, width, height)`: non cambia la cattura; prende l'ultimo frame disponibile e lo ridimensiona per il tuo script.

Quindi, se vuoi una CV piu stabile:

1. alza `raw_camera_resolution` se il target e troppo piccolo;
2. alza `raw_camera_fps` se il target si muove molto;
3. usa `width` e `height` del detector per decidere quanto grande vuoi elaborare il frame nel tuo script.

## Come Funziona `script_config`

Questo e il punto del passo 2.

Prima: per cambiare un comportamento dovevi aprire il file Python e modificare numeri hardcoded.

Adesso: il file Python contiene la logica, mentre i numeri stanno fuori nella scena o nel template.

Quindi puoi avere lo stesso script riusato cosi:

- follower lento;
- follower aggressivo;
- patrol stretta;
- patrol larga;
- zigzag corto o ampio.

Esempio:

```json
"script_config": {
  "max_throttle": 0.55,
  "steering_gain": 0.9,
  "target_bbox_area": 0.03
}
```

Dentro lo script leggi i parametri cosi:

```python
self.max_throttle = self.get_float_setting("max_throttle", 0.82)
```

Questo rende i comportamenti:

- piu riusabili;
- piu facili da spiegare a lezione;
- piu facili da confrontare tra gruppi di studenti;
- piu facili da ottimizzare senza duplicare script.

## Esempi Pronti Da Aprire

Script semplici:

- `backend/scripting/examples/drone_takeoff_spin.py`
- `backend/scripting/examples/rover_zigzag.py`
- `backend/scripting/examples/simple_patrol.py`
- `backend/scripting/examples/target_follow_rover.py`
- `backend/scripting/examples/aruco_follow_drone.py`
- `backend/scripting/examples/aruco_spotter_drone.py`

Scena pronta:

- `backend/config/student_playground_scene.json`

## Due Giochi Veloci Da Fare

### 1. Follower piu timido o piu aggressivo

Nel follower cambia solo `script_config`:

```json
"script_config": {
  "max_throttle": 0.45,
  "stop_bbox_area": 0.04
}
```

oppure:

```json
"script_config": {
  "max_throttle": 1.0,
  "steering_gain": 1.4,
  "target_bbox_area": 0.015
}
```

### 2. Zig-zag piu largo

Nel rover zigzag cambia:

```json
"script_config": {
  "cruise_throttle": 0.8,
  "steering_amplitude": 1.0,
  "switch_interval": 0.8
}
```

### 3. Patrol diversa senza toccare Python

Nel drone patrol cambia:

```json
"script_config": {
  "target_altitude": 4.0,
  "cruise_speed": 0.8,
  "leg_duration": 1.6,
  "turn_rate": 0.9
}
```

## Regola Pratica Per Gli Studenti

Se vuoi un comportamento nuovo:

1. prima prova a ottenerlo cambiando solo `script_config`;
2. se non basta, duplica uno script esempio;
3. se non basta ancora, crea anche un nuovo `config_file` per il mezzo.

Questo ti aiuta a separare bene tre idee diverse:

1. scena;
2. mezzo;
3. comportamento.
