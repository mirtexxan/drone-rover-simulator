# Drone & Rover 3D Simulator

> **WIP da rivedere.** Questa versione integra la riscrittura Three.js/Python
> sviluppata localmente dopo il prototipo iniziale. I flussi principali e i test
> automatici funzionano, ma documentazione e architettura richiedono una revisione
> complessiva prima di considerare il progetto stabile.

Il prototipo Pygame originario resta disponibile in
[`legacy/simulazione_geometrica.py`](legacy/simulazione_geometrica.py).

---

## Lancio rapido

### 1. Installa le dipendenze

```bash
cd backend
pip install -r requirements.txt
```

Per sviluppo e test automatici:

```bash
cd backend
pip install -r requirements.txt -r requirements-dev.txt
```

### 2. Avvia il server

```bash
cd backend
python main.py
```

Il server parte su **http://localhost:8080** (default).

Per cambiare porta usa la variabile d'ambiente `SIM_PORT`:

```powershell
# PowerShell
$env:SIM_PORT="9000"; python main.py
```

```bash
# Bash / macOS / Linux
SIM_PORT=9000 python main.py
```

### 3. Apri il client

Apri il browser su **http://localhost:8080** (o la porta scelta).
Il frontend si connette automaticamente al server sulla stessa porta.

### 4. Camera streaming (opzionale)

Il simulatore avvia automaticamente un secondo server su **porta + 1** (default: 8081)
che espone le telecamere dei veicoli:

- **http://localhost:8081** — indice con tutte le telecamere disponibili
- **http://localhost:8081/view/drone_1/front_cam** — vista 3D dalla camera nel browser
- **http://localhost:8081/api/cameras** — elenco JSON di tutte le cam
- **http://localhost:8081/api/drone_1/front_cam** — stato JSON (posizione, rotazione, fov)
- **http://localhost:8081/api/drone_1/front_cam/pixels?width=128&height=72** — raw RGB low-res della camera

Lo stream `/pixels` della camera e raw RGB low-res della vista reale renderizzata nel frontend,
senza bbox o overlay baked-in. Le utility geometriche/ground-truth restano disponibili solo
come API di debug/testing e non rappresentano percezione reale.

### Marker ArUco nella scena

Puoi aggiungere marker ArUco sia come oggetti autonomi nella scena sia come payload agganciati ai veicoli.

Configurazione scena:

```json
{
  "aruco_markers": [
    {
      "id": "marker_free_1",
      "aruco_id": 7,
      "position": [0.0, 2.4, -2.0],
      "rotation": [0, 180, 0],
      "size": [0.9, 0.9],
      "motion": {
        "pattern": "circle",
        "radius": 1.2,
        "speed": 0.25,
        "axis": "y"
      }
    }
  ],
  "vehicles": [
    {
      "id": "drone_1",
      "type": "drone",
      "position": [0, 2, 0],
      "config_file": "drone_default.json",
      "aruco_markers": [
        {
          "id": "drone_1_tag",
          "aruco_id": 12,
          "size": [0.45, 0.45],
          "mount": {
            "position": [0.0, 0.0, 0.33],
            "rotation": [0, 180, 0]
          }
        }
      ]
    }
  ]
}
```

Da script Python puoi rilevarli dal raw camera stream con:

```python
detections = self.detect_aruco_with_cached_detector(
    'front_cam',
    interval=0.5,
    width=320,
    height=240,
)
for det in detections:
    print(det['marker_id'], det['bbox'])
```

I PNG dei marker vengono generati automaticamente in `frontend/static/aruco/` quando la scena li referenzia.

Nota sugli endpoint:

- non esiste un endpoint generico unico tipo `/api/stream`
- il read path pubblico e per-camera: `/api/<vehicle_id>/<camera_id>/pixels`
- il write path `/api/raw-camera-frame` esiste sul server principale ed e usato internamente dal frontend per pubblicare i frame raw catturati

Per cambiare porta: `SIM_CAMERA_PORT=9001 python main.py`

Per abilitare i log diagnostici del raw pipeline solo quando servono:

```powershell
$env:SIM_DEBUG_RAW="1"; python main.py
```

Nel frontend principale puoi anche aprire `http://localhost:8080/?debug=1` per vedere i log browser `[RawCapture]`.

L'API REST è pensata per l'accesso programmatico da script AI / computer vision:

```python
import requests
cameras = requests.get('http://localhost:8081/api/cameras').json()
cam = requests.get('http://localhost:8081/api/drone_1/front_cam').json()
pixels = requests.get('http://localhost:8081/api/drone_1/front_cam/pixels?width=128&height=72').json()
print(cam['position'], cam['rotation'], cam['fov'])
print(pixels['width'], pixels['height'], pixels['color_space'])
```

### VS Code — Launch con un click

Il progetto include una configurazione in `.vscode/launch.json`.
Premi **F5** per avviare il server sulla porta **8080** (hardcodata nel JSON).
Per cambiare porta, modifica il campo `SIM_PORT` in `.vscode/launch.json`.

### Profiling computazionale

Per profilare backend e frontend insieme usa il launch profile:

- `Docente/Profiling: Playground Full Stack`
- oppure `Docente/Profiling: Scegli Scena`

Questi profili:

- attivano `SIM_TIMING=1`
- scrivono i JSONL in `backend/output/timing/`
- aprono il browser in `?debug=1` per abilitare il campionamento performance lato frontend
- attivano anche `SIM_DEBUG_RAW=1` per log raw camera piu leggibili durante il profiling

Nel file timing trovi ora eventi utili come:

- `tick`: breakdown backend per `process_inputs`, `script_tick`, `vehicle_update`, `physics_step_wrapper`, `sync_all_from_physics`, `process_collisions`
- `tick.script_metrics`: breakdown per script, incluso tempo `on_start`, tempo `on_update`, letture camera raw, detector calls, detector ms, overlay publish count
- `broadcast`: serializzazione e invio degli update al frontend
- `perf_metrics`: campioni periodici lato frontend con frame time, render time, raw camera capture/readPixels/upload e traffico WebSocket
- `debug_note`: annotazioni manuali inviate dal pannello debug

---

## Panoramica

Simulatore 3D didattico per l'interazione tra droni e rover in ambienti configurabili.
Progettato per essere **modulare, espandibile e comprensibile** da studenti che vogliono
imparare a fare scripting di veicoli autonomi.

### Scelte architetturali chiave

| Decisione | Scelta | Motivazione |
|---|---|---|
| **Rendering** | Three.js (browser) | Zero installazione, accessibile via browser |
| **Backend/Logica** | Python | Linguaggio didattico, ideale per futuro AI |
| **Comunicazione** | WebSocket (aiohttp) | Tempo reale bidirezionale, un solo server |
| **Fisica** | Arcade (numpy) | Modello velocity-based, senza dipendenze pesanti |
| **Configurazione** | JSON | Semplice, leggibile, versionabile |
| **Scripting studenti** | Python (API dedicata) | Stesso linguaggio del backend, curva piatta |
| **UI** | Viewport 3D minimale | Prima fase: solo rendering + controlli base |

> Per dettagli approfonditi sull'architettura, vedi [ARCHITECTURE.md](ARCHITECTURE.md)

---

## Struttura del Progetto

```
drone-rover-simulator/
│
├── README.md                    # Questo file
├── ARCHITECTURE.md              # Architettura dettagliata
│
├── backend/                     # Python - logica, fisica, scripting
│   ├── main.py                  # Entry point del server
│   ├── requirements.txt         # Dipendenze Python
│   │
│   ├── config/                  # File di configurazione JSON
│   │   ├── default_scene.json   # Scena di default
│   │   ├── drone_default.json   # Config drone di default
│   │   └── rover_default.json   # Config rover di default
│   │
│   ├── core/                    # Moduli core del simulatore
│   │   ├── simulation.py        # Loop principale di simulazione
│   │   ├── physics_engine.py    # Motore fisico arcade (numpy)
│   │   ├── scene.py             # Gestore della scena
│   │   └── entity.py            # Classe base per entità
│   │
│   ├── vehicles/                # Modelli dei veicoli
│   │   ├── base_vehicle.py      # Classe base astratta
│   │   ├── drone.py             # Implementazione drone
│   │   └── rover.py             # Implementazione rover
│   │
│   ├── cameras/                 # Sistema telecamere
│   │   └── camera.py            # Camera configurabile
│   │
│   ├── scripting/               # Sistema scripting per studenti
│   │   ├── api.py               # API pubblica (studenti usano questa)
│   │   ├── script_manager.py    # Carica e gestisce gli script
│   │   └── examples/            # Script di esempio
│   │       ├── manual_control.py
│   │       └── simple_patrol.py
│   │
│   └── network/                 # Comunicazione WebSocket
│       └── ws_server.py         # Server WebSocket + HTTP
│
└── frontend/                    # JavaScript - solo rendering
    ├── index.html               # Pagina principale
    └── src/
        ├── main.js              # Entry point frontend
        ├── renderer.js          # Setup Three.js
        ├── scene_builder.js     # Costruisce oggetti 3D dallo stato
        ├── camera_controller.js # Controlli telecamera
        ├── input_handler.js     # Gestione input tastiera/mouse
        ├── ws_client.js         # Client WebSocket
        └── ui/
            └── hud.js           # HUD overlay minimale
```

---

## Controlli

| Tasto | Azione |
|---|---|
| `W/A/S/D` | Muovi veicolo selezionato |
| `Space` | Drone: sali / Rover: freno |
| `Shift` | Drone: scendi |
| `Q/E` | Drone: rotazione (yaw) / Rover: sterzo |
| `Tab` | Cambia veicolo selezionato |
| `C` | Cicla modalità telecamera (segui / FPV) |
| `V` | Cicla telecamere on-board (in FPV) |

---

## Scrivere Script (per studenti)

Gli script controllano il comportamento dei veicoli. Ogni script è un file Python
che estende `DroneScript` o `RoverScript`:

```python
from scripting.api import DroneScript

class MyScript(DroneScript):
    def on_start(self):
        """Eseguito una volta all'avvio."""
        self.takeoff(altitude=2.0)

    def on_update(self, dt):
        """Eseguito ad ogni tick della simulazione."""
        if self.get_altitude() < 2.0:
            self.set_thrust(0.8)
        else:
            self.move_forward(speed=1.0)

    def on_collision(self, other):
        """Eseguito quando avviene una collisione."""
        self.stop()
```

Vedi `backend/scripting/examples/` per esempi completi.
Vedi `backend/scripting/api.py` per la documentazione completa dell'API.

Per una guida pratica pensata per studenti, con scene, mezzi, `script_config`
e esempi pronti da modificare, vedi [STUDENT_GUIDE.md](STUDENT_GUIDE.md).

Per giocare subito:

```powershell
cd backend
python main.py config/student_playground_scene.json
```

---

## Configurazione Scene

Le scene sono definite in file JSON. Esempio minimo:

```json
{
  "name": "Test Arena",
  "ground": { "width": 50, "depth": 50 },
  "obstacles": [
    { "type": "box", "position": [5, 0.5, 3], "size": [1, 1, 1] }
  ],
  "vehicles": [
    { "type": "drone", "id": "drone_1", "position": [0, 2, 0], "config": "drone_default.json" },
    { "type": "rover", "id": "rover_1", "position": [0, 0, 5], "config": "rover_default.json" }
  ]
}
```

---

## Espandibilità

Il progetto è progettato per crescere:

- **Nuovi tipi di veicolo**: estendi `BaseVehicle` in `backend/vehicles/`
- **Nuovi script**: crea file in `backend/scripting/examples/` o una cartella dedicata
- **GUI configurazione**: i JSON rimangono il formato sottostante, una GUI li produce
- **AI / Machine Learning**: gli script possono importare qualsiasi libreria Python
- **Sensori aggiuntivi**: estendi il sistema camera in `backend/cameras/`
- **Multiplayer**: il WebSocket è già predisposto per più client
