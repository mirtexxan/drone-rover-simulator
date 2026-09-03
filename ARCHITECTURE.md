# Architettura del Simulatore Drone & Rover

## Diagramma di Sistema

```
┌─────────────────────────────────────────────────────────────┐
│                        BROWSER                               │
│                                                              │
│  ┌──────────┐  ┌──────────────┐  ┌────────────────────┐    │
│  │  HUD     │  │ Three.js     │  │ Camera Controller  │    │
│  │  Overlay │  │ Renderer     │  │ (Orbit/Follow/FPV) │    │
│  └──────────┘  └──────┬───────┘  └────────────────────┘    │
│                        │                                     │
│  ┌─────────────────────┴──────────────────────────────┐     │
│  │              Scene Builder                          │     │
│  │    (Converte stato JSON → oggetti Three.js)        │     │
│  └─────────────────────┬──────────────────────────────┘     │
│                        │                                     │
│  ┌─────────────┐  ┌───┴───────┐                            │
│  │ Input       │  │ WebSocket │                            │
│  │ Handler     │──│ Client    │                            │
│  └─────────────┘  └───┬───────┘                            │
└────────────────────────┼────────────────────────────────────┘
                         │ WebSocket (JSON)
                         │ porta 8080
┌────────────────────────┼────────────────────────────────────┐
│                  PYTHON SERVER                               │
│                        │                                     │
│  ┌─────────────────────┴──────────────────────────────┐     │
│  │              WebSocket Server (aiohttp)             │     │
│  │    + HTTP server per file statici frontend          │     │
│  └─────────────────────┬──────────────────────────────┘     │
│                        │                                     │
│  ┌─────────────────────┴──────────────────────────────┐     │
│  │                 Simulation Loop                      │     │
│  │   ┌──────────────────────────────────────────┐      │     │
│  │   │ Per ogni tick (60 Hz):                   │      │     │
│  │   │  1. Ricevi input dal client              │      │     │
│  │   │  2. Esegui script utente (ScriptManager) │      │     │
│  │   │  3. Aggiorna veicoli                     │      │     │
│  │   │  4. Step fisica (PyBullet)               │      │     │
│  │   │  5. Rileva collisioni                    │      │     │
│  │   │  6. Invia stato aggiornato al client     │      │     │
│  │   └──────────────────────────────────────────┘      │     │
│  └─────────────────────┬──────────────────────────────┘     │
│                        │                                     │
│  ┌────────┬────────────┴───────┬───────────────────┐        │
│  │        │                    │                   │        │
│  │  ┌─────┴──────┐  ┌────────┴───────┐  ┌───────┴──────┐ │
│  │  │   Scene    │  │  Physics       │  │  Script      │ │
│  │  │   Manager  │  │  Engine        │  │  Manager     │ │
│  │  │            │  │  (PyBullet)    │  │              │ │
│  │  └─────┬──────┘  └────────────────┘  └───────┬──────┘ │
│  │        │                                      │        │
│  │  ┌─────┴──────────────────────────────┐      │        │
│  │  │         Vehicles                    │      │        │
│  │  │  ┌─────────┐  ┌──────────┐        │      │        │
│  │  │  │  Drone  │  │  Rover   │        │◄─────┘        │
│  │  │  │         │  │          │        │ API scripting  │
│  │  │  └────┬────┘  └────┬─────┘        │                │
│  │  │       │             │              │                │
│  │  │  ┌────┴─────────────┴────┐        │                │
│  │  │  │    Camera System      │        │                │
│  │  │  └───────────────────────┘        │                │
│  │  └────────────────────────────────────┘                │
│  │                                                        │
│  └────────────────────────────────────────────────────────┘
└───────────────────────────────────────────────────────────────┘
```

---

## Componenti Backend

### 1. `core/simulation.py` — Loop di Simulazione

Il cuore del sistema. Gestisce il ciclo principale:
- **Tick rate fisso** a 60 Hz per garantire determinismo
- Coordina tutti i sottosistemi (fisica, veicoli, script, rete)
- Mantiene il tempo di simulazione separato dal tempo reale

### 2. `core/physics_engine.py` — Wrapper Fisico

Astrazione sopra PyBullet. Scelte:
- **PyBullet in modalità DIRECT** (nessuna GUI nativa — il rendering è nel browser)
- **Coordinate Y-up** per coerenza con Three.js (gravità su asse Y negativo)
- Espone metodi semplici: `create_body()`, `apply_force()`, `step()`, `get_state()`
- Gestisce rilevamento collisioni e le notifica ai veicoli

### 3. `core/scene.py` — Gestore Scena

- Carica scene da file JSON
- Crea entità fisiche (terreno, ostacoli, veicoli)
- Serializza lo stato completo per invio al frontend
- **Hook per futuro editor GUI**: il formato rimane JSON

### 4. `core/entity.py` — Entità Base

Classe base per qualsiasi oggetto nella scena:
- Posizione, rotazione, scala
- ID univoco
- Collegamento al body fisico in PyBullet
- Serializzazione a dizionario per il protocollo WebSocket

---

## Componenti Veicoli

### 5. `vehicles/base_vehicle.py` — Veicolo Base (Abstract)

Classe astratta che definisce l'interfaccia comune:
- `apply_input(action, value)` — riceve comandi
- `update(dt)` — aggiornamento per tick
- `get_state()` — stato serializzabile
- `attach_camera(camera)` — aggiunge telecamera
- `get_cameras()` — lista telecamere attaccate

### 6. `vehicles/drone.py` — Drone

Modello fisico:
- **4 rotori** con thrust individuale configurabile
- **Massa, inerzia, drag** configurabili da JSON
- **Risposta motori**: ritardo configurabile (smooth o reattivo)
- Stabilizzazione automatica opzionale (configurabile)

Parametri configurabili (da `drone_default.json`):
```
mass, dimensions, rotor_positions, max_thrust_per_rotor,
motor_response_time, drag_coefficient, auto_stabilize
```

### 7. `vehicles/rover.py` — Rover

Modello fisico:
- **Trazione**: anteriore (FWD), posteriore (RWD), integrale (AWD)
- **Motore**: coppia massima, curve di risposta
- **Sterzo**: angolo massimo, velocità di sterzata
- **Ruote**: raggio, attrito, sospensioni

Parametri configurabili (da `rover_default.json`):
```
mass, dimensions, drive_type, num_wheels, wheel_radius,
max_motor_torque, max_steering_angle, suspension_stiffness,
wheel_friction, motor_response_time
```

---

## Sistema Telecamere

### 8. `cameras/camera.py`

Ogni telecamera ha:
- **Posizione e rotazione** relative al veicolo parent (o assolute se libera)
- **FOV, aspect ratio** configurabili
- **ID** univoco per selezione da frontend

Il frontend gestisce 3 modalità:
1. **Free Camera** — OrbitControls, l'utente guarda liberamente
2. **Follow Camera** — segue un veicolo da dietro
3. **FPV Camera** — vista dalla telecamera montata sul veicolo

---

## Sistema Scripting

### 9. `scripting/api.py` — API Pubblica

L'interfaccia che gli studenti vedono e usano. Due classi principali:

```python
class DroneScript:
    # Metodi da sovrascrivere
    on_start()
    on_update(dt)
    on_collision(other)

    # Metodi disponibili (azioni)
    takeoff(altitude)
    land()
    set_thrust(value)              # 0.0 - 1.0
    set_rotor_thrust(rotor_id, value)
    move_forward(speed)
    move_right(speed)
    rotate(yaw_rate)
    stop()

    # Metodi disponibili (sensori)
    get_position() -> (x, y, z)
    get_altitude() -> float
    get_velocity() -> (vx, vy, vz)
    get_rotation() -> (roll, pitch, yaw)
    get_battery() -> float          # Futuro
    get_camera_image() -> Image     # Futuro
```

```python
class RoverScript:
    on_start()
    on_update(dt)
    on_collision(other)

    set_throttle(value)             # -1.0 a 1.0
    set_steering(value)             # -1.0 a 1.0
    set_brake(value)                # 0.0 a 1.0
    stop()

    get_position() -> (x, y, z)
    get_speed() -> float
    get_heading() -> float
    get_wheel_speeds() -> list
```

### 10. `scripting/script_manager.py`

- Carica script Python dinamicamente
- Assegna script a veicoli specifici
- Chiama `on_update()` ogni tick
- Gestisce errori negli script studenti senza crashare il simulatore

---

## Protocollo di Comunicazione (WebSocket)

### Server → Client

**Inizializzazione scena:**
```json
{
  "type": "scene_init",
  "data": {
    "ground": { "width": 50, "depth": 50, "color": "#4a7c59" },
    "obstacles": [
      {
        "id": "obs_1",
        "type": "box",
        "position": [5, 0.5, 3],
        "size": [1, 1, 1],
        "color": "#888888"
      }
    ],
    "vehicles": [
      {
        "id": "drone_1",
        "type": "drone",
        "position": [0, 2, 0],
        "rotation": [0, 0, 0, 1],
        "config": { "dimensions": [0.4, 0.1, 0.4] }
      }
    ]
  }
}
```

**Aggiornamento stato (60 Hz):**
```json
{
  "type": "state_update",
  "timestamp": 1234567890.123,
  "data": {
    "vehicles": {
      "drone_1": {
        "position": [0.1, 2.0, 0.05],
        "rotation": [0, 0, 0, 1],
        "rotors": [0.8, 0.8, 0.8, 0.8],
        "cameras": {
          "front_cam": {
            "position": [0.1, 2.1, 0.15],
            "rotation": [0, 0, 0, 1]
          }
        }
      }
    }
  }
}
```

**Notifica collisione:**
```json
{
  "type": "collision",
  "data": {
    "entity_a": "drone_1",
    "entity_b": "obs_1",
    "point": [5, 1.5, 3],
    "normal": [1, 0, 0]
  }
}
```

### Client → Server

**Input utente:**
```json
{
  "type": "input",
  "data": {
    "vehicle_id": "drone_1",
    "actions": {
      "move_forward": 1.0,
      "move_right": 0.0,
      "ascend": 0.5,
      "yaw": 0.0
    }
  }
}
```

**Cambio veicolo selezionato:**
```json
{
  "type": "select_vehicle",
  "data": { "vehicle_id": "rover_1" }
}
```

**Cambio modalità camera:**
```json
{
  "type": "camera_mode",
  "data": {
    "mode": "fpv",
    "camera_id": "front_cam",
    "vehicle_id": "drone_1"
  }
}
```

---

## Sistema di Coordinate

**Convenzione uniforme Y-up** in tutto il sistema:

```
        Y (alto)
        │
        │
        │
        └───────── X (destra)
       /
      /
     Z (verso l'osservatore)
```

- **Terreno**: piano XZ a Y = 0
- **Gravità**: [0, -9.81, 0]
- **Rotazioni**: quaternioni [x, y, z, w] (compatibili PyBullet ↔ Three.js)

PyBullet è configurato con gravità Y-negativa anziché il suo default Z-negativa,
per mantenere coerenza diretta con Three.js ed evitare conversioni.

---

## Flusso Dati

```
1. Utente preme tasto
   ↓
2. InputHandler cattura evento → JSON → WebSocket → Python
   ↓
3. ws_server riceve → passa a Simulation
   ↓
4. Simulation:
   a. Passa input allo ScriptManager (che può sovrascriverlo)
   b. ScriptManager chiama on_update() degli script attivi
   c. Veicoli applicano forze a PhysicsEngine
   d. PhysicsEngine.step() → aggiorna posizioni
   e. Rileva collisioni → notifica veicoli e script
   ↓
5. Simulation serializza stato → WebSocket → Browser
   ↓
6. SceneBuilder aggiorna posizioni/rotazioni degli oggetti Three.js
   ↓
7. Renderer disegna il frame
```

---

## Punti di Estensione

Ogni componente è progettato per essere esteso indipendentemente:

| Componente | Come estendere |
|---|---|
| Nuovo tipo veicolo | Creare classe che estende `BaseVehicle` in `vehicles/` |
| Nuovo script | Creare file Python che estende `DroneScript`/`RoverScript` |
| Sensori | Aggiungere metodi alla API in `scripting/api.py` |
| Ostacoli dinamici | Estendere `Entity` in `core/entity.py` |
| GUI configurazione | Creare editor che produce/legge JSON (hook già previsti) |
| AI/ML | Importare librerie Python dentro gli script |
| Registro/Replay | Salvare stream di `state_update` in file JSON |
| Multiplayer | Gestire più WebSocket client in `ws_server.py` |
