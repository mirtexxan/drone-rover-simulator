# Simulazione Geometrica Rover/Drone (Pygame)

Questa app simula una scena 3D semplificata con:
- pannello sinistro: vista top-down (volo di uccello)
- pannello destro: POV del rover

Obiettivo: studiare movimento su piano, altitudine del drone, campo visivo con cono 3D e visibilita del drone (anche parziale).

## Stato attuale

File principali:
- `simulazione_geometrica.py`: applicazione completa
- `.gitignore`: regole minime Python

Funzionalita implementate:
- rover `R` su piano XY (frecce)
- drone `D` su XY (WASD) + quota Z (Q/E)
- FOV rover ruotabile:
  - yaw: PageUp/PageDown
  - pitch: Home/End
- test visibilita drone dentro cono 3D con sfera (parzialmente visibile incluso)
- proiezione top-down del footprint del cono sul pavimento (intersezione realistica col piano z=0)
- pannello POV rover con orizzonte + pavimento marrone
- clipping del pannello destro per evitare sconfinamento nel sinistro

## Requisiti

- Python 3.14+
- `pygame-ce` (consigliato su Python 3.14)

Installazione dipendenza:

```powershell
python -m pip install pygame-ce
```

Nota: nel codice l'import e `import pygame`, valido anche con `pygame-ce`.

## Avvio

```powershell
python simulazione_geometrica.py
```

Se `python` non e nel PATH, usare il path completo dell'interprete configurato nel sistema.

## Controlli

Movimento rover:
- Freccia sinistra/destra: X
- Freccia su/giu: Y

Movimento drone:
- `W A S D`: piano XY
- `Q`: aumenta quota
- `E`: diminuisce quota

Campo visivo rover:
- `PageUp` / `PageDown`: rotazione yaw
- `Home` / `End`: inclinazione pitch

Generale:
- `ESC`: uscita

## Architettura rapida (per continuita AI)

Entry point:
- `main()`

Blocchi geometrici chiave:
- `direction_from_yaw_pitch(yaw, pitch)`
  - crea il vettore forward normalizzato
- `build_camera_basis(yaw, pitch)`
  - base camera (right, up, forward)
- `sphere_visible_in_cone(...)`
  - verifica visibilita del drone come sfera dentro cono (inclusa visibilita parziale)
- `_ray_on_cone_surface(...)`
  - genera direzioni sui raggi di bordo del cono
- `draw_fov_projection_left(...)`
  - calcola l'intersezione dei raggi col piano pavimento `z=0` e disegna il footprint nel pannello sinistro
- `world_to_camera(...)`
  - converte da mondo a coordinate camera per proiezione nel pannello destro

Rendering:
- `draw_topdown_grid(...)`: griglia top-down
- `draw_right_background(...)`: cielo, orizzonte, pavimento marrone e linee prospettiche

Parametri da toccare in sicurezza (in alto nel file):
- dimensioni finestra/pannelli
- velocita rover/drone
- limiti quota drone
- apertura e range FOV
- velocita di rotazione yaw/pitch
- colori

## Invarianti geometriche da NON rompere

1. Il test visibilita usa la stessa origine camera usata nel POV (`ROVER_CAMERA_Z`).
2. `forward`, `right`, `up` devono restare ortonormali (normalizzazione sempre necessaria).
3. La visibilita parziale usa il raggio angolare della sfera (`asin(radius/dist)`).
4. Il footprint top-down del cono deve derivare da intersezione 3D con il piano, non da sola scala 2D.
5. Nel rendering POV va mantenuto `screen.set_clip(right_panel)` durante il draw del pannello destro.

## Problemi noti / miglioramenti possibili

- Occlusioni reali non implementate (non ci sono ostacoli 3D).
- Il pavimento del pannello destro e prospettico ma stilizzato.
- Manca un sistema di test automatici dedicato a questa app specifica.

## Roadmap suggerita (per prossimo modello AI)

1. Aggiungere preset FOV live (`[`/`]` per apertura, `-`/`+` per range).
2. Aggiungere ostacoli 3D e ray intersection per occlusione drone.
3. Aggiungere mini-debug overlay con vettori forward/right/up.
4. Aggiungere registrazione tracce rover/drone e reset scena (`R`).
5. Introdurre test unitari per funzioni geometriche pure.

## Checklist rapida per chi continua

1. Lanciare l'app e verificare i controlli base.
2. Verificare che il drone NON disegni mai nel pannello sinistro dal POV.
3. Verificare che cambiando pitch il footprint del cono sul pannello sinistro cambi forma coerente.
4. Verificare coerenza tra stato "drone visibile" e presenza nel POV.
5. Compilare con:

```powershell
python -m py_compile simulazione_geometrica.py
```
