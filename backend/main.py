"""
main.py — Entry point del simulatore.

Avvia tutto il sistema:
  1. Crea la simulazione (fisica + scena)
  2. Carica la scena di default
  3. Avvia il server WebSocket/HTTP (porta principale)
  4. Avvia il server camera streaming (porta secondaria)
  5. Avvia il loop di simulazione

Uso:
    python main.py                          # Scena di default
    python main.py config/my_scene.json     # Scena custom

Poi aprire il browser su http://localhost:8080
Camera streaming su http://localhost:8081
"""

import asyncio
import atexit
import os
import signal
import socket
import sys

from core.simulation import Simulation
from network.ws_server import WebSocketServer
from network.camera_stream_server import CameraStreamServer


# ── Configurazione ──
DEFAULT_SCENE = "config/default_scene.json"
HOST = "0.0.0.0"
PORT = int(os.environ.get("SIM_PORT", 8080))
CAMERA_PORT = int(os.environ.get("SIM_CAMERA_PORT", PORT + 1))
MAX_PORT_RETRIES = 10
PID_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".sim.pid")


# ── Gestione PID file ──

def _kill_old_instance():
    """Legge il PID file e termina l'istanza precedente se ancora viva."""
    if not os.path.exists(PID_FILE):
        return
    try:
        with open(PID_FILE, "r") as f:
            old_pid = int(f.read().strip())
        if old_pid == os.getpid():
            return
        os.kill(old_pid, signal.SIGTERM)
        print(f"[Main] Istanza precedente (PID {old_pid}) terminata.")
    except (ValueError, OSError):
        pass  # PID non valido o processo già morto
    finally:
        try:
            os.remove(PID_FILE)
        except OSError:
            pass


def _write_pid():
    """Scrive il PID corrente nel file."""
    with open(PID_FILE, "w") as f:
        f.write(str(os.getpid()))


def _remove_pid():
    """Rimuove il PID file all'uscita."""
    try:
        os.remove(PID_FILE)
    except OSError:
        pass


def _port_free(host: str, port: int) -> bool:
    """Verifica se una porta è disponibile."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        try:
            s.bind((host, port))
            return True
        except OSError:
            return False


def _find_free_pair(host: str, start: int, retries: int):
    """Trova una coppia di porte libere consecutive a partire da start."""
    for offset in range(retries):
        p = start + offset * 2
        if _port_free(host, p) and _port_free(host, p + 1):
            return p, p + 1
    return None, None


async def main():
    """Funzione principale asincrona."""

    # Determina il file scena (da argomento CLI o default)
    scene_file = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_SCENE

    # Assicurati che i path siano relativi alla cartella backend
    backend_dir = os.path.dirname(os.path.abspath(__file__))
    os.chdir(backend_dir)

    if not os.path.exists(scene_file):
        print(f"ERRORE: File scena non trovato: {scene_file}")
        sys.exit(1)

    # ── Termina istanza precedente e registra il PID ──
    _kill_old_instance()
    _write_pid()
    atexit.register(_remove_pid)

    print("=" * 50)
    print("  DRONE & ROVER SIMULATOR")
    print("=" * 50)
    print()

    # ── Trova porte libere ──
    port = PORT
    cam_port = CAMERA_PORT
    if not _port_free(HOST, port) or not _port_free(HOST, cam_port):
        print(f"[Main] Porta {port} o {cam_port} già in uso, cerco porte libere...")
        port, cam_port = _find_free_pair(HOST, PORT, MAX_PORT_RETRIES)
        if port is None:
            print(f"ERRORE: Nessuna coppia di porte libera trovata "
                  f"(provate {PORT}–{PORT + MAX_PORT_RETRIES * 2}).")
            print("       Chiudi le istanze precedenti del simulatore e riprova.")
            sys.exit(1)
        print(f"[Main] Uso porte {port}/{cam_port}")

    # ── 1. Crea e configura la simulazione ──
    sim = Simulation(config_dir="config")
    sim.load_scene(scene_file)

    # ── 2. Avvia il server WebSocket + HTTP ──
    server = WebSocketServer(sim, host=HOST, port=port)
    await server.start()

    # ── 3. Avvia il server camera streaming ──
    cam_server = CameraStreamServer(
        sim, main_port=port, host=HOST, port=cam_port)
    await cam_server.start()

    app_url = f"http://localhost:{port}"
    debug_url = f"{app_url}/?debug=1"

    print()
    print(f"  App principale:    {app_url}")
    print(f"  Modalita debug:    {debug_url}")
    print(f"  Camera streaming:  http://localhost:{cam_port}")
    print(f"  Premi Ctrl+C per terminare")
    print()

    # ── 4. Avvia il loop di simulazione ──
    try:
        await sim.run()
    except KeyboardInterrupt:
        print("\n[Main] Interruzione ricevuta, arresto in corso...")
    finally:
        sim.stop()
        await cam_server.shutdown()
        await server.shutdown()
        print("[Main] Simulatore spento.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
