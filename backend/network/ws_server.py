"""
ws_server.py — Server WebSocket + HTTP per servire il frontend.

Usa aiohttp per gestire:
  1. Connessioni WebSocket su /ws (comunicazione tempo reale con il browser)
  2. File statici del frontend (HTML, JS, CSS)

Tutto in un singolo server su una singola porta.
Lo studente avvia `python main.py` e apre il browser: nient'altro serve.

Architettura della comunicazione:
  - Il client si connette via WebSocket
  - Il server invia scene_init (configurazione completa della scena)
  - Ad ogni tick (~60Hz), il server invia state_update (posizioni veicoli)
  - Il client invia comandi input (tastiera) al server
"""

import json
import asyncio
import os

from aiohttp import web

from core.raw_camera_utils import make_raw_camera_frame, summarize_raw_camera_frame


def _env_flag(name: str) -> bool:
    value = os.environ.get(name, "").strip().lower()
    return value in {"1", "true", "yes", "on"}


@web.middleware
async def _no_cache_middleware(request, handler):
    response = await handler(request)
    if request.path != "/ws" and request.method in {"GET", "HEAD"}:
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
        response.headers["Pragma"] = "no-cache"
        response.headers["Expires"] = "0"
    return response


class WebSocketServer:
    """
    Server che gestisce comunicazione WebSocket e file statici.
    
    Uso:
        server = WebSocketServer(simulation, host="0.0.0.0", port=8080)
        await server.start()
    """

    def __init__(self, simulation, host: str = "0.0.0.0", port: int = 8080):
        self._simulation = simulation
        self._host = host
        self._port = port
        self._raw_debug_enabled = _env_flag("SIM_DEBUG_RAW") or _env_flag("SIM_DEBUG")

        # Set di tutti i client WebSocket connessi
        self._clients: set[web.WebSocketResponse] = set()

        # App aiohttp
        self._app = web.Application(middlewares=[_no_cache_middleware])
        self._runner = None
        self._raw_frame_upload_counts: dict[str, int] = {}

    async def start(self):
        """
        Configura le route e avvia il server HTTP/WebSocket.
        Non blocca — ritorna dopo l'avvio.
        """
        # ── Route ──
        # WebSocket endpoint
        self._app.router.add_get("/ws", self._handle_websocket)
        self._app.router.add_post("/api/raw-camera-frame", self._handle_raw_camera_frame_upload)

        # File statici del frontend
        frontend_dir = self._get_frontend_dir()
        if os.path.isdir(frontend_dir):
            # Route specifica per index.html alla root
            self._app.router.add_get("/", self._handle_index)
            # Tutti gli altri file statici
            self._app.router.add_static("/", path=frontend_dir, name="static")
            print(f"[Server] Frontend servito da: {frontend_dir}")
        else:
            print(f"[Server] ATTENZIONE: cartella frontend non trovata: {frontend_dir}")

        # Registra la funzione di broadcast nella simulazione
        self._simulation.set_broadcast_fn(self._broadcast)

        # ── Avvio server ──
        self._runner = web.AppRunner(self._app)
        await self._runner.setup()
        site = web.TCPSite(self._runner, self._host, self._port)
        await site.start()

        print(f"[Server] In ascolto su http://{self._host}:{self._port}")
        print(f"[Server] WebSocket su ws://{self._host}:{self._port}/ws")

    async def shutdown(self):
        """Spegne il server in modo pulito."""
        # Chiudi tutte le connessioni WebSocket
        for ws in list(self._clients):
            await ws.close()
        self._clients.clear()

        if self._runner:
            await self._runner.cleanup()
        print("[Server] Server spento")

    # ─────────────────────────────────────────────────────────────
    # Handler WebSocket
    # ─────────────────────────────────────────────────────────────

    async def _handle_websocket(self, request):
        """
        Gestisce una connessione WebSocket.
        
        Flusso:
          1. Accetta la connessione
          2. Invia scene_init (stato iniziale completo)
          3. Ascolta messaggi (input utente) in loop
          4. Alla disconnessione, rimuove il client
        """
        ws = web.WebSocketResponse()
        await ws.prepare(request)

        # Registra il nuovo client
        self._clients.add(ws)
        client_addr = request.remote
        print(f"[Server] Client connesso: {client_addr} "
              f"(totale: {len(self._clients)})")

        # Invia la scena iniziale
        init_data = self._simulation.get_scene_init_data()
        await ws.send_json(init_data)

        # Loop di ascolto messaggi dal client
        try:
            async for msg in ws:
                if msg.type == web.WSMsgType.TEXT:
                    try:
                        data = json.loads(msg.data)
                        self._simulation.queue_input(data)
                    except json.JSONDecodeError:
                        print(f"[Server] Messaggio non-JSON ricevuto: {msg.data[:100]}")

                elif msg.type == web.WSMsgType.ERROR:
                    print(f"[Server] Errore WebSocket: {ws.exception()}")

        finally:
            # Client disconnesso
            self._clients.discard(ws)
            print(f"[Server] Client disconnesso: {client_addr} "
                  f"(rimasti: {len(self._clients)})")

        return ws

    # ─────────────────────────────────────────────────────────────
    # Broadcast a tutti i client
    # ─────────────────────────────────────────────────────────────

    async def _broadcast(self, message: dict):
        """
        Invia un messaggio JSON a tutti i client connessi.
        Chiamata dalla simulazione ad ogni tick per inviare state_update.
        
        Client disconnessi vengono rimossi automaticamente.
        """
        if not self._clients:
            return

        # Serializza una volta sola per tutti i client
        payload = json.dumps(message)

        # Invia a tutti; raccogli eventuali errori
        disconnected = set()
        for ws in self._clients:
            try:
                await ws.send_str(payload)
            except (ConnectionResetError, ConnectionError):
                disconnected.add(ws)

        # Rimuovi client disconnessi
        self._clients -= disconnected

    # ─────────────────────────────────────────────────────────────
    # Handler file statici
    # ─────────────────────────────────────────────────────────────

    async def _handle_index(self, request):
        """Serve index.html alla root /"""
        frontend_dir = self._get_frontend_dir()
        index_path = os.path.join(frontend_dir, "index.html")
        if os.path.exists(index_path):
            return web.FileResponse(index_path)
        return web.Response(text="Frontend non trovato", status=404)

    async def _handle_raw_camera_frame_upload(self, request):
        vehicle_id = request.query.get("vehicle_id", "").strip()
        sensor_id = request.query.get("sensor_id", "").strip()
        if not vehicle_id or not sensor_id:
            return web.json_response({"error": "vehicle_id e sensor_id obbligatori"}, status=400)

        try:
            width = max(1, int(request.query.get("width", "0")))
            height = max(1, int(request.query.get("height", "0")))
            channels = max(1, int(request.query.get("channels", "3")))
        except ValueError:
            return web.json_response({"error": "width/height/channels non validi"}, status=400)

        payload = await request.read()
        expected_size = width * height * channels
        if len(payload) != expected_size:
            return web.json_response({
                "error": f"dimensione payload non valida: attesi {expected_size} byte, trovati {len(payload)}",
            }, status=400)

        frame = make_raw_camera_frame(
            width=width,
            height=height,
            image_bytes=payload,
            channels=channels,
            color_space=request.query.get("color_space", "rgb"),
            source=request.query.get("source", "frontend_raw_capture"),
        )
        self._simulation.store_raw_camera_frame(vehicle_id, sensor_id, frame)

        frame_key = f"{vehicle_id}/{sensor_id}"
        upload_count = self._raw_frame_upload_counts.get(frame_key, 0) + 1
        self._raw_frame_upload_counts[frame_key] = upload_count
        if self._raw_debug_enabled:
            stats = summarize_raw_camera_frame(frame)
            if upload_count == 1 or upload_count % 120 == 0:
                print(
                    f"[RawUpload] {frame_key} #{upload_count} "
                    f"{width}x{height} mean={stats['mean']:.2f} min={stats['min']} max={stats['max']} "
                    f"nonzero={stats['nonzero_ratio']:.3f}"
                )
            elif stats["max"] == 0 or stats["mean"] < 0.5:
                print(
                    f"[RawUpload] WARNING dark frame {frame_key} "
                    f"mean={stats['mean']:.2f} max={stats['max']} nonzero={stats['nonzero_ratio']:.3f}"
                )
        return web.json_response({"ok": True})

    def _get_frontend_dir(self) -> str:
        """
        Calcola il percorso della cartella frontend.
        Relativo alla cartella del backend (../frontend).
        """
        backend_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        return os.path.join(backend_dir, "..", "frontend")
