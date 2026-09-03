"""
camera_stream_server.py — Server dedicato per streaming telecamere.

Porta secondaria che espone:
  - GET /                         — indice con tutte le telecamere disponibili
  - GET /view/<vehicle>/<camera>  — pagina browser con rendering 3D dalla camera
  - GET /api/cameras              — elenco JSON di tutte le telecamere
  - GET /api/<vehicle>/<camera>   — stato JSON della camera (posizione, rotazione, fov)

La pagina di rendering si connette al WebSocket principale (porta SIM_PORT)
per ricevere i dati della scena e lo stato dei veicoli.

L'API REST è pensata per l'accesso programmatico da script AI / computer vision.
"""

import json
import os
import base64
from aiohttp import web

from core.raw_camera_utils import build_resized_raw_camera_frame, summarize_raw_camera_image


def _env_flag(name: str) -> bool:
    value = os.environ.get(name, "").strip().lower()
    return value in {"1", "true", "yes", "on"}


class CameraStreamServer:
    """
    Server HTTP per camera streaming e API REST.

    Uso:
        stream = CameraStreamServer(simulation, main_port=8080, port=8081)
        await stream.start()
    """

    def __init__(self, simulation, main_port: int = 8080,
                 host: str = "0.0.0.0", port: int = 8081):
        self._simulation = simulation
        self._main_port = main_port
        self._host = host
        self._port = port
        self._raw_debug_enabled = _env_flag("SIM_DEBUG_RAW") or _env_flag("SIM_DEBUG")
        self._app = web.Application()
        self._runner = None
        self._pixel_request_counts: dict[str, int] = {}

    async def start(self):
        frontend_dir = self._get_frontend_dir()
        self._app.router.add_get("/", self._handle_index)
        self._app.router.add_get("/api/cameras", self._handle_api_cameras)
        self._app.router.add_get("/api/{vehicle_id}/{camera_id}",
                                 self._handle_api_camera)
        self._app.router.add_get("/api/{vehicle_id}/{camera_id}/pixels",
                                 self._handle_api_camera_pixels)
        self._app.router.add_get("/view/{vehicle_id}/{camera_id}",
                                 self._handle_viewer)
        if os.path.isdir(frontend_dir):
            self._app.router.add_static("/frontend/", path=frontend_dir, name="frontend_static")

        self._runner = web.AppRunner(self._app)
        await self._runner.setup()
        site = web.TCPSite(self._runner, self._host, self._port)
        await site.start()

        print(f"[CamStream] Camera streaming su http://{self._host}:{self._port}")
        print(f"[CamStream] API REST su http://{self._host}:{self._port}/api/cameras")

    async def shutdown(self):
        if self._runner:
            await self._runner.cleanup()

    def _get_frontend_dir(self) -> str:
        backend_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        return os.path.join(backend_dir, "..", "frontend")

    def _get_shared_fpv_camera_utils_path(self) -> str:
        return os.path.join(self._get_frontend_dir(), "src", "fpv_camera_utils.js")

    # ── Helpers ──

    def _get_all_cameras(self) -> list:
        """Lista di tutte le coppie (vehicle_id, camera_id, camera_name)."""
        result = []
        for veh_id, vehicle in self._simulation.scene.vehicles.items():
            for cam_id in vehicle.get_camera_sensor_ids():
                frame = vehicle.get_camera_sensor_frame(cam_id)
                if frame is None:
                    continue
                result.append({
                    "vehicle_id": veh_id,
                    "camera_id": cam_id,
                    "camera_name": frame.get("name", cam_id),
                    "fov": frame.get("fov", frame.get("world_state", {}).get("fov", 90)),
                    "view_url": f"/view/{veh_id}/{cam_id}",
                    "api_url": f"/api/{veh_id}/{cam_id}",
                    "pixels_url": f"/api/{veh_id}/{cam_id}/pixels?width=128&height=72",
                })
        return result

    def _get_camera_state(self, vehicle_id: str, camera_id: str):
        """Stato corrente di una specifica camera."""
        vehicle = self._simulation.scene.vehicles.get(vehicle_id)
        if not vehicle:
            return None
        frame = vehicle.get_camera_sensor_frame(camera_id)
        if frame is None:
            return None
        state = dict(frame.get("world_state") or {})
        state["vehicle_id"] = vehicle_id
        state["camera_id"] = camera_id
        state["camera_name"] = frame.get("name", camera_id)
        state["vehicle_position"] = vehicle.position.tolist()
        state["vehicle_rotation"] = vehicle.rotation.tolist()
        state["sensor_source"] = frame
        return state

    # ── Handlers ──

    async def _handle_index(self, request):
        cameras = self._get_all_cameras()
        html = ["<!DOCTYPE html><html><head><meta charset='utf-8'>",
                "<title>Camera Streams</title>",
                "<style>body{font-family:sans-serif;margin:2em;background:#1a1a2e;color:#eee}",
                "a{color:#4fc3f7;text-decoration:none}a:hover{text-decoration:underline}",
                "table{border-collapse:collapse;margin-top:1em}td,th{padding:8px 16px;",
                "border:1px solid #333;text-align:left}th{background:#222}</style></head>",
                "<body><h1>Camera Streams</h1>",
                f"<p>Porta principale: {self._main_port} | ",
                f"Porta streaming: {self._port}</p>",
                "<table><tr><th>Veicolo</th><th>Camera</th><th>FOV</th>",
                "<th>Browser</th><th>State API</th><th>Raw Pixels</th></tr>"]
        for c in cameras:
            html.append(
                f"<tr><td>{c['vehicle_id']}</td><td>{c['camera_name']}</td>"
                f"<td>{c['fov']}°</td>"
                f"<td><a href='{c['view_url']}' target='_blank'>Apri vista</a></td>"
                f"<td><a href='{c['api_url']}'>JSON</a></td>"
                f"<td><a href='{c['pixels_url']}'>RGB raw</a></td></tr>")
        html.append("</table>")
        html.append("<h2>Accesso programmatico</h2>")
        html.append("<pre>")
        html.append(f"# Elenco telecamere\n")
        html.append(f"GET http://localhost:{self._port}/api/cameras\n\n")
        html.append(f"# Stato singola camera (posizione, rotazione, fov)\n")
        html.append(f"GET http://localhost:{self._port}/api/&lt;vehicle_id&gt;/&lt;camera_id&gt;\n\n")
        html.append(f"# Pixel stream raw low-res per scripting/HUD (endpoint pubblico)\n")
        html.append(f"GET http://localhost:{self._port}/api/&lt;vehicle_id&gt;/&lt;camera_id&gt;/pixels?width=128&height=72\n\n")
        html.append(f"# Nota: non esiste un endpoint generico /api/stream; il raw stream e sempre per-camera.\n\n")
        html.append(f"# Il frontend pubblica i frame raw al server principale via endpoint interno:\n")
        html.append(f"POST http://localhost:{self._main_port}/api/raw-camera-frame?vehicle_id=&lt;id&gt;&sensor_id=&lt;camera&gt;&width=160&height=120&channels=3\n\n")
        html.append(f"# Esempio Python:\n")
        html.append(f"import requests, json\n")
        html.append(f"r = requests.get('http://localhost:{self._port}/api/cameras')\n")
        html.append(f"cameras = r.json()\n")
        html.append(f"pixels = requests.get('http://localhost:{self._port}/api/drone_1/front_cam/pixels?width=128&height=72').json()\n")
        html.append("</pre></body></html>")
        return web.Response(text="".join(html), content_type="text/html")

    async def _handle_api_cameras(self, request):
        cameras = self._get_all_cameras()
        return web.json_response(cameras)

    async def _handle_api_camera(self, request):
        vehicle_id = request.match_info["vehicle_id"]
        camera_id = request.match_info["camera_id"]
        state = self._get_camera_state(vehicle_id, camera_id)
        if state is None:
            return web.json_response(
                {"error": f"Camera {vehicle_id}/{camera_id} non trovata"},
                status=404)
        return web.json_response(state)

    async def _handle_api_camera_pixels(self, request):
        vehicle_id = request.match_info["vehicle_id"]
        camera_id = request.match_info["camera_id"]
        vehicle = self._simulation.scene.vehicles.get(vehicle_id)
        if not vehicle:
            return web.json_response(
                {"error": f"Veicolo {vehicle_id} non trovato"},
                status=404)

        try:
            width = max(32, min(320, int(request.query.get("width", "96"))))
            height = max(24, min(240, int(request.query.get("height", "72"))))
        except ValueError:
            return web.json_response({"error": "width/height non validi"}, status=400)

        frame = self._simulation.get_raw_camera_frame(vehicle_id, camera_id)
        if frame is None:
            if self._raw_debug_enabled:
                print(f"[CamStream] Raw frame non disponibile per {vehicle_id}/{camera_id}")
            return web.json_response(
                {"error": f"Raw camera frame {vehicle_id}/{camera_id} non disponibile"},
                status=404)

        frame = build_resized_raw_camera_frame(frame, width=width, height=height)
        payload = _serialize_raw_frame_payload(frame)
        if payload is None:
            return web.json_response({"error": "Frame immagine non disponibile"}, status=500)

        frame_key = f"{vehicle_id}/{camera_id}"
        request_count = self._pixel_request_counts.get(frame_key, 0) + 1
        self._pixel_request_counts[frame_key] = request_count
        if self._raw_debug_enabled:
            stats = summarize_raw_camera_image(frame["image"])
            if request_count == 1 or request_count % 60 == 0:
                print(
                    f"[CamStream] Serve {frame_key} #{request_count} "
                    f"{width}x{height} mean={stats['mean']:.2f} min={stats['min']} max={stats['max']} "
                    f"nonzero={stats['nonzero_ratio']:.3f}"
                )
            elif stats["max"] == 0 or stats["mean"] < 0.5:
                print(
                    f"[CamStream] WARNING dark preview {frame_key} "
                    f"mean={stats['mean']:.2f} max={stats['max']} nonzero={stats['nonzero_ratio']:.3f}"
                )
        return web.json_response(payload)

    async def _handle_viewer(self, request):
        vehicle_id = request.match_info["vehicle_id"]
        camera_id = request.match_info["camera_id"]

        # Verifica che la camera esista
        state = self._get_camera_state(vehicle_id, camera_id)
        if state is None:
            return web.Response(
                text=f"Camera {vehicle_id}/{camera_id} non trovata", status=404)

        html = _build_viewer_html(
            vehicle_id, camera_id,
            self._main_port, self._port,
            state.get("fov", 90),
            state.get("camera_name", camera_id),
        )
        return web.Response(text=html, content_type="text/html")


def _build_viewer_html(vehicle_id: str, camera_id: str,
                       main_port: int, stream_port: int,
                       fov: float, camera_name: str) -> str:
    """Genera la pagina HTML standalone per il viewer della camera."""
    return f"""<!DOCTYPE html>
<html lang="it">
<head>
<meta charset="utf-8">
<title>{camera_name} — {vehicle_id}</title>
<style>
  * {{ margin: 0; padding: 0; }}
  body {{ overflow: hidden; background: #000; }}
    #viewport {{ display: block; width: 100vw; height: 100vh; }}
    #overlay-viewport {{
        position: fixed;
        inset: 0;
        z-index: 9;
        pointer-events: none;
    }}
  #overlay {{
        position: fixed;
        top: 8px;
        left: 8px;
        z-index: 10;
        display: flex;
        flex-direction: column;
        gap: 8px;
        max-width: min(360px, 46vw);
        color: #dff7eb;
        font: 12px monospace;
  }}
    .camera-overlay-layer {{
        pointer-events: none;
    }}
    .camera-overlay-status {{
        color: #8af0ae;
        background: rgba(0, 0, 0, 0.62);
        padding: 4px 8px;
        border-radius: 4px;
        border: 1px solid rgba(138, 240, 174, 0.25);
    }}
    .camera-overlay-status.disconnected {{
        color: #ff7b7b;
        border-color: rgba(255, 123, 123, 0.25);
    }}
    .camera-overlay-panel {{
        background: rgba(8, 12, 18, 0.72);
        border: 1px solid rgba(162, 210, 255, 0.22);
        border-radius: 8px;
        padding: 10px 12px;
        backdrop-filter: blur(6px);
        box-shadow: 0 8px 28px rgba(0, 0, 0, 0.22);
    }}
    .camera-overlay-panel.hidden {{
        display: none;
    }}
    .camera-overlay-title {{
        font-size: 13px;
        color: #f3fbff;
        margin-bottom: 2px;
    }}
    .camera-overlay-subtitle {{
        color: #8db6c9;
        margin-bottom: 10px;
    }}
    .camera-overlay-section + .camera-overlay-section {{
        margin-top: 10px;
    }}
    .camera-overlay-section-title {{
        color: #b7d7ff;
        margin-bottom: 4px;
    }}
    .camera-overlay-values {{
        line-height: 1.45;
        color: #eef9ff;
    }}
    .camera-overlay-list {{
        list-style: none;
        display: flex;
        flex-direction: column;
        gap: 3px;
    }}
    .camera-overlay-camera {{
        color: #d7ecf7;
    }}
    .camera-overlay-camera.active {{
        color: #ffd98c;
    }}
    .camera-cv-bbox {{
        position: absolute;
        border: 2px solid #ffb703;
        box-shadow: 0 0 0 1px rgba(0, 0, 0, 0.4), 0 0 18px rgba(255, 183, 3, 0.28);
        background: rgba(255, 183, 3, 0.08);
        border-radius: 4px;
    }}
    .camera-cv-bbox.hidden {{
        display: none;
    }}
    .camera-cv-bbox-label {{
        position: absolute;
        top: -22px;
        left: -2px;
        padding: 2px 6px;
        border-radius: 4px 4px 0 0;
        color: #0f1720;
        font: 11px monospace;
        white-space: nowrap;
        box-shadow: 0 4px 10px rgba(0, 0, 0, 0.22);
    }}
    .camera-pixel-preview {{
        width: min(224px, 100%);
        max-width: 100%;
        height: auto;
        display: block;
        margin-bottom: 8px;
        border: 1px solid rgba(255, 255, 255, 0.16);
        border-radius: 6px;
        background: #05080d;
        image-rendering: pixelated;
        box-shadow: inset 0 0 0 1px rgba(0, 0, 0, 0.35);
    }}
</style>
</head>
<body>
<div id="overlay-viewport"></div>
<div id="overlay"></div>
<canvas id="viewport"></canvas>

<script type="importmap">
{{
  "imports": {{
    "three": "https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
    "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"
  }}
}}
</script>
<script type="module">
import {{ startCameraStreamViewer }} from '/frontend/src/camera_stream_viewer.js';

startCameraStreamViewer({{
  vehicleId: "{vehicle_id}",
  cameraId: "{camera_id}",
  wsPort: {main_port},
    streamPort: {stream_port},
  overlayId: 'overlay',
    overlayViewportId: 'overlay-viewport',
  canvasId: 'viewport',
}});
</script>
</body>
</html>"""


def _serialize_raw_frame_payload(frame: dict) -> dict | None:
    image = frame.get("image")
    if image is None:
        return None

    payload = {
        key: value
        for key, value in frame.items()
        if key not in {"image", "image_bytes"}
    }
    payload["image_base64"] = base64.b64encode(image.tobytes()).decode("ascii")
    return payload
