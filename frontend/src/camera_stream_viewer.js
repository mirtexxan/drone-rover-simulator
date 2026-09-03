import { Renderer } from './renderer.js';
import { SceneBuilder } from './scene_builder.js';
import { CameraController } from './camera_controller.js';
import { CameraOverlayComposer } from './camera_overlay_composer.js';
import { VehicleBboxOverlay } from './vehicle_bbox_overlay.js';

export function startCameraStreamViewer({ vehicleId, cameraId, wsPort, streamPort = null, overlayId = 'overlay', overlayViewportId = 'overlay-viewport', canvasId = 'viewport' }) {
    const canvas = document.getElementById(canvasId);
    const overlay = document.getElementById(overlayId);
    const overlayViewport = document.getElementById(overlayViewportId);

    const renderer = new Renderer(canvas);
    const sceneBuilder = new SceneBuilder(renderer.scene, { showDebugVectors: false });
    const cameraController = new CameraController(renderer.camera, canvas);
    cameraController.setMode('fpv');
    const overlayComposer = new CameraOverlayComposer(overlay);
    const bboxOverlay = new VehicleBboxOverlay(overlayViewport);

    let currentSceneData = null;
    let currentVehicleState = null;
    let connected = false;
    let lastTime = performance.now();
    let ws = null;
    let vehicleDetections = [];
    let pixelPreview = null;
    let pixelPreviewCanvas = null;
    let pixelPreviewContext = null;
    let pixelPreviewFetchInFlight = false;
    let lastPixelPreviewAt = 0;

    overlayComposer.registerLayer('status', (context, element) => {
        element.className = 'camera-overlay-layer camera-overlay-status';
        element.classList.toggle('disconnected', !context.connected);
        element.textContent = context.connected
            ? `${context.cameraId} - ${context.vehicleId} | Connesso`
            : `${context.cameraId} - ${context.vehicleId} | Disconnesso`;
    });

    overlayComposer.registerLayer('sensor-hud', (context, element) => {
        const vehicleConfig = context.currentSceneData?.vehicles?.find((vehicle) => vehicle.id === context.vehicleId)?.config;
        const manifest = vehicleConfig?.sensors;
        const snapshot = context.currentVehicleState?.sensor_snapshot || {};

        if (!manifest) {
            element.className = 'camera-overlay-layer camera-overlay-panel hidden';
            element.innerHTML = '';
            return;
        }

        const scalarLines = [];
        const scalarManifest = manifest.scalars || {};
        if (scalarManifest.position && Array.isArray(snapshot.position)) {
            const p = snapshot.position;
            scalarLines.push(`Pos ${p[0].toFixed(2)} ${p[1].toFixed(2)} ${p[2].toFixed(2)}`);
        }
        if (scalarManifest.velocity && Array.isArray(snapshot.velocity)) {
            const v = snapshot.velocity;
            scalarLines.push(`Vel ${v[0].toFixed(2)} ${v[1].toFixed(2)} ${v[2].toFixed(2)}`);
        }
        if (scalarManifest.altimeter && typeof snapshot.altimeter === 'number') {
            scalarLines.push(`Alt ${snapshot.altimeter.toFixed(2)} m`);
        }
        if (scalarManifest.speedometer && typeof snapshot.speedometer === 'number') {
            scalarLines.push(`Speed ${snapshot.speedometer.toFixed(2)} m/s`);
        }
        if (scalarManifest.heading && typeof snapshot.heading === 'number') {
            scalarLines.push(`Heading ${snapshot.heading.toFixed(1)} deg`);
        }
        if (scalarManifest.orientation && Array.isArray(snapshot.orientation)) {
            const o = snapshot.orientation;
            scalarLines.push(`Att ${o[0].toFixed(1)} ${o[1].toFixed(1)} ${o[2].toFixed(1)}`);
        }

        const cameraSources = (manifest.camera_sources || [])
            .map((source) => {
                const active = source.id === context.cameraId ? 'active' : '';
                return `<li class="camera-overlay-camera ${active}">${source.id} (${source.source})</li>`;
            })
            .join('');

        const proximitySources = (manifest.proximity_sensors || [])
            .map((source) => {
                const reading = snapshot.proximity?.[source.id];
                if (!reading) {
                    return `<li class="camera-overlay-camera">${source.id}: n/d</li>`;
                }
                const status = reading.hit ? `${reading.distance.toFixed(2)} m -> ${reading.target_entity_id || 'hit'}` : `${reading.max_distance.toFixed(2)} m clear`;
                return `<li class="camera-overlay-camera">${source.id}: ${status}</li>`;
            })
            .join('');

        element.className = 'camera-overlay-layer camera-overlay-panel';
        element.innerHTML = `
            <div class="camera-overlay-title">Device Sensors</div>
            <div class="camera-overlay-subtitle">${context.vehicleId} / ${context.cameraId}</div>
            <div class="camera-overlay-section">
                <div class="camera-overlay-section-title">Scalari</div>
                <div class="camera-overlay-values">${scalarLines.join('<br>') || 'Nessun sensore scalare attivo'}</div>
            </div>
            <div class="camera-overlay-section">
                <div class="camera-overlay-section-title">Video Sources</div>
                <ul class="camera-overlay-list">${cameraSources || '<li class="camera-overlay-camera">Nessuna camera</li>'}</ul>
            </div>
            <div class="camera-overlay-section">
                <div class="camera-overlay-section-title">Proximity</div>
                <ul class="camera-overlay-list">${proximitySources || '<li class="camera-overlay-camera">Nessun proximity sensor</li>'}</ul>
            </div>
        `;
    });

    overlayComposer.registerLayer('pixel-preview', (context, element) => {
        const previewLabel = context.pixelPreview
            ? `${context.pixelPreview.width}x${context.pixelPreview.height} RGB (${(context.pixelPreview.width / context.pixelPreview.height).toFixed(2)}:1)`
            : 'Preview non disponibile';
        element.className = 'camera-overlay-layer camera-overlay-panel';
        element.innerHTML = `
            <div class="camera-overlay-title">Raw Pixel Stream</div>
            <div class="camera-overlay-subtitle">Miniatura raw della vista reale, con rapporto originale del frame e senza overlay o ground truth baked-in</div>
            <canvas class="camera-pixel-preview" width="128" height="72"></canvas>
            <div class="camera-overlay-values">${previewLabel}</div>
        `;

        pixelPreviewCanvas = element.querySelector('.camera-pixel-preview');
        pixelPreviewContext = pixelPreviewCanvas?.getContext('2d') || null;
        drawPixelPreview();
    });

    function renderOverlays() {
        overlayComposer.render({
            vehicleId,
            cameraId,
            connected,
            currentSceneData,
            currentVehicleState,
            vehicleDetections,
            pixelPreview,
        });
        bboxOverlay.render(vehicleDetections);
    }

    function decodeBase64(base64Text) {
        const binary = window.atob(base64Text);
        const bytes = new Uint8ClampedArray(binary.length);
        for (let index = 0; index < binary.length; index += 1) {
            bytes[index] = binary.charCodeAt(index);
        }
        return bytes;
    }

    function drawPixelPreview() {
        if (!pixelPreviewCanvas || !pixelPreviewContext || !pixelPreview?.imageBase64) {
            return;
        }

        const width = Number(pixelPreview.width) || 96;
        const height = Number(pixelPreview.height) || 72;
        if (pixelPreviewCanvas.width !== width) {
            pixelPreviewCanvas.width = width;
        }
        if (pixelPreviewCanvas.height !== height) {
            pixelPreviewCanvas.height = height;
        }
        pixelPreviewCanvas.style.aspectRatio = `${width} / ${height}`;
        pixelPreviewCanvas.style.height = 'auto';

        const rgb = decodeBase64(pixelPreview.imageBase64);
        const rgba = new Uint8ClampedArray(width * height * 4);
        for (let source = 0, target = 0; source < rgb.length; source += 3, target += 4) {
            rgba[target] = rgb[source];
            rgba[target + 1] = rgb[source + 1];
            rgba[target + 2] = rgb[source + 2];
            rgba[target + 3] = 255;
        }
        pixelPreviewContext.putImageData(new ImageData(rgba, width, height), 0, 0);
    }

    async function syncPixelPreview(now = performance.now()) {
        if (!streamPort || pixelPreviewFetchInFlight || now - lastPixelPreviewAt < 350) {
            return;
        }

        pixelPreviewFetchInFlight = true;
        lastPixelPreviewAt = now;
        try {
            const response = await fetch(`http://${window.location.hostname}:${streamPort}/api/${vehicleId}/${cameraId}/pixels?width=128&height=72`, {
                cache: 'no-store',
            });
            if (!response.ok) {
                return;
            }
            const payload = await response.json();
            pixelPreview = {
                width: payload.width,
                height: payload.height,
                imageBase64: payload.image_base64,
            };
            drawPixelPreview();
            renderOverlays();
        } catch (error) {
            // Ignore intermittent preview fetch failures; WS rendering remains primary.
        } finally {
            pixelPreviewFetchInFlight = false;
        }
    }

    function syncPublishedCameraOverlay() {
        const overlayState = currentVehicleState?.camera_overlays?.[cameraId];
        vehicleDetections = overlayState?.detections || [];
    }

    function syncCameraVisibility() {
        if (!currentSceneData?.vehicles) {
            return;
        }
        for (const vehicle of currentSceneData.vehicles) {
            sceneBuilder.setVehicleVisibility(vehicle.id, true);
        }
        sceneBuilder.setVehicleVisibility(vehicleId, false);
    }

    function applySelectedVehicleCameraConfig() {
        const vehicleConfig = sceneBuilder.getVehicleConfig(vehicleId);
        cameraController.setFPVCameraConfigs(vehicleConfig?.cameras || []);
        cameraController.selectFPVCamera(cameraId);
        syncCameraVisibility();
    }

    function applySceneLighting(data) {
        if (data.ambient_light) {
            renderer.setAmbientLight(
                data.ambient_light.color,
                data.ambient_light.intensity
            );
        }
        if (data.directional_light) {
            renderer.setDirectionalLight(
                data.directional_light.color,
                data.directional_light.intensity,
                data.directional_light.position
            );
        }
    }

    function handleSceneInit(data) {
        currentSceneData = structuredClone(data);
        sceneBuilder.buildScene(data);
        cameraController.setObstacleObjects(sceneBuilder.getObstacleObjects());
        applySceneLighting(data);
        applySelectedVehicleCameraConfig();

        const transform = sceneBuilder.getVehicleTransform(vehicleId);
        if (transform) {
            cameraController.updateMeshTransform(transform.position, transform.quaternion);
        }
        renderOverlays();
    }

    function handleSceneVehicleAdded(data) {
        const vehicle = data?.vehicle;
        if (!vehicle) {
            return;
        }
        sceneBuilder.addVehicle(vehicle);
        currentSceneData = currentSceneData || { vehicles: [] };
        currentSceneData.vehicles = currentSceneData.vehicles || [];
        currentSceneData.vehicles.push(vehicle);
        if (vehicle.id === vehicleId) {
            applySelectedVehicleCameraConfig();
        }
        syncCameraVisibility();
        renderOverlays();
    }

    function handleSceneVehicleRemoved(data) {
        const removedVehicleId = data?.vehicle_id;
        if (!removedVehicleId) {
            return;
        }
        sceneBuilder.removeObject(removedVehicleId);
        if (currentSceneData?.vehicles) {
            currentSceneData.vehicles = currentSceneData.vehicles.filter((vehicle) => vehicle.id !== removedVehicleId);
        }
        if (removedVehicleId === vehicleId) {
            currentVehicleState = null;
        }
        renderOverlays();
    }

    function connectWS() {
        const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
        const url = `${protocol}//${window.location.hostname}:${wsPort}/ws`;
        ws = new WebSocket(url);

        ws.onopen = () => {
            connected = true;
            renderOverlays();
        };

        ws.onclose = () => {
            connected = false;
            renderOverlays();
            setTimeout(connectWS, 2000);
        };

        ws.onerror = () => {
            connected = false;
            renderOverlays();
        };

        ws.onmessage = (evt) => {
            const msg = JSON.parse(evt.data);
            switch (msg.type) {
                case 'scene_init':
                    handleSceneInit(msg.data);
                    break;
                case 'state_update':
                    sceneBuilder.updateVehicles(msg.data?.vehicles || {});
                    sceneBuilder.updateDynamicEntities(msg.data?.aruco_markers || {});
                    currentVehicleState = msg.data?.vehicles?.[vehicleId] || currentVehicleState;
                    syncPublishedCameraOverlay();
                    renderOverlays();
                    break;
                case 'scene_vehicle_added':
                    handleSceneVehicleAdded(msg.data);
                    break;
                case 'scene_vehicle_removed':
                    handleSceneVehicleRemoved(msg.data);
                    break;
                default:
                    break;
            }
        };
    }

    function loop(now) {
        requestAnimationFrame(loop);

        const dt = Math.min((now - lastTime) / 1000, 0.05);
        lastTime = now;

        sceneBuilder.interpolate(dt);

        const transform = sceneBuilder.getVehicleTransform(vehicleId);
        if (transform) {
            cameraController.updateMeshTransform(transform.position, transform.quaternion);
        }
        cameraController.update(dt);
        renderer.render();
        bboxOverlay.render(vehicleDetections);
        void syncPixelPreview(now);
    }

    connectWS();
    renderOverlays();
    requestAnimationFrame(loop);
}