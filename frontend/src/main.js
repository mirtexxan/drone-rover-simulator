/**
 * main.js — Entry point del frontend.
 * 
 * Inizializza tutti i componenti e li collega tra loro:
 *   1. Renderer (Three.js)
 *   2. WebSocket client (comunicazione col backend)
 *   3. Scene builder (costruisce oggetti 3D dallo stato)
 *   4. Camera controller (gestisce telecamere)
 *   5. Input handler (tastiera/mouse)
 *   6. HUD (overlay informativo)
 * 
 * Il loop di rendering gira a requestAnimationFrame (~60fps).
 * Gli aggiornamenti di stato arrivano via WebSocket dal backend Python.
 */

import { Renderer } from './renderer.js';
import { SceneBuilder } from './scene_builder.js';
import { CameraController } from './camera_controller.js';
import { InputHandler } from './input_handler.js';
import { WebSocketClient } from './ws_client.js';
import { HUD } from './ui/hud.js';
import { ScenePanel } from './ui/scene_panel.js';
import { LocalVehiclePredictor } from './local_vehicle_predictor.js';
import { RawCameraStreamClient } from './raw_camera_stream_client.js';
import { VehicleBboxOverlay } from './vehicle_bbox_overlay.js';
import { APP_VERSION } from './app_version.js';

class App {
    constructor() {
        this.debugMode = this._isDebugMode();
        this.profilingEnabled = this.debugMode;

        // ── Canvas dove Three.js disegna ──
        this.canvas = document.getElementById('viewport');

        // ── Renderer Three.js (setup scene, luci, camera) ──
        this.renderer = new Renderer(this.canvas);

        // ── Scene builder: converte lo stato del backend in oggetti 3D ──
        this.sceneBuilder = new SceneBuilder(this.renderer.scene);

        // ── Camera controller: gestisce follow, FPV ──
        this.cameraController = new CameraController(
            this.renderer.camera,
            this.canvas
        );

        // ── HUD overlay ──
        this.hud = new HUD();
        this.scenePanel = new ScenePanel({ debugMode: this.debugMode });

        // ── Input handler: cattura tastiera e la invia al backend ──
        this.inputHandler = new InputHandler();

        // ── WebSocket client ──
        this.ws = new WebSocketClient();

        // Prediction locale per il mezzo controllato.
        this.predictor = new LocalVehiclePredictor();
        this.rawCameraStreamClient = new RawCameraStreamClient({
            renderer: this.renderer,
            sceneBuilder: this.sceneBuilder,
        });
        this.fpvOverlay = new VehicleBboxOverlay(document.getElementById('fpv-overlay-viewport'));
        this._selectedVehicleState = null;

        // Veicolo attualmente selezionato
        this.selectedVehicleId = null;
        this.vehicleIds = [];
        this.currentSceneFile = null;
        this.currentSceneData = null;
        this._perfReportIntervalMs = 2000;
        this._nextPerfReportAt = 0;
        this._perfLoop = this._createLoopPerfState();
        this._stateUpdateCount = 0;

        // ── Collega gli eventi ──
        this._setupEvents();

        // ── Avvia ──
        this.hud.setVersion(APP_VERSION);
        this.hud.setCameraMode(this.cameraController.getMode());
        this.ws.connect();
        this._startRenderLoop();
    }

    /**
     * Configura i callback per gli eventi del sistema.
     */
    _setupEvents() {
        // ── WebSocket: scena inizializzata ──
        this.ws.onSceneInit = (data) => {
            console.log('[App] Scena ricevuta dal server:', data);
            const previousSelectedVehicleId = this.selectedVehicleId;
            const preserveCamera = data.scene_file === this.currentSceneFile &&
                previousSelectedVehicleId !== null;
            this.currentSceneData = structuredClone(data);

            this.sceneBuilder.buildScene(data);
            this.rawCameraStreamClient.syncSceneData(data);
            this.predictor.registerScene(data.vehicles || [], data.obstacles || []);
            this.cameraController.setObstacleObjects(this.sceneBuilder.getObstacleObjects());
            this.scenePanel.updateSceneData(data);
            this.currentSceneFile = data.scene_file || null;

            // Estrai gli ID dei veicoli
            this.vehicleIds = (data.vehicles || []).map(v => v.id);
            if (!this.vehicleIds.includes(this.selectedVehicleId)) {
                this.selectedVehicleId = this.vehicleIds[0] || null;
            }

            if (!preserveCamera || this.selectedVehicleId !== previousSelectedVehicleId) {
                this.predictor.setSelectedVehicle(this.selectedVehicleId);
            }
            if (this.selectedVehicleId) {
                this.ws.send({
                    type: 'select_vehicle',
                    data: { vehicle_id: this.selectedVehicleId }
                });
            }
            if (preserveCamera && this.selectedVehicleId === previousSelectedVehicleId) {
                const preservedTransform = this.sceneBuilder.getVehicleTransform(this.selectedVehicleId);
                if (preservedTransform) {
                    this.cameraController.updateMeshTransform(
                        preservedTransform.position,
                        preservedTransform.quaternion
                    );
                }
            } else {
                this.cameraController.clearMountedCameraState();
                if (this.selectedVehicleId) {
                    const initialTransform = this.sceneBuilder.getVehicleTransform(this.selectedVehicleId);
                    if (initialTransform) {
                        this.cameraController.updateMeshTransform(
                            initialTransform.position,
                            initialTransform.quaternion
                        );
                    }
                }
            }
            this._applySelectedVehicleCameraConfig();
            this._syncCameraVisibility();
            this.hud.setCameraMode(this._getCameraLabel());
            this.hud.updateVehicleInfo(this.selectedVehicleId || '-', {
                position: [0, 0, 0],
                ...(this._getVehicleSceneEntry(this.selectedVehicleId) || {}),
            });
            this.hud.updateVisionStatus(this._buildVisionHudState());
            this._selectedVehicleState = null;
            this._renderSelectedCameraOverlay();

            // Configura luci dalla scena
            if (data.ambient_light) {
                this.renderer.setAmbientLight(
                    data.ambient_light.color,
                    data.ambient_light.intensity
                );
            }
            if (data.directional_light) {
                this.renderer.setDirectionalLight(
                    data.directional_light.color,
                    data.directional_light.intensity,
                    data.directional_light.position
                );
            }
        };

        // ── WebSocket: aggiornamento stato ──
        this.ws.onStateUpdate = (data) => {
            this._stateUpdateCount += 1;
            this.sceneBuilder.updateVehicles(data.vehicles || {});
            this.sceneBuilder.updateDynamicEntities(data.aruco_markers || {});

            // Aggiorna HUD e prediction del mezzo selezionato
            if (this.selectedVehicleId && data.vehicles) {
                const vehicleState = data.vehicles[this.selectedVehicleId];
                if (vehicleState) {
                    this._selectedVehicleState = vehicleState;
                    this.predictor.observeServerState(this.selectedVehicleId, vehicleState);
                    this._applyVehicleScriptState(
                        this.selectedVehicleId,
                        vehicleState.has_script,
                        vehicleState.script_enabled,
                        false,
                    );
                    this.hud.updateVehicleInfo(
                        this.selectedVehicleId,
                        vehicleState
                    );
                    this.hud.updateVisionStatus(this._buildVisionHudState());
                } else {
                    this._selectedVehicleState = null;
                    this.hud.updateVisionStatus(this._buildVisionHudState());
                }
                this._renderSelectedCameraOverlay();
            }
        };

        // ── WebSocket: connessione/disconnessione ──
        this.ws.onConnect = () => {
            this.hud.setConnectionStatus(true);
            this.scenePanel.setDebugStatus('Connesso. Le note vengono salvate solo se il timing e attivo.', '');
        };
        this.ws.onDisconnect = () => {
            this.hud.setConnectionStatus(false);
            this.scenePanel.setDebugStatus('Disconnesso dal backend.', 'error');
        };

        this.ws.onCollision = (data) => {
            const message = data?.message || 'Collisione rilevata. Attento!';
            this.hud.showEventMessage(message, 'warning');
        };

        this.ws.onSceneVehicleAdded = (data) => {
            const vehicle = data.vehicle;
            if (!vehicle) {
                return;
            }
            this.sceneBuilder.addVehicle(vehicle);
            this.predictor.registerVehicle(vehicle);
            this.vehicleIds.push(vehicle.id);
            if (this.currentSceneData) {
                this.currentSceneData.vehicles = this.currentSceneData.vehicles || [];
                this.currentSceneData.vehicles.push(vehicle);
                this.scenePanel.updateSceneData(this.currentSceneData);
                this.rawCameraStreamClient.syncSceneData(this.currentSceneData);
            }
            if (!this.selectedVehicleId) {
                this.selectedVehicleId = vehicle.id;
                this.predictor.setSelectedVehicle(this.selectedVehicleId);
                this._applySelectedVehicleCameraConfig();
                this.ws.send({
                    type: 'select_vehicle',
                    data: { vehicle_id: this.selectedVehicleId }
                });
                this.hud.setCameraMode(this._getCameraLabel());
            }
        };

        this.ws.onSceneVehicleRemoved = (data) => {
            const vehicleId = data.vehicle_id;
            if (!vehicleId) {
                return;
            }
            this.sceneBuilder.removeObject(vehicleId);
            this.predictor.removeVehicle(vehicleId);
            this.vehicleIds = this.vehicleIds.filter((id) => id !== vehicleId);

            if (this.currentSceneData?.vehicles) {
                this.currentSceneData.vehicles = this.currentSceneData.vehicles
                    .filter((vehicle) => vehicle.id !== vehicleId);
                this.scenePanel.updateSceneData(this.currentSceneData);
                this.rawCameraStreamClient.syncSceneData(this.currentSceneData);
            }

            if (vehicleId === this.selectedVehicleId) {
                this.selectedVehicleId = this.vehicleIds[0] || null;
                this.predictor.setSelectedVehicle(this.selectedVehicleId);
                if (this.selectedVehicleId) {
                    this.ws.send({
                        type: 'select_vehicle',
                        data: { vehicle_id: this.selectedVehicleId }
                    });
                }
                this.cameraController.clearMountedCameraState();
                if (this.selectedVehicleId) {
                    const transform = this.sceneBuilder.getVehicleTransform(this.selectedVehicleId);
                    if (transform) {
                        this.cameraController.updateMeshTransform(transform.position, transform.quaternion);
                    }
                }
                this._applySelectedVehicleCameraConfig();
                this.hud.setCameraMode(this._getCameraLabel());
            }

            this._syncCameraVisibility();
        };

        this.ws.onSceneVehicleScriptChanged = (data) => {
            this._applyVehicleScriptState(
                data?.vehicle_id,
                data?.has_script,
                data?.script_enabled,
            );
        };

        this.scenePanel.onLoadScene = (sceneFile) => {
            this.ws.send({
                type: 'load_scene',
                data: { scene_file: sceneFile }
            });
        };

        this.scenePanel.onAddVehicle = (templateId) => {
            this.ws.send({
                type: 'add_vehicle',
                data: { template_id: templateId }
            });
        };

        this.scenePanel.onRemoveVehicle = (vehicleId) => {
            if (vehicleId === this.selectedVehicleId) {
                this.inputHandler.clearVehicleControlKeys();
            }
            this.ws.send({
                type: 'remove_vehicle',
                data: { vehicle_id: vehicleId }
            });
        };

        this.scenePanel.onToggleVehicleScript = (vehicleId, enabled) => {
            this._sendVehicleScriptEnabled(vehicleId, enabled);
        };

        this.scenePanel.onSendDebugNote = (note) => {
            if (!this.ws.isConnected()) {
                this.scenePanel.setDebugStatus('Backend non connesso: nota non inviata.', 'error');
                return;
            }
            this.ws.sendDebugNote(note, {
                scene_file: this.currentSceneFile,
                selected_vehicle_id: this.selectedVehicleId,
                ui_debug_mode: this.debugMode,
            });
            this.scenePanel.setDebugStatus('Nota inviata al backend.', 'success');
        };

        // ── Input: Tab per cambiare veicolo ──
        this.inputHandler.onSwitchVehicle = () => {
            if (this.vehicleIds.length === 0) return;
            const previousVehicleId = this.selectedVehicleId;
            if (previousVehicleId && this.ws.isConnected()) {
                this.ws.send({
                    type: 'input',
                    data: {
                        vehicle_id: previousVehicleId,
                        actions: this._getZeroActions()
                    }
                });
            }
            this.inputHandler.clearVehicleControlKeys();
            const currentIdx = this.vehicleIds.indexOf(this.selectedVehicleId);
            const nextIdx = (currentIdx + 1) % this.vehicleIds.length;
            this.selectedVehicleId = this.vehicleIds[nextIdx];
            console.log(`[App] Veicolo selezionato: ${this.selectedVehicleId}`);
            this.predictor.setSelectedVehicle(this.selectedVehicleId);
            this._applySelectedVehicleCameraConfig();
            if (this.cameraController.getMode() !== 'free') {
                this.cameraController.resetTarget();
            }
            this.hud.updateVehicleInfo(this.selectedVehicleId, {
                position: [0, 0, 0],
                ...(this._getVehicleSceneEntry(this.selectedVehicleId) || {}),
            });
            this.hud.setCameraMode(this._getCameraLabel());
            this._selectedVehicleState = null;
            this.hud.updateVisionStatus(this._buildVisionHudState());
            this._renderSelectedCameraOverlay();

            this.ws.send({
                type: 'select_vehicle',
                data: { vehicle_id: this.selectedVehicleId }
            });
        };

        // ── Input: C per cambiare modalità camera ──
        this.inputHandler.onSwitchCamera = () => {
            this.cameraController.cycleMode();
            if (this.cameraController.getMode() !== 'free') {
                this.cameraController.resetTarget();
            }
            this._syncCameraVisibility();
            this.hud.setCameraMode(this._getCameraLabel());
            this._renderSelectedCameraOverlay();
        };

        // ── Input: V per cambiare telecamera FPV ──
        this.inputHandler.onSwitchFPVCamera = () => {
            const cam = this.cameraController.cycleFPVCamera();
            if (cam) {
                console.log(`[App] Camera FPV: ${cam.id}`);
                this._syncCameraVisibility();
                this.hud.setCameraMode(this._getCameraLabel());
                this._renderSelectedCameraOverlay();
            }
        };

        this.inputHandler.onToggleScript = () => {
            if (!this.selectedVehicleId) {
                return;
            }
            const vehicle = this._getVehicleSceneEntry(this.selectedVehicleId);
            if (!vehicle?.has_script) {
                return;
            }
            this._sendVehicleScriptEnabled(this.selectedVehicleId, !vehicle.script_enabled);
        };

        // ── Input: comandi continui (WASD etc.) ──
        // Inviati ad ogni frame nel render loop
    }

    _isDebugMode() {
        const params = new URLSearchParams(window.location.search);
        return params.get('debug') === '1';
    }

    _createLoopPerfState() {
        return {
            frames: 0,
            frameMsTotal: 0,
            frameMsMax: 0,
            inputSendMsTotal: 0,
            interpolateMsTotal: 0,
            predictorMsTotal: 0,
            cameraUpdateMsTotal: 0,
            rawUpdateMsTotal: 0,
            renderMsTotal: 0,
        };
    }

    _recordPerfMetric(key, value) {
        this._perfLoop[key] += value;
    }

    _flushFrontendPerf(now) {
        if (!this.profilingEnabled || !this.ws.isConnected() || now < this._nextPerfReportAt) {
            return;
        }

        this._nextPerfReportAt = now + this._perfReportIntervalMs;
        const rendererPerf = this.renderer.consumePerfSnapshot();
        const rawPerf = this.rawCameraStreamClient.consumePerfSnapshot();
        const wsPerf = this.ws.consumePerfSnapshot();
        const loopPerf = this._perfLoop;
        const frames = Math.max(1, loopPerf.frames);
        const vehicles = this.currentSceneData?.vehicles || [];
        const enabledScripts = vehicles.filter((vehicle) => vehicle.has_script && vehicle.script_enabled).length;

        this.ws.sendPerfMetrics(
            {
                sampleWindowMs: this._perfReportIntervalMs,
                frames: loopPerf.frames,
                frameMsAvg: loopPerf.frameMsTotal / frames,
                frameMsMax: loopPerf.frameMsMax,
                stateUpdateCount: this._stateUpdateCount,
                vehicleCount: vehicles.length,
                enabledScriptCount: enabledScripts,
                selectedVehicleId: this.selectedVehicleId,
                cameraMode: this.cameraController.getMode(),
            },
            {
                loop: {
                    inputSendMsAvg: loopPerf.inputSendMsTotal / frames,
                    interpolateMsAvg: loopPerf.interpolateMsTotal / frames,
                    predictorMsAvg: loopPerf.predictorMsTotal / frames,
                    cameraUpdateMsAvg: loopPerf.cameraUpdateMsTotal / frames,
                    rawUpdateMsAvg: loopPerf.rawUpdateMsTotal / frames,
                    renderMsAvg: loopPerf.renderMsTotal / frames,
                },
                renderer: rendererPerf,
                rawCamera: rawPerf,
                websocket: wsPerf,
            },
            {
                scene_file: this.currentSceneFile,
                selected_vehicle_id: this.selectedVehicleId,
                ui_debug_mode: this.debugMode,
            },
        );

        this._perfLoop = this._createLoopPerfState();
        this._stateUpdateCount = 0;
    }

    /**
     * Loop di rendering: gira a ~60fps tramite requestAnimationFrame.
     */
    _startRenderLoop() {
        let lastTime = performance.now();

        const loop = (now) => {
            requestAnimationFrame(loop);
            const frameStartedAt = performance.now();

            const dt = Math.min((now - lastTime) / 1000, 0.05);
            lastTime = now;
            const actions = this.inputHandler.getActions();
            const freecamActions = this.inputHandler.getFreeCameraActions();

            // ── Invia input correnti al backend OGNI frame ──
            let sectionStartedAt = performance.now();
            if (this.selectedVehicleId && this.ws.isConnected()) {
                this.ws.send({
                    type: 'input',
                    data: {
                        vehicle_id: this.selectedVehicleId,
                        actions: actions
                    }
                });
            }
            this._recordPerfMetric('inputSendMsTotal', performance.now() - sectionStartedAt);

            // ── Interpola posizioni veicoli (smoothing) ──
            sectionStartedAt = performance.now();
            this.sceneBuilder.interpolate(dt, this.selectedVehicleId);
            this._recordPerfMetric('interpolateMsTotal', performance.now() - sectionStartedAt);

            if (this.selectedVehicleId) {
                sectionStartedAt = performance.now();
                const predicted = this.predictor.update(
                    dt,
                    actions
                );
                if (predicted) {
                    this.sceneBuilder.applyVehicleTransform(
                        this.selectedVehicleId,
                        predicted.position,
                        predicted.quaternion
                    );
                }
                this._recordPerfMetric('predictorMsTotal', performance.now() - sectionStartedAt);
            }

            // ── Aggiorna la camera con la posizione reale del mesh ──
            sectionStartedAt = performance.now();
            if (this.selectedVehicleId) {
                const t = this.sceneBuilder.getVehicleTransform(this.selectedVehicleId);
                if (t) {
                    this.cameraController.updateMeshTransform(t.position, t.quaternion);
                }
            }
            this.cameraController.update(dt, freecamActions);
            this._recordPerfMetric('cameraUpdateMsTotal', performance.now() - sectionStartedAt);
            this._renderSelectedCameraOverlay();

            sectionStartedAt = performance.now();
            this.rawCameraStreamClient.update(dt, now);
            this._recordPerfMetric('rawUpdateMsTotal', performance.now() - sectionStartedAt);

            // ── Renderizza ──
            const renderMs = this.renderer.render();
            this._recordPerfMetric('renderMsTotal', renderMs);

            // ── Aggiorna FPS nel HUD ──
            this.hud.updateFPS();

            const frameMs = performance.now() - frameStartedAt;
            this._perfLoop.frames += 1;
            this._perfLoop.frameMsTotal += frameMs;
            this._perfLoop.frameMsMax = Math.max(this._perfLoop.frameMsMax, frameMs);
            this._flushFrontendPerf(now);
        };

        requestAnimationFrame(loop);
    }

    /**
     * Controlla se ci sono input attivi (usato per HUD / debug).
     */
    _hasActiveInput(actions) {
        return Object.values(actions).some(v => Math.abs(v) > 0.01);
    }

    _getZeroActions() {
        return {
            move_forward: 0,
            move_right: 0,
            ascend: 0,
            yaw: 0,
            throttle: 0,
            steering: 0,
            brake: 0,
            scale_delta: 0,
        };
    }

    _syncCameraVisibility() {
        for (const vehicleId of this.vehicleIds) {
            this.sceneBuilder.setVehicleVisibility(vehicleId, true);
        }
        if (this.cameraController.getMode() === 'fpv' && this.selectedVehicleId) {
            this.sceneBuilder.setVehicleVisibility(this.selectedVehicleId, false);
        }
        this._renderSelectedCameraOverlay();
    }

    _buildVisionHudState() {
        const vehicle = this._getVehicleSceneEntry(this.selectedVehicleId);
        if (!vehicle?.has_script || !vehicle?.script_enabled) {
            return { mode: 'off' };
        }

        const overlays = this._selectedVehicleState?.camera_overlays || {};
        const preferredCameraId = this.cameraController.getCurrentFPVCameraId()
            || vehicle?.script_config?.camera_id
            || Object.keys(overlays)[0]
            || 'front_cam';
        const overlay = overlays[preferredCameraId];
        if (!overlay) {
            return {
                mode: 'idle',
                cameraId: preferredCameraId,
            };
        }

        const detections = Array.isArray(overlay.detections) ? overlay.detections : [];
        const meta = overlay.meta || {};
        const rawInfo = this._formatVisionRawInfo(meta);
        return {
            mode: detections.length > 0 ? 'active' : 'idle',
            cameraId: preferredCameraId,
            processor: overlay.processor,
            detectionCount: detections.length,
            rawInfo,
        };
    }

    _formatVisionRawInfo(meta) {
        if (!meta || !meta.source_width || !meta.source_height) {
            return '';
        }

        const parts = [`raw ${meta.source_width}x${meta.source_height}`];
        if (meta.output_width && meta.output_height) {
            parts.push(`det ${meta.output_width}x${meta.output_height}`);
        }
        if (typeof meta.detector_ms === 'number') {
            parts.push(`${meta.detector_ms.toFixed(1)} ms`);
        }
        return parts.join(' · ');
    }

    _applySelectedVehicleCameraConfig() {
        if (!this.selectedVehicleId) {
            this.cameraController.clearMountedCameraState();
            return;
        }

        const vehicleConfig = this.sceneBuilder.getVehicleConfig(this.selectedVehicleId);
        this.cameraController.setFPVCameraConfigs(vehicleConfig?.cameras || []);
        this._renderSelectedCameraOverlay();
    }

    _renderSelectedCameraOverlay() {
        if (!this.fpvOverlay) {
            return;
        }
        const overlayRoot = document.getElementById('fpv-overlay-viewport');
        if (overlayRoot) {
            overlayRoot.style.display = this.cameraController.getMode() === 'fpv' ? 'block' : 'none';
        }
        if (this.cameraController.getMode() !== 'fpv') {
            this.fpvOverlay.render([]);
            return;
        }
        const cameraId = this.cameraController.getCurrentFPVCameraId();
        const detections = this._selectedVehicleState?.camera_overlays?.[cameraId]?.detections || [];
        this.fpvOverlay.render(detections);
    }

    _getVehicleSceneEntry(vehicleId) {
        if (!vehicleId || !this.currentSceneData?.vehicles) {
            return null;
        }
        return this.currentSceneData.vehicles.find((vehicle) => vehicle.id === vehicleId) || null;
    }

    _applyVehicleScriptState(vehicleId, hasScript, scriptEnabled, rerenderPanel = true) {
        const vehicle = this._getVehicleSceneEntry(vehicleId);
        if (!vehicle) {
            return;
        }

        let rawTargetsChanged = false;
        if (typeof hasScript === 'boolean') {
            rawTargetsChanged = rawTargetsChanged || vehicle.has_script !== hasScript;
            vehicle.has_script = hasScript;
        }
        if (typeof scriptEnabled === 'boolean') {
            rawTargetsChanged = rawTargetsChanged || vehicle.script_enabled !== scriptEnabled;
            vehicle.script_enabled = scriptEnabled;
        }

        if (rawTargetsChanged && this.currentSceneData) {
            this.rawCameraStreamClient.syncSceneData(this.currentSceneData);
        }

        if (rerenderPanel) {
            this.scenePanel.updateSceneData(this.currentSceneData);
        }
    }

    _sendVehicleScriptEnabled(vehicleId, enabled) {
        if (!vehicleId || !this.ws.isConnected()) {
            return;
        }
        this.ws.send({
            type: 'set_script_enabled',
            data: {
                vehicle_id: vehicleId,
                enabled: Boolean(enabled),
            }
        });
    }

    _getCameraLabel() {
        if (this.cameraController.getMode() === 'fpv') {
            const fpvId = this.cameraController.getCurrentFPVCameraId();
            return fpvId
                ? `FPV: ${this.selectedVehicleId}/${fpvId}`
                : `FPV: ${this.selectedVehicleId}`;
        }
        if (this.cameraController.getMode() === 'free') {
            return 'Libera';
        }
        return this.selectedVehicleId ? `Segui: ${this.selectedVehicleId}` : 'Segui';
    }
}

// ── Avvio quando il DOM è pronto ──
window.addEventListener('DOMContentLoaded', () => {
    window.app = new App();
});
