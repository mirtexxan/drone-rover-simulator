import * as THREE from 'three';
import { MountedFPVCameraRig } from './fpv_camera_utils.js';

export class RawCameraStreamClient {
    constructor({ renderer, sceneBuilder, captureWidth = 160, captureHeight = 90 } = {}) {
        this._renderer = renderer?.webglRenderer;
        this._scene = renderer?.scene;
        this._sceneBuilder = sceneBuilder;
        this._defaultCaptureWidth = captureWidth;
        this._defaultCaptureHeight = captureHeight;
        this._captureWidth = captureWidth;
        this._captureHeight = captureHeight;

        this._captureCamera = new THREE.PerspectiveCamera(60, captureWidth / captureHeight, 0.03, 200);
        this._renderTarget = null;
        this._raycaster = new THREE.Raycaster();
        this._rawRgbaBuffer = new Uint8Array(0);
        this._rawRgbBuffer = new Uint8Array(0);
        this._targets = [];
        this._targetIndex = 0;
        this._rigs = new Map();
        this._uploadInFlight = 0;
        this._maxUploadsInFlight = 2;
        this._sceneData = null;
        this._captureCounts = new Map();
        this._lastCaptureAt = new Map();
        this._rawDebugEnabled = this._readDebugFlag();
        this._perf = {
            attemptedCaptures: 0,
            completedCaptures: 0,
            captureMsTotal: 0,
            captureMsMax: 0,
            readPixelsMsTotal: 0,
            readPixelsMsMax: 0,
            uploadedBytes: 0,
        };
        this._ensureCaptureResources(captureWidth, captureHeight);
    }

    syncSceneData(sceneData) {
        this._sceneData = sceneData || null;
        this._targets = this._buildTargets(sceneData);
        this._targetIndex = 0;

        const validKeys = new Set(this._targets.map((target) => target.key));
        for (const key of Array.from(this._rigs.keys())) {
            if (!validKeys.has(key)) {
                this._rigs.delete(key);
            }
        }
    }

    update(dt) {
        if (!this._renderer || !this._scene || !this._sceneBuilder || this._targets.length === 0) {
            return;
        }
        if (this._uploadInFlight >= this._maxUploadsInFlight) {
            return;
        }

        const now = performance.now();
        for (let attempt = 0; attempt < this._targets.length; attempt += 1) {
            const target = this._targets[this._targetIndex % this._targets.length];
            this._targetIndex = (this._targetIndex + 1) % this._targets.length;
            const minIntervalMs = target.captureIntervalMs || 0;
            const lastCaptureAt = this._lastCaptureAt.get(target.key) || 0;
            if (now - lastCaptureAt < minIntervalMs) {
                continue;
            }
            this._captureAndUpload(target, dt, now);
            return;
        }
    }

    _buildTargets(sceneData) {
        const targets = [];
        for (const vehicle of sceneData?.vehicles || []) {
            if (!vehicle?.has_script || !vehicle?.script_enabled) {
                continue;
            }

            const rawCameraSources = Array.isArray(vehicle?.script_config?.raw_camera_sources)
                ? new Set(vehicle.script_config.raw_camera_sources)
                : null;
            if (!rawCameraSources || rawCameraSources.size === 0) {
                continue;
            }

            const config = vehicle.config || {};
            const cameras = new Map((config.cameras || []).map((camera) => [camera.id, camera]));
            const sources = config.sensors?.camera_sources || [];

            for (const source of sources) {
                const sourceCfg = typeof source === 'string'
                    ? { id: source, camera_id: source }
                    : source;
                if (!sourceCfg?.id) {
                    continue;
                }
                if ((sourceCfg.source || 'mounted_camera') !== 'mounted_camera') {
                    continue;
                }
                if (!rawCameraSources.has(sourceCfg.id)) {
                    continue;
                }

                const cameraId = sourceCfg.camera_id || sourceCfg.id;
                const mountConfig = cameras.get(cameraId);
                if (!mountConfig) {
                    continue;
                }

                targets.push({
                    key: `${vehicle.id}/${sourceCfg.id}`,
                    vehicleId: vehicle.id,
                    sensorId: sourceCfg.id,
                    mountConfig,
                    captureResolution: this._resolveCaptureResolution(vehicle, sourceCfg),
                    captureIntervalMs: this._resolveCaptureIntervalMs(vehicle, sourceCfg),
                });
            }
        }
        return targets;
    }

    _resolveCaptureIntervalMs(vehicle, sourceCfg) {
        const sourceFps = Number(sourceCfg?.raw_capture_fps);
        const scriptFps = Number(vehicle?.script_config?.raw_camera_fps);
        const fps = Number.isFinite(sourceFps) && sourceFps > 0
            ? sourceFps
            : scriptFps;
        if (!Number.isFinite(fps) || fps <= 0) {
            return 0;
        }
        return 1000 / fps;
    }

    _resolveCaptureResolution(vehicle, sourceCfg) {
        const sourceResolution = sourceCfg?.raw_capture_resolution;
        const scriptResolution = vehicle?.script_config?.raw_camera_resolution;
        const resolved = this._normalizeResolution(sourceResolution || scriptResolution);
        return resolved || {
            width: this._defaultCaptureWidth,
            height: this._defaultCaptureHeight,
        };
    }

    _normalizeResolution(rawResolution) {
        if (Array.isArray(rawResolution) && rawResolution.length >= 2) {
            const width = Number(rawResolution[0]);
            const height = Number(rawResolution[1]);
            if (Number.isFinite(width) && Number.isFinite(height) && width >= 32 && height >= 32) {
                return { width: Math.round(width), height: Math.round(height) };
            }
        }
        if (rawResolution && typeof rawResolution === 'object') {
            const width = Number(rawResolution.width);
            const height = Number(rawResolution.height);
            if (Number.isFinite(width) && Number.isFinite(height) && width >= 32 && height >= 32) {
                return { width: Math.round(width), height: Math.round(height) };
            }
        }
        return null;
    }

    _ensureCaptureResources(width, height) {
        const nextWidth = Math.max(32, Math.round(width || this._defaultCaptureWidth));
        const nextHeight = Math.max(32, Math.round(height || this._defaultCaptureHeight));
        if (this._renderTarget && this._captureWidth === nextWidth && this._captureHeight === nextHeight) {
            return;
        }

        this._captureWidth = nextWidth;
        this._captureHeight = nextHeight;
        this._captureCamera.aspect = nextWidth / nextHeight;
        this._captureCamera.updateProjectionMatrix();

        if (this._renderTarget) {
            this._renderTarget.dispose();
        }
        this._renderTarget = new THREE.WebGLRenderTarget(nextWidth, nextHeight, {
            depthBuffer: true,
            stencilBuffer: false,
        });
        this._rawRgbaBuffer = new Uint8Array(nextWidth * nextHeight * 4);
        this._rawRgbBuffer = new Uint8Array(nextWidth * nextHeight * 3);
    }

    _captureAndUpload(target, dt, now = performance.now()) {
        this._perf.attemptedCaptures += 1;
        const captureStartedAt = performance.now();
        this._lastCaptureAt.set(target.key, now);
        this._ensureCaptureResources(target.captureResolution?.width, target.captureResolution?.height);
        const transform = this._sceneBuilder.getVehicleTransform(target.vehicleId);
        if (!transform) {
            return;
        }

        const rig = this._getRig(target.key);
        const captureState = rig.update({
            mountConfig: target.mountConfig,
            meshPosition: transform.position,
            meshQuaternion: transform.quaternion,
            obstacleObjects: this._sceneBuilder.getObstacleObjects(),
            raycaster: this._raycaster,
            dt,
        });
        if (!captureState) {
            return;
        }

        this._captureCamera.fov = target.mountConfig.fov || 90;
        this._captureCamera.aspect = this._captureWidth / this._captureHeight;
        this._captureCamera.updateProjectionMatrix();
        this._captureCamera.position.copy(captureState.position);
        this._captureCamera.quaternion.copy(captureState.quaternion);

        const visibilitySnapshot = this._captureVehicleVisibilitySnapshot();
        this._restoreVehicleVisibilitySnapshot(visibilitySnapshot, true);
        this._sceneBuilder.setVehicleVisibility(target.vehicleId, false);
        const hiddenArrowHelpers = this._hideArrowHelpers();

        const previousTarget = this._renderer.getRenderTarget();
        let readPixelsMs = 0;
        try {
            this._renderer.setRenderTarget(this._renderTarget);
            this._renderer.render(this._scene, this._captureCamera);
            const readPixelsStartedAt = performance.now();
            this._renderer.readRenderTargetPixels(
                this._renderTarget,
                0,
                0,
                this._captureWidth,
                this._captureHeight,
                this._rawRgbaBuffer,
            );
            readPixelsMs = performance.now() - readPixelsStartedAt;
        } finally {
            this._renderer.setRenderTarget(previousTarget);
            this._restoreVehicleVisibilitySnapshot(visibilitySnapshot, false);
            this._restoreArrowHelpers(hiddenArrowHelpers);
        }

        this._copyRgbTopDown();
        const payload = new Uint8Array(this._rawRgbBuffer);
        const stats = this._summarizeRgbBuffer();
        const captureCount = (this._captureCounts.get(target.key) || 0) + 1;
        this._captureCounts.set(target.key, captureCount);
        if (this._rawDebugEnabled) {
            if (captureCount === 1 || captureCount % 120 === 0) {
                console.log(
                    `[RawCapture] ${target.key} #${captureCount} ` +
                    `${this._captureWidth}x${this._captureHeight} mean=${stats.mean.toFixed(2)} ` +
                    `min=${stats.min} max=${stats.max} nonzero=${stats.nonzeroRatio.toFixed(3)}`
                );
            } else if (stats.max === 0 || stats.mean < 0.5) {
                console.warn(
                    `[RawCapture] dark frame ${target.key} ` +
                    `mean=${stats.mean.toFixed(2)} max=${stats.max} nonzero=${stats.nonzeroRatio.toFixed(3)}`
                );
            }
        }
        const params = new URLSearchParams({
            vehicle_id: target.vehicleId,
            sensor_id: target.sensorId,
            width: String(this._captureWidth),
            height: String(this._captureHeight),
            channels: '3',
            color_space: 'rgb',
            source: 'frontend_raw_capture',
        });

        this._uploadInFlight += 1;
        this._perf.completedCaptures += 1;
        this._perf.readPixelsMsTotal += readPixelsMs;
        this._perf.readPixelsMsMax = Math.max(this._perf.readPixelsMsMax, readPixelsMs);
        const captureMs = performance.now() - captureStartedAt;
        this._perf.captureMsTotal += captureMs;
        this._perf.captureMsMax = Math.max(this._perf.captureMsMax, captureMs);
        this._perf.uploadedBytes += payload.byteLength;
        fetch(`/api/raw-camera-frame?${params.toString()}`, {
            method: 'POST',
            headers: {
                'Content-Type': 'application/octet-stream',
            },
            body: payload,
            cache: 'no-store',
        }).catch(() => {
            // Ignore intermittent upload errors; the next frame refreshes the buffer.
        }).finally(() => {
            this._uploadInFlight = Math.max(0, this._uploadInFlight - 1);
        });
    }

    consumePerfSnapshot() {
        const snapshot = {
            activeTargets: this._targets.length,
            attemptedCaptures: this._perf.attemptedCaptures,
            completedCaptures: this._perf.completedCaptures,
            captureMsTotal: this._perf.captureMsTotal,
            captureMsAvg: this._perf.completedCaptures > 0 ? this._perf.captureMsTotal / this._perf.completedCaptures : 0,
            captureMsMax: this._perf.captureMsMax,
            readPixelsMsTotal: this._perf.readPixelsMsTotal,
            readPixelsMsAvg: this._perf.completedCaptures > 0 ? this._perf.readPixelsMsTotal / this._perf.completedCaptures : 0,
            readPixelsMsMax: this._perf.readPixelsMsMax,
            uploadedBytes: this._perf.uploadedBytes,
            uploadInFlight: this._uploadInFlight,
        };
        this._perf.attemptedCaptures = 0;
        this._perf.completedCaptures = 0;
        this._perf.captureMsTotal = 0;
        this._perf.captureMsMax = 0;
        this._perf.readPixelsMsTotal = 0;
        this._perf.readPixelsMsMax = 0;
        this._perf.uploadedBytes = 0;
        return snapshot;
    }

    _getRig(key) {
        if (!this._rigs.has(key)) {
            this._rigs.set(key, new MountedFPVCameraRig());
        }
        return this._rigs.get(key);
    }

    _hideArrowHelpers() {
        const hidden = [];
        this._scene.traverse((node) => {
            if (node.type === 'ArrowHelper' && node.visible) {
                hidden.push(node);
                node.visible = false;
            }
        });
        return hidden;
    }

    _restoreArrowHelpers(nodes) {
        for (const node of nodes) {
            node.visible = true;
        }
    }

    _captureVehicleVisibilitySnapshot() {
        const snapshot = [];
        for (const vehicle of this._sceneData?.vehicles || []) {
            const object = this._sceneBuilder.getObject(vehicle.id);
            if (object) {
                snapshot.push({ id: vehicle.id, visible: object.visible });
            }
        }
        return snapshot;
    }

    _restoreVehicleVisibilitySnapshot(snapshot, forceVisible) {
        for (const entry of snapshot) {
            this._sceneBuilder.setVehicleVisibility(entry.id, forceVisible ? true : entry.visible);
        }
    }

    _copyRgbTopDown() {
        const rowStrideRgba = this._captureWidth * 4;
        const rowStrideRgb = this._captureWidth * 3;

        for (let y = 0; y < this._captureHeight; y += 1) {
            const srcRow = (this._captureHeight - 1 - y) * rowStrideRgba;
            const dstRow = y * rowStrideRgb;
            for (let x = 0; x < this._captureWidth; x += 1) {
                const srcIndex = srcRow + x * 4;
                const dstIndex = dstRow + x * 3;
                this._rawRgbBuffer[dstIndex] = this._rawRgbaBuffer[srcIndex];
                this._rawRgbBuffer[dstIndex + 1] = this._rawRgbaBuffer[srcIndex + 1];
                this._rawRgbBuffer[dstIndex + 2] = this._rawRgbaBuffer[srcIndex + 2];
            }
        }
    }

    _summarizeRgbBuffer() {
        let min = 255;
        let max = 0;
        let sum = 0;
        let nonzero = 0;

        for (let index = 0; index < this._rawRgbBuffer.length; index += 1) {
            const value = this._rawRgbBuffer[index];
            if (value < min) {
                min = value;
            }
            if (value > max) {
                max = value;
            }
            sum += value;
            if (value !== 0) {
                nonzero += 1;
            }
        }

        return {
            min,
            max,
            mean: this._rawRgbBuffer.length > 0 ? sum / this._rawRgbBuffer.length : 0,
            nonzeroRatio: this._rawRgbBuffer.length > 0 ? nonzero / this._rawRgbBuffer.length : 0,
        };
    }

    _readDebugFlag() {
        const params = new URLSearchParams(window.location.search || '');
        const value = (params.get('debug') || params.get('rawDebug') || '').trim().toLowerCase();
        return value === '1' || value === 'true' || value === 'yes' || value === 'on';
    }
}