/**
 * camera_controller.js — Gestione telecamere.
 *
 * Mantiene due modalità semplici e stabili:
 *   1. follow: camera dietro al veicolo target
 *   2. fpv: camera on-board del veicolo target
 *
 * Il veicolo target della camera è deciso da main.js ed è separato dal
 * veicolo comandato tramite tastiera.
 */

import * as THREE from 'three';
import { MountedFPVCameraRig } from './fpv_camera_utils.js';

export class CameraController {
    constructor(camera, domElement) {
        this._camera = camera;
        this._domElement = domElement;
        this._defaultFov = camera.fov;

        this._mode = 'follow';
        this._obstacleObjects = [];
        this._raycaster = new THREE.Raycaster();

        this._followDistance = 5;
        this._followHeight = 3;
        this._smoothedCamPos = new THREE.Vector3(0, 5, 10);
        this._initialized = false;
        this._tempVecA = new THREE.Vector3();
        this._tempVecB = new THREE.Vector3();
        this._tempQuat = new THREE.Quaternion();

        this._meshPosition = new THREE.Vector3();
        this._meshQuaternion = new THREE.Quaternion();

        this._fpvMounts = {};
        this._fpvCameraIds = [];
        this._fpvCameraIndex = 0;
        this._fpvRig = new MountedFPVCameraRig();

        this._freePosition = new THREE.Vector3(0, 3, 8);
        this._freeYaw = 0;
        this._freeMoveSpeed = 6;
        this._freeYawSpeed = 2.4;
    }

    cycleMode() {
        const modes = ['follow', 'fpv', 'free'];
        const idx = (modes.indexOf(this._mode) + 1) % modes.length;
        this.setMode(modes[idx]);
        return this._mode;
    }

    setMode(mode) {
        if (mode === 'free' && this._mode !== 'free') {
            this._freePosition.copy(this._camera.position);
            const euler = new THREE.Euler().setFromQuaternion(this._camera.quaternion, 'YXZ');
            this._freeYaw = euler.y;
        }
        this._mode = mode;
        this._initialized = false;
        this._fpvRig.reset();
    }

    setObstacleObjects(objects) {
        this._obstacleObjects = objects || [];
    }

    setFPVCameraConfigs(cameraConfigs) {
        this._fpvMounts = {};
        for (const camera of cameraConfigs || []) {
            this._fpvMounts[camera.id] = camera;
        }
        const ids = Object.keys(this._fpvMounts);
        if (ids.length !== this._fpvCameraIds.length ||
            !ids.every((value, index) => value === this._fpvCameraIds[index])) {
            this._fpvCameraIds = ids;
            this._fpvCameraIndex = 0;
            this._fpvRig.reset();
        }
    }

    cycleFPVCamera() {
        if (this._fpvCameraIds.length === 0) return null;
        this._fpvCameraIndex = (this._fpvCameraIndex + 1) % this._fpvCameraIds.length;
        this._fpvRig.reset();
        const id = this._fpvCameraIds[this._fpvCameraIndex];
        return { id, name: id };
    }

    getCurrentFPVCameraId() {
        if (this._fpvCameraIds.length === 0) return null;
        return this._fpvCameraIds[this._fpvCameraIndex];
    }

    selectFPVCamera(cameraId) {
        if (!cameraId) {
            return null;
        }
        const index = this._fpvCameraIds.indexOf(cameraId);
        if (index === -1) {
            return null;
        }
        this._fpvCameraIndex = index;
        this._fpvRig.reset();
        return cameraId;
    }

    updateMeshTransform(position, quaternion) {
        this._meshPosition.copy(position);
        this._meshQuaternion.copy(quaternion);

        if (!this._initialized) {
            const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(quaternion);
            this._smoothedCamPos.copy(position);
            this._smoothedCamPos.x -= fwd.x * this._followDistance;
            this._smoothedCamPos.y += this._followHeight;
            this._smoothedCamPos.z -= fwd.z * this._followDistance;
            this._camera.position.copy(this._smoothedCamPos);
            this._initialized = true;
        }
    }

    resetTarget() {
        this._initialized = false;
        this._fpvRig.reset();
    }

    clearMountedCameraState() {
        this._fpvMounts = {};
        this._fpvCameraIds = [];
        this._fpvCameraIndex = 0;
        this.resetTarget();
    }

    update(dt = 1 / 60, freecamActions = null) {
        if (this._mode === 'free') {
            this._setCameraFov(this._defaultFov);
            this._updateFree(dt, freecamActions || {});
            return;
        }
        if (this._mode === 'fpv') {
            this._updateFPV(dt);
            return;
        }
        this._setCameraFov(this._defaultFov);
        this._updateFollow(dt);
    }

    _updateFollow(dt) {
        const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(this._meshQuaternion);

        const origin = new THREE.Vector3().copy(this._meshPosition);
        origin.y += 0.6;

        const ideal = new THREE.Vector3().copy(this._meshPosition);
        ideal.x -= forward.x * this._followDistance;
        ideal.y += this._followHeight;
        ideal.z -= forward.z * this._followDistance;

        const clipped = this._clipCameraPosition(origin, ideal);
        const posFactor = 1 - Math.exp(-40 * dt);
        this._smoothedCamPos.lerp(clipped, posFactor);
        this._camera.position.copy(this._smoothedCamPos);
        this._camera.lookAt(this._meshPosition);
    }

    _clipCameraPosition(origin, ideal) {
        if (!this._obstacleObjects.length) {
            return ideal;
        }

        const direction = new THREE.Vector3().subVectors(ideal, origin);
        const distance = direction.length();
        if (distance < 0.001) {
            return ideal;
        }

        direction.normalize();
        this._raycaster.set(origin, direction);
        this._raycaster.far = distance;

        const hits = this._raycaster.intersectObjects(this._obstacleObjects, false);
        if (hits.length === 0) {
            return ideal;
        }

        const safeDistance = Math.max(0.2, hits[0].distance - 0.15);
        return new THREE.Vector3().copy(origin).addScaledVector(direction, safeDistance);
    }

    _updateFPV(dt) {
        if (this._fpvCameraIds.length === 0) {
            this._updateFollow(dt);
            return;
        }

        const camId = this._fpvCameraIds[this._fpvCameraIndex];
        const camConfig = this._fpvMounts[camId];
        if (!camConfig || !camConfig.position || !camConfig.rotation) {
            this._setCameraFov(this._defaultFov);
            this._updateFollow(dt);
            return;
        }

        this._setCameraFov(camConfig.fov || this._defaultFov);

        const state = this._fpvRig.update({
            mountConfig: camConfig,
            meshPosition: this._meshPosition,
            meshQuaternion: this._meshQuaternion,
            obstacleObjects: this._obstacleObjects,
            raycaster: this._raycaster,
            dt,
        });
        if (!state) {
            this._updateFollow(dt);
            return;
        }

        this._camera.position.copy(state.position);
        this._camera.quaternion.copy(state.quaternion);
    }

    _updateFree(dt, actions) {
        this._freeYaw += (actions.yaw || 0) * this._freeYawSpeed * dt;

        const forward = new THREE.Vector3(Math.sin(this._freeYaw), 0, -Math.cos(this._freeYaw));
        const right = new THREE.Vector3(forward.z * -1, 0, forward.x);

        this._freePosition.addScaledVector(forward, (actions.forward || 0) * this._freeMoveSpeed * dt);
        this._freePosition.addScaledVector(right, (actions.right || 0) * this._freeMoveSpeed * dt);
        this._freePosition.y += (actions.up || 0) * this._freeMoveSpeed * dt;

        const yawQuat = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), this._freeYaw);
        this._camera.position.copy(this._freePosition);
        this._camera.quaternion.copy(yawQuat);
    }

    getMode() {
        return this._mode;
    }

    _setCameraFov(fov) {
        if (Math.abs(this._camera.fov - fov) < 1e-4) {
            return;
        }
        this._camera.fov = fov;
        this._camera.updateProjectionMatrix();
    }
}
