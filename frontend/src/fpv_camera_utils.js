import * as THREE from 'three';

export class MountedFPVCameraRig {
    constructor(options = {}) {
        this._cameraMargin = options.cameraMargin ?? 0.08;
        this._probeBackOffset = options.probeBackOffset ?? 0.35;

        this._smoothedPos = new THREE.Vector3();
        this._smoothedQuat = new THREE.Quaternion();
        this._initialized = false;

        this._localPos = new THREE.Vector3();
        this._localEuler = new THREE.Euler(0, 0, 0, 'YXZ');
        this._localQuat = new THREE.Quaternion();
        this._targetPos = new THREE.Vector3();
        this._targetQuat = new THREE.Quaternion();
        this._probeBackward = new THREE.Vector3();
        this._probeOrigin = new THREE.Vector3();
        this._probeVector = new THREE.Vector3();
        this._clippedPos = new THREE.Vector3();
    }

    reset() {
        this._initialized = false;
    }

    update({ mountConfig, meshPosition, meshQuaternion, obstacleObjects, raycaster, dt = 1 / 60 }) {
        if (!mountConfig || !mountConfig.position || !mountConfig.rotation) {
            return null;
        }

        this._localPos.set(
            mountConfig.position[0] || 0,
            mountConfig.position[1] || 0,
            mountConfig.position[2] || 0,
        );
        this._localEuler.set(
            THREE.MathUtils.degToRad(mountConfig.rotation[0] || 0),
            THREE.MathUtils.degToRad(mountConfig.rotation[1] || 0),
            THREE.MathUtils.degToRad(mountConfig.rotation[2] || 0),
            'YXZ'
        );
        this._localQuat.setFromEuler(this._localEuler);

        this._targetPos.copy(this._localPos).applyQuaternion(meshQuaternion).add(meshPosition);
        this._targetQuat.copy(meshQuaternion).multiply(this._localQuat);

        const clippedPos = this._clipPosition({
            targetPos: this._targetPos,
            targetQuat: this._targetQuat,
            obstacleObjects,
            raycaster,
        });

        if (!this._initialized) {
            this._smoothedPos.copy(clippedPos);
            this._smoothedQuat.copy(this._targetQuat);
            this._initialized = true;
        }

        const factor = 1 - Math.exp(-20 * dt);
        this._smoothedPos.lerp(clippedPos, factor);
        this._smoothedQuat.slerp(this._targetQuat, factor);

        return {
            position: this._smoothedPos,
            quaternion: this._smoothedQuat,
        };
    }

    _clipPosition({ targetPos, targetQuat, obstacleObjects, raycaster }) {
        if (!obstacleObjects || obstacleObjects.length === 0 || !raycaster) {
            return targetPos;
        }

        const backward = this._probeBackward.set(0, 0, 1).applyQuaternion(targetQuat).normalize();
        const probeOrigin = this._probeOrigin.copy(targetPos).addScaledVector(backward, this._probeBackOffset);
        const toTarget = this._probeVector.subVectors(targetPos, probeOrigin);
        const probeDistance = toTarget.length();
        if (probeDistance < 0.001) {
            return targetPos;
        }

        toTarget.normalize();
        raycaster.set(probeOrigin, toTarget);
        raycaster.far = probeDistance;

        const hits = raycaster.intersectObjects(obstacleObjects, false);
        if (hits.length === 0) {
            return targetPos;
        }

        const safeDistance = Math.max(0.0, hits[0].distance - this._cameraMargin);
        return this._clippedPos.copy(probeOrigin).addScaledVector(toTarget, safeDistance);
    }
}