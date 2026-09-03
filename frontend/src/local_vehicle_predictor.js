import * as THREE from 'three';

const _WORLD_UP = new THREE.Vector3(0, 1, 0);

function _clamp01(value) {
    return Math.max(0, Math.min(1, value));
}

function _forwardFromQuaternion(quaternion) {
    const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(quaternion);
    forward.y = 0;
    const lenSq = forward.lengthSq();
    if (lenSq < 1e-8) {
        return new THREE.Vector3(0, 0, -1);
    }
    return forward.normalize();
}

function _getWorldHalfExtents(localHalfExtents, quaternion) {
    const forward = _forwardFromQuaternion(quaternion);
    const cosYaw = Math.abs(-forward.z);
    const sinYaw = Math.abs(forward.x);
    return new THREE.Vector3(
        cosYaw * localHalfExtents.x + sinYaw * localHalfExtents.z,
        localHalfExtents.y,
        sinYaw * localHalfExtents.x + cosYaw * localHalfExtents.z,
    );
}

function _rotateVector(quaternion, vector) {
    return vector.clone().applyQuaternion(quaternion);
}

function _normalizeXZ(vector) {
    const axis = new THREE.Vector2(vector.x, vector.z);
    if (axis.lengthSq() < 1e-8) {
        return new THREE.Vector2(1, 0);
    }
    return axis.normalize();
}

function _getBoxXZAxes(quaternion) {
    return {
        localX: _normalizeXZ(_rotateVector(quaternion, new THREE.Vector3(1, 0, 0))),
        localZ: _normalizeXZ(_rotateVector(quaternion, new THREE.Vector3(0, 0, 1))),
    };
}

function _resolveOrientedBoxAgainstStatic(vehicleBox, obstacle) {
    const deltaY = vehicleBox.center.y - obstacle.position.y;
    const overlapY = (vehicleBox.localHalfExtents.y + obstacle.halfExtents.y) - Math.abs(deltaY);
    if (overlapY <= 0) {
        return null;
    }

    const { localX, localZ } = _getBoxXZAxes(vehicleBox.quaternion);
    const deltaXZ = new THREE.Vector2(
        vehicleBox.center.x - obstacle.position.x,
        vehicleBox.center.z - obstacle.position.z,
    );

    let minOverlap = overlapY;
    let normal = new THREE.Vector3(0, deltaY >= 0 ? 1 : -1, 0);
    const axes = [
        new THREE.Vector2(1, 0),
        new THREE.Vector2(0, 1),
        localX,
        localZ,
    ];

    for (const axis of axes) {
        const bodyRadius =
            vehicleBox.localHalfExtents.x * Math.abs(axis.dot(localX)) +
            vehicleBox.localHalfExtents.z * Math.abs(axis.dot(localZ));
        const obstacleRadius =
            obstacle.halfExtents.x * Math.abs(axis.x) +
            obstacle.halfExtents.z * Math.abs(axis.y);
        const distance = deltaXZ.dot(axis);
        const overlap = (bodyRadius + obstacleRadius) - Math.abs(distance);
        if (overlap <= 0) {
            return null;
        }
        if (overlap < minOverlap) {
            const direction = distance >= 0 ? 1 : -1;
            minOverlap = overlap;
            normal = new THREE.Vector3(axis.x * direction, 0, axis.y * direction);
        }
    }

    return { normal, push: minOverlap };
}

function _computeStaticAxisResolution(vehicleBox, previousBox, obstacle, movement) {
    const directionalCandidates = [];
    const fallbackCandidates = [];
    const eps = 1e-6;

    for (const axis of ['x', 'y', 'z']) {
        const aMin = vehicleBox.center[axis] - vehicleBox.halfExtents[axis];
        const aMax = vehicleBox.center[axis] + vehicleBox.halfExtents[axis];
        const bMin = obstacle.position[axis] - obstacle.halfExtents[axis];
        const bMax = obstacle.position[axis] + obstacle.halfExtents[axis];

        const pushPos = bMax - aMin;
        const pushNeg = aMax - bMin;

        if (pushPos < pushNeg) {
            fallbackCandidates.push({ push: pushPos, axis, direction: 1.0 });
        } else {
            fallbackCandidates.push({ push: pushNeg, axis, direction: -1.0 });
        }

        const prevMin = previousBox.center[axis] - previousBox.halfExtents[axis];
        const prevMax = previousBox.center[axis] + previousBox.halfExtents[axis];
        const delta = movement[axis];

        if (prevMax <= bMin + eps && delta > eps) {
            directionalCandidates.push({ priority: -delta, push: pushNeg, axis, direction: -1.0 });
        } else if (prevMin >= bMax - eps && delta < -eps) {
            directionalCandidates.push({ priority: -Math.abs(delta), push: pushPos, axis, direction: 1.0 });
        }
    }

    if (directionalCandidates.length > 0) {
        directionalCandidates.sort((a, b) => a.priority - b.priority || a.push - b.push);
        return directionalCandidates[0];
    }

    fallbackCandidates.sort((a, b) => a.push - b.push);
    return fallbackCandidates[0];
}

function _copyServerState(state) {
    return {
        position: new THREE.Vector3(...(state.position || [0, 0, 0])),
        quaternion: new THREE.Quaternion(...(state.rotation || [0, 0, 0, 1])),
        velocity: new THREE.Vector3(...(state.velocity || [0, 0, 0])),
        throttle: state.throttle || 0,
        steerAngle: state.steer_angle || 0,
    };
}

export class LocalVehiclePredictor {
    constructor() {
        this._vehicleDefs = new Map();
        this._obstacles = [];
        this._selectedVehicleId = null;
        this._predicted = null;
        this._authoritative = null;
        this._tmpQuat = new THREE.Quaternion();
        this._tmpVec = new THREE.Vector3();
    }

    registerScene(vehicles, obstacles = []) {
        this._vehicleDefs.clear();
        for (const vehicle of vehicles || []) {
            this.registerVehicle(vehicle);
        }

        this._obstacles = (obstacles || []).map((obstacle) => {
            if (obstacle.type === 'box') {
                const size = obstacle.size || [1, 1, 1];
                return {
                    type: 'box',
                    position: new THREE.Vector3(...(obstacle.position || [0, 0, 0])),
                    halfExtents: new THREE.Vector3(size[0] / 2, size[1] / 2, size[2] / 2),
                };
            }

            if (obstacle.type === 'cylinder') {
                const radius = obstacle.radius || 0.5;
                const height = obstacle.height || 1;
                return {
                    type: 'box',
                    position: new THREE.Vector3(...(obstacle.position || [0, 0, 0])),
                    halfExtents: new THREE.Vector3(radius, height / 2, radius),
                };
            }

            if (obstacle.type === 'sphere') {
                const radius = obstacle.radius || 0.5;
                return {
                    type: 'box',
                    position: new THREE.Vector3(...(obstacle.position || [0, 0, 0])),
                    halfExtents: new THREE.Vector3(radius, radius, radius),
                };
            }

            return null;
        }).filter(Boolean);
    }

    registerVehicle(vehicle) {
        this._vehicleDefs.set(vehicle.id, {
            id: vehicle.id,
            type: vehicle.type,
            config: vehicle.config || {},
        });
    }

    removeVehicle(vehicleId) {
        this._vehicleDefs.delete(vehicleId);
        if (vehicleId === this._selectedVehicleId) {
            this._selectedVehicleId = null;
            this._predicted = null;
            this._authoritative = null;
        }
    }

    setSelectedVehicle(vehicleId) {
        this._selectedVehicleId = vehicleId || null;
        this._predicted = null;
        this._authoritative = null;
    }

    observeServerState(vehicleId, state) {
        if (!vehicleId || vehicleId !== this._selectedVehicleId || !state) {
            return;
        }

        this._authoritative = _copyServerState(state);

        if (!this._predicted) {
            this._predicted = _copyServerState(state);
            return;
        }

        const error = this._predicted.position.distanceTo(this._authoritative.position);
        if (error > 1.0) {
            this._predicted = _copyServerState(state);
            return;
        }

        this._predicted.velocity.lerp(this._authoritative.velocity, 0.4);
        if (typeof state.throttle === 'number') {
            this._predicted.throttle = state.throttle;
        }
        if (typeof state.steer_angle === 'number') {
            this._predicted.steerAngle = state.steer_angle;
        }
    }

    update(dt, actions) {
        if (!this._selectedVehicleId || !this._predicted) {
            return null;
        }

        const vehicle = this._vehicleDefs.get(this._selectedVehicleId);
        if (!vehicle) {
            return null;
        }

        if (vehicle.type === 'drone' || vehicle.type === 'aruco_vehicle') {
            this._predictDrone(vehicle.config, actions || {}, dt);
        } else if (vehicle.type === 'rover') {
            this._predictRover(vehicle.config, actions || {}, dt);
        }

        this._reconcile(dt);

        return {
            position: this._predicted.position,
            quaternion: this._predicted.quaternion,
        };
    }

    _predictDrone(config, actions, dt) {
        const control = config.control || {};
        const maxHorizontalSpeed = control.max_horizontal_speed ?? 3.0;
        const maxVerticalSpeed = control.max_vertical_speed ?? 2.0;
        const maxYawRate = control.max_yaw_rate ?? (Math.PI / 2);
        const responsiveness = control.responsiveness ?? 4.0;
        const verticalResponsiveness = control.vertical_responsiveness ?? 2.0;
        const yawResponsiveness = control.yaw_responsiveness ?? 1.5;
        let yawInput = actions.yaw || 0;
        if ((actions.move_forward || 0) < -0.1) {
            yawInput = -yawInput;
        }

        const forward = _forwardFromQuaternion(this._predicted.quaternion);
        const right = new THREE.Vector3(-forward.z, 0, forward.x);

        const targetVX = (actions.move_forward * forward.x + actions.move_right * right.x) * maxHorizontalSpeed;
        const targetVZ = (actions.move_forward * forward.z + actions.move_right * right.z) * maxHorizontalSpeed;
        const targetVY = (actions.ascend || 0) * maxVerticalSpeed;
        const targetYawRate = -yawInput * maxYawRate;

        const alphaH = Math.min(1.0, responsiveness * dt);
        const alphaV = Math.min(1.0, verticalResponsiveness * dt);
        const alphaYaw = Math.min(1.0, yawResponsiveness * dt);

        this._predicted.velocity.x += (targetVX - this._predicted.velocity.x) * alphaH;
        this._predicted.velocity.y += (targetVY - this._predicted.velocity.y) * alphaV;
        this._predicted.velocity.z += (targetVZ - this._predicted.velocity.z) * alphaH;
        this._predicted.yawRate = (this._predicted.yawRate || 0) + (targetYawRate - (this._predicted.yawRate || 0)) * alphaYaw;

        const previousPosition = this._predicted.position.clone();
        const previousQuaternion = this._predicted.quaternion.clone();
        this._predicted.position.addScaledVector(this._predicted.velocity, dt);
        if (Math.abs(this._predicted.yawRate) > 0.0001) {
            this._tmpQuat.setFromAxisAngle(_WORLD_UP, this._predicted.yawRate * dt);
            this._predicted.quaternion.premultiply(this._tmpQuat).normalize();
        }

        const collisionBoxes = this._getVehicleCollisionBoxes('drone', config);
        this._resolveStaticCollisions(previousPosition, previousQuaternion, collisionBoxes);
    }

    _predictRover(config, actions, dt) {
        const drive = config.drive || {};
        const steering = config.steering || {};

        const maxSpeed = drive.max_speed ?? 2.5;
        const responsiveness = drive.responsiveness ?? 3.0;
        const maxSteerAngle = steering.max_angle ?? (Math.PI / 6);
        const steerResponsiveness = steering.responsiveness ?? 4.0;
        const wheelbase = steering.wheelbase ?? 1.0;

        const alphaSpeed = Math.min(1.0, responsiveness * dt);
        const alphaSteer = Math.min(1.0, steerResponsiveness * dt);

        this._predicted.throttle += ((actions.throttle || 0) - this._predicted.throttle) * alphaSpeed;
        const targetSteerAngle = -(actions.steering || 0) * maxSteerAngle;
        this._predicted.steerAngle += (targetSteerAngle - this._predicted.steerAngle) * alphaSteer;

        const forward = _forwardFromQuaternion(this._predicted.quaternion);
        const currentSpeed = this._predicted.velocity.dot(forward);
        const targetSpeed = (actions.brake || 0) > 0.1 ? 0.0 : this._predicted.throttle * maxSpeed;
        const newSpeed = currentSpeed + (targetSpeed - currentSpeed) * alphaSpeed;

        this._predicted.velocity.set(forward.x * newSpeed, 0, forward.z * newSpeed);
        const previousPosition = this._predicted.position.clone();
        const previousQuaternion = this._predicted.quaternion.clone();
        this._predicted.position.addScaledVector(this._predicted.velocity, dt);

        let yawRate = 0.0;
        if (Math.abs(newSpeed) > 0.05) {
            yawRate = newSpeed * Math.tan(this._predicted.steerAngle) / wheelbase;
        }

        if (Math.abs(yawRate) > 0.0001) {
            this._tmpQuat.setFromAxisAngle(_WORLD_UP, yawRate * dt);
            this._predicted.quaternion.premultiply(this._tmpQuat).normalize();
        }

        const localHalfExtents = this._getVehicleHalfExtents('rover', config);
        const collisionBoxes = this._getVehicleCollisionBoxes('rover', config);
        const worldHalfExtents = _getWorldHalfExtents(localHalfExtents, this._predicted.quaternion);
        this._predicted.position.y = worldHalfExtents.y;
        this._resolveStaticCollisions(previousPosition, previousQuaternion, collisionBoxes);
    }

    _getVehicleHalfExtents(type, config) {
        if (type === 'drone' || type === 'aruco_vehicle') {
            const dim = config.dimensions || [0.5, 0.15, 0.5];
            return new THREE.Vector3(dim[0] / 2, dim[1] / 2, dim[2] / 2);
        }

        const dim = config.collision_dimensions || config.chassis_dimensions || [0.5, 0.25, 0.7];
        return new THREE.Vector3(dim[0] / 2, dim[1] / 2, dim[2] / 2);
    }

    _getVehicleCollisionBoxes(type, config) {
        if (Array.isArray(config.collision_boxes) && config.collision_boxes.length > 0) {
            return config.collision_boxes.map((box) => {
                const center = new THREE.Vector3(...(box.center || [0, 0, 0]));
                const halfExtents = box.half_extents
                    ? new THREE.Vector3(...box.half_extents)
                    : new THREE.Vector3(...(box.dimensions || [1, 1, 1])).multiplyScalar(0.5);
                return { center, halfExtents };
            });
        }

        return [{
            center: new THREE.Vector3(),
            halfExtents: this._getVehicleHalfExtents(type, config),
        }];
    }

    _getWorldCollisionBoxes(localBoxes, position, quaternion) {
        return localBoxes.map((box) => ({
            center: position.clone().add(_rotateVector(quaternion, box.center)),
            localHalfExtents: box.halfExtents.clone(),
            quaternion: quaternion.clone(),
        }));
    }

    _resolveStaticCollisions(previousPosition, previousQuaternion, localBoxes) {
        const skin = 0.002;
        for (let iteration = 0; iteration < 2; iteration++) {
            let resolvedAny = false;
            for (const obstacle of this._obstacles) {
                let minPush = Number.POSITIVE_INFINITY;
                let bestNormal = null;
                const currentBoxes = this._getWorldCollisionBoxes(
                    localBoxes, this._predicted.position, this._predicted.quaternion);

                for (const vehicleBox of currentBoxes) {
                    const resolution = _resolveOrientedBoxAgainstStatic(vehicleBox, obstacle);
                    if (!resolution) {
                        continue;
                    }

                    if (resolution.push < minPush) {
                        minPush = resolution.push;
                        bestNormal = resolution.normal;
                    }
                }

                if (!Number.isFinite(minPush) || !bestNormal) {
                    continue;
                }

                this._predicted.position.addScaledVector(bestNormal, minPush + skin);
                const incoming = this._predicted.velocity.dot(bestNormal);
                if (incoming < 0) {
                    this._predicted.velocity.addScaledVector(bestNormal, -incoming);
                }
                resolvedAny = true;
            }

            if (!resolvedAny) {
                break;
            }
        }
    }

    _aabbOverlap(aPos, aHalf, bPos, bHalf) {
        return !(
            aPos.x + aHalf.x <= bPos.x - bHalf.x ||
            bPos.x + bHalf.x <= aPos.x - aHalf.x ||
            aPos.y + aHalf.y <= bPos.y - bHalf.y ||
            bPos.y + bHalf.y <= aPos.y - aHalf.y ||
            aPos.z + aHalf.z <= bPos.z - bHalf.z ||
            bPos.z + bHalf.z <= aPos.z - aHalf.z
        );
    }

    _reconcile(dt) {
        if (!this._authoritative || !this._predicted) {
            return;
        }

        const error = this._predicted.position.distanceTo(this._authoritative.position);
        if (error > 1.0) {
            this._predicted.position.copy(this._authoritative.position);
            this._predicted.quaternion.copy(this._authoritative.quaternion);
            this._predicted.velocity.copy(this._authoritative.velocity);
            this._predicted.throttle = this._authoritative.throttle;
            this._predicted.steerAngle = this._authoritative.steerAngle;
            return;
        }

        if (error > 0.02) {
            const factor = _clamp01(dt * (6 + error * 12));
            this._predicted.position.lerp(this._authoritative.position, factor);
        }

        const dot = Math.abs(this._predicted.quaternion.dot(this._authoritative.quaternion));
        if (dot < 0.9995) {
            const rotFactor = _clamp01(dt * 10);
            this._predicted.quaternion.slerp(this._authoritative.quaternion, rotFactor);
        }

        this._predicted.velocity.lerp(this._authoritative.velocity, _clamp01(dt * 8));
    }
}