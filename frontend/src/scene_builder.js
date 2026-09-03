/**
 * scene_builder.js — Costruisce oggetti 3D dallo stato del backend.
 * 
 * Questo modulo è il "ponte" tra il protocollo WebSocket e Three.js.
 * 
 * Responsabilità:
 *   - Riceve scene_init → crea terreno, ostacoli, veicoli come mesh Three.js
 *   - Riceve state_update → aggiorna posizioni e rotazioni dei veicoli
 * 
 * Ogni tipo di oggetto (box, sphere, drone, rover) viene costruito
 * con geometrie semplici di Three.js. Nessun modello 3D esterno per ora.
 */

import * as THREE from 'three';

export class SceneBuilder {
    /**
     * @param {THREE.Scene} scene - La scena Three.js dove aggiungere gli oggetti
     */
    constructor(scene, options = {}) {
        this._scene = scene;
        this._showDebugVectors = options.showDebugVectors !== false;
        this._textureLoader = new THREE.TextureLoader();
        this._textureCache = {};

        // Registry degli oggetti creati: { entity_id: THREE.Object3D }
        // Usato per aggiornare le posizioni nei frame successivi
        this._objects = {};

        // Dati di configurazione dei veicoli (per rotori, ruote, etc.)
        this._vehicleConfigs = {};
        this._obstacleIds = new Set();
        this._staticObjects = [];

        // Stato target per interpolazione smooth
        this._targetStates = {};
        this._tempVec = new THREE.Vector3();
        this._tempQuat = new THREE.Quaternion();
        this._tempVecB = new THREE.Vector3();
    }

    // ─────────────────────────────────────────────────────────────
    // Inizializzazione scena completa
    // ─────────────────────────────────────────────────────────────

    /**
     * Costruisce l'intera scena 3D dai dati ricevuti dal server.
     * Chiamato UNA VOLTA quando il client si connette.
     * 
     * @param {Object} data - Dati scene_init dal server
     */
    buildScene(data) {
        // Pulisci eventuale scena precedente
        this._clearScene();

        // ── Terreno ──
        this._buildGround(data.ground || {});

        // ── Ostacoli ──
        for (const obs of (data.obstacles || [])) {
            this._buildObstacle(obs);
        }

        // ── Veicoli ──
        for (const veh of (data.vehicles || [])) {
            this._buildVehicle(veh);
        }

        // ── Marker ArUco ──
        for (const marker of (data.aruco_markers || [])) {
            this._buildArucoMarker(marker);
        }

        console.log(`[SceneBuilder] Scena costruita: ${Object.keys(this._objects).length} oggetti`);
    }

    addVehicle(vehicleData) {
        this._buildVehicle(vehicleData);
        this._targetStates[vehicleData.id] = {
            position: vehicleData.position,
            rotation: vehicleData.rotation,
        };
    }

    removeObject(id) {
        const obj = this._objects[id];
        if (!obj) {
            return;
        }
        if (obj.userData.trackingArrow) {
            this._scene.remove(obj.userData.trackingArrow);
            obj.userData.trackingArrow.line.geometry.dispose();
            obj.userData.trackingArrow.line.material.dispose();
            obj.userData.trackingArrow.cone.geometry.dispose();
            obj.userData.trackingArrow.cone.material.dispose();
        }
        if (obj.parent) {
            obj.parent.remove(obj);
        }
        obj.traverse((child) => {
            if (child.geometry) child.geometry.dispose();
            if (child.material) {
                if (Array.isArray(child.material)) {
                    child.material.forEach((material) => material.dispose());
                } else {
                    child.material.dispose();
                }
            }
        });
        delete this._objects[id];
        delete this._vehicleConfigs[id];
        delete this._targetStates[id];
        this._obstacleIds.delete(id);
    }

    _getTexture(path) {
        if (!this._textureCache[path]) {
            const texture = this._textureLoader.load(path);
            texture.colorSpace = THREE.SRGBColorSpace;
            if (path.includes('/static/aruco/')) {
                texture.generateMipmaps = false;
                texture.minFilter = THREE.NearestFilter;
                texture.magFilter = THREE.NearestFilter;
                texture.needsUpdate = true;
            }
            this._textureCache[path] = texture;
        }
        return this._textureCache[path];
    }

    // ─────────────────────────────────────────────────────────────
    // Costruzione terreno
    // ─────────────────────────────────────────────────────────────

    /**
     * Crea il terreno (piano orizzontale con griglia opzionale).
     */
    _buildGround(cfg) {
        const width = cfg.width || 50;
        const depth = cfg.depth || 50;
        const color = cfg.color || '#4a7c59';

        // Piano del terreno
        const geometry = new THREE.PlaneGeometry(width, depth);
        const material = new THREE.MeshStandardMaterial({
            color: color,
            roughness: 0.9,
            metalness: 0.0,
        });
        const ground = new THREE.Mesh(geometry, material);
        ground.rotation.x = -Math.PI / 2; // Piano orizzontale (XZ)
        ground.position.y = 0;
        ground.receiveShadow = true;
        this._scene.add(ground);
        this._staticObjects.push(ground);

        // Griglia sovrapposta per orientamento visivo
        if (cfg.grid !== false) {
            const gridColor = cfg.grid_color || '#3a6c49';
            const gridHelper = new THREE.GridHelper(width, width / 2, gridColor, gridColor);
            gridHelper.position.y = 0.01; // Appena sopra il terreno per evitare z-fighting
            gridHelper.material.opacity = 0.3;
            gridHelper.material.transparent = true;
            this._scene.add(gridHelper);
            this._staticObjects.push(gridHelper);
        }
    }

    // ─────────────────────────────────────────────────────────────
    // Costruzione ostacoli
    // ─────────────────────────────────────────────────────────────

    /**
     * Crea un ostacolo statico dalla sua configurazione.
     * Supporta: box, cylinder, sphere.
     */
    _buildObstacle(cfg) {
        const id = cfg.id;
        const type = cfg.type;
        const position = cfg.position || [0, 0, 0];
        const color = cfg.color || '#888888';

        let mesh;

        switch (type) {
            case 'box': {
                const size = cfg.size || [1, 1, 1];
                const geometry = new THREE.BoxGeometry(size[0], size[1], size[2]);
                const material = new THREE.MeshStandardMaterial({
                    color: color,
                    roughness: 0.7,
                });
                mesh = new THREE.Mesh(geometry, material);
                break;
            }
            case 'cylinder': {
                const radius = cfg.radius || 0.5;
                const height = cfg.height || 1;
                const geometry = new THREE.CylinderGeometry(radius, radius, height, 16);
                const material = new THREE.MeshStandardMaterial({
                    color: color,
                    roughness: 0.7,
                });
                mesh = new THREE.Mesh(geometry, material);
                break;
            }
            case 'sphere': {
                const radius = cfg.radius || 0.5;
                const geometry = new THREE.SphereGeometry(radius, 16, 16);
                const material = new THREE.MeshStandardMaterial({
                    color: color,
                    roughness: 0.7,
                });
                mesh = new THREE.Mesh(geometry, material);
                break;
            }
            default:
                console.warn(`[SceneBuilder] Tipo ostacolo sconosciuto: ${type}`);
                return;
        }

        mesh.position.set(position[0], position[1], position[2]);
        mesh.visible = cfg.visible !== false;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        this._scene.add(mesh);
        this._objects[id] = mesh;
        this._obstacleIds.add(id);
    }

    // ─────────────────────────────────────────────────────────────
    // Costruzione veicoli
    // ─────────────────────────────────────────────────────────────

    /**
     * Crea un veicolo 3D dalla sua configurazione.
     * Smista a _buildDrone() o _buildRover() in base al tipo.
     */
    _buildVehicle(cfg) {
        const type = cfg.type;
        this._vehicleConfigs[cfg.id] = cfg.config || {};

        switch (type) {
            case 'drone':
                this._buildDrone(cfg);
                break;
            case 'rover':
                this._buildRover(cfg);
                break;
            case 'aruco_vehicle':
                this._buildArucoVehicle(cfg);
                break;
            default:
                console.warn(`[SceneBuilder] Tipo veicolo sconosciuto: ${type}`);
        }
    }

    _buildArucoVehicle(cfg) {
        const id = cfg.id;
        const config = cfg.config || {};
        const position = cfg.position || [0, 2, 0];
        const dimensions = config.dimensions || [0.35, 0.08, 0.35];
        const markerSize = config.marker_size || [0.8, 0.8];
        const markerScale = config.marker_scale || 1.0;
        const frameColor = config.frame_color || '#202020';
        const texturePath = config.texture_path || `/static/aruco/${config.aruco_id || 0}.png`;

        const group = new THREE.Group();
        group.name = id;

        const coreGeom = new THREE.BoxGeometry(dimensions[0], dimensions[1], dimensions[2]);
        const coreMat = new THREE.MeshStandardMaterial({
            color: frameColor,
            roughness: 0.6,
            metalness: 0.15,
        });
        const core = new THREE.Mesh(coreGeom, coreMat);
        core.castShadow = true;
        group.add(core);

        const markerPlanes = this._createArucoPlanes({
            width: markerSize[0],
            height: markerSize[1],
            texturePath,
            doubleSided: config.double_sided !== false,
            scale: markerScale,
        });
        const frontPlane = markerPlanes.front;
        frontPlane.position.set(0, 0, -dimensions[2] * 0.5 - 0.02);
        group.add(frontPlane);
        if (markerPlanes.back) {
            markerPlanes.back.position.set(0, 0, dimensions[2] * 0.5 + 0.02);
            group.add(markerPlanes.back);
        }

        group.userData.markerPlanes = markerPlanes.back
            ? [frontPlane, markerPlanes.back]
            : [frontPlane];
        group.position.set(position[0], position[1], position[2]);
        if (cfg.rotation) {
            group.quaternion.set(cfg.rotation[0], cfg.rotation[1], cfg.rotation[2], cfg.rotation[3]);
        }
        this._scene.add(group);
        this._objects[id] = group;
    }

    _buildArucoMarker(cfg) {
        const id = cfg.id;
        const size = cfg.size || [0.6, 0.6];
        const texturePath = cfg.texture_path || `/static/aruco/${cfg.aruco_id || 0}.png`;
        const markerPlanes = this._createArucoPlanes({
            width: size[0],
            height: size[1],
            texturePath,
            doubleSided: cfg.double_sided !== false,
            scale: 1.0,
        });
        const marker = new THREE.Group();
        marker.name = id;
        marker.add(markerPlanes.front);
        if (markerPlanes.back) {
            marker.add(markerPlanes.back);
        }
        marker.userData.aruco = {
            id: cfg.aruco_id,
            attachTo: cfg.attach_to || null,
        };

        if (cfg.attach_to) {
            const parent = this._objects[cfg.attach_to];
            if (!parent) {
                console.warn(`[SceneBuilder] Marker ArUco ${id} agganciato a veicolo inesistente: ${cfg.attach_to}`);
                marker.traverse((child) => {
                    if (child.geometry) child.geometry.dispose();
                    if (child.material) child.material.dispose();
                });
                return;
            }
            const mount = cfg.mount || {};
            const mountPosition = mount.position || [0, 0, 0];
            const mountRotation = mount.rotation || [0, 0, 0, 1];
            marker.position.set(mountPosition[0], mountPosition[1], mountPosition[2]);
            marker.quaternion.set(mountRotation[0], mountRotation[1], mountRotation[2], mountRotation[3]);
            parent.add(marker);
        } else {
            const position = cfg.position || [0, 0, 0];
            const rotation = cfg.rotation || [0, 0, 0, 1];
            marker.position.set(position[0], position[1], position[2]);
            marker.quaternion.set(rotation[0], rotation[1], rotation[2], rotation[3]);
            this._scene.add(marker);
            this._targetStates[id] = {
                position,
                rotation,
            };
        }

        this._objects[id] = marker;
    }

    _createArucoPlanes({ width, height, texturePath, doubleSided = true, scale = 1.0 }) {
        const geometry = new THREE.PlaneGeometry(width, height);
        const buildPlane = () => {
            const material = new THREE.MeshBasicMaterial({
                map: this._getTexture(texturePath),
                side: THREE.FrontSide,
                transparent: false,
                toneMapped: false,
            });
            const plane = new THREE.Mesh(geometry, material);
            plane.scale.setScalar(scale);
            plane.castShadow = false;
            plane.receiveShadow = false;
            return plane;
        };

        const front = buildPlane();
        front.position.z = 0.001;

        let back = null;
        if (doubleSided) {
            back = buildPlane();
            back.rotation.y = Math.PI;
            back.position.z = -0.001;
        }

        return { front, back };
    }

    /**
     * Costruisce il modello 3D del drone.
     * 
     * Struttura (geometrie semplici):
     *   - Corpo centrale (box piatto)
     *   - 4 bracci (box sottili che vanno verso i rotori)
     *   - 4 dischi rotori (cylinder piatti)
     */
    _buildDrone(cfg) {
        const id = cfg.id;
        const config = cfg.config || {};
        const position = cfg.position || [0, 2, 0];

        const dim = config.dimensions || [0.4, 0.1, 0.4];
        const bodyColor = config.body_color || '#2288cc';
        const rotorColor = config.rotor_color || '#333333';
        const rotorRadius = config.rotor_radius || 0.08;
        const rotorPositions = config.rotor_positions || [
            [0.15, 0.02, 0.15], [-0.15, 0.02, 0.15],
            [-0.15, 0.02, -0.15], [0.15, 0.02, -0.15]
        ];

        // Gruppo che contiene tutte le parti del drone
        const droneGroup = new THREE.Group();
        droneGroup.name = id;

        // ── Corpo centrale ──
        const bodyGeom = new THREE.BoxGeometry(dim[0] * 0.4, dim[1], dim[2] * 0.4);
        const bodyMat = new THREE.MeshStandardMaterial({
            color: bodyColor,
            roughness: 0.3,
            metalness: 0.5,
        });
        const body = new THREE.Mesh(bodyGeom, bodyMat);
        body.castShadow = true;
        droneGroup.add(body);

        // ── Bracci (dal centro ai rotori) ──
        const armMat = new THREE.MeshStandardMaterial({
            color: bodyColor,
            roughness: 0.5,
        });
        for (const rp of rotorPositions) {
            const length = Math.sqrt(rp[0] * rp[0] + rp[2] * rp[2]);
            const armGeom = new THREE.BoxGeometry(length, dim[1] * 0.3, 0.02);
            const arm = new THREE.Mesh(armGeom, armMat);
            const angle = Math.atan2(rp[2], rp[0]);
            arm.rotation.y = -angle;
            arm.position.set(rp[0] / 2, rp[1], rp[2] / 2);
            arm.castShadow = true;
            droneGroup.add(arm);
        }

        // ── Rotori (dischi) ──
        const rotorGeom = new THREE.CylinderGeometry(rotorRadius, rotorRadius, 0.01, 16);
        const rotorMat = new THREE.MeshStandardMaterial({
            color: rotorColor,
            roughness: 0.5,
            transparent: true,
            opacity: 0.7,
        });

        const rotorMeshes = [];
        for (const rp of rotorPositions) {
            const rotor = new THREE.Mesh(rotorGeom, rotorMat);
            rotor.position.set(rp[0], rp[1] + dim[1] * 0.5, rp[2]);
            rotor.castShadow = true;
            droneGroup.add(rotor);
            rotorMeshes.push(rotor);
        }

        // Salva riferimenti ai rotori per animazione
        droneGroup.userData.rotors = rotorMeshes;

        // Posizione iniziale
        droneGroup.position.set(position[0], position[1], position[2]);

        droneGroup.castShadow = true;
        this._scene.add(droneGroup);
        this._objects[id] = droneGroup;
    }

    /**
     * Costruisce il modello 3D del rover.
     * 
     * Struttura:
     *   - Chassis (box)
     *   - 4 ruote (cylinder ruotati di 90°)
     */
    _buildRover(cfg) {
        const id = cfg.id;
        const config = cfg.config || {};
        const position = cfg.position || [0, 0.3, 0];

        const chassisDim = config.chassis_dimensions || [0.6, 0.2, 0.4];
        const chassisColor = config.chassis_color || '#cc6622';
        const wheelRadius = config.wheel_radius || 0.08;
        const wheelWidth = config.wheel_width || 0.05;
        const wheelColor = config.wheel_color || '#222222';
        const wheelPositions = config.wheel_positions || [
            [0.25, -0.05, 0.2], [0.25, -0.05, -0.2],
            [-0.25, -0.05, 0.2], [-0.25, -0.05, -0.2]
        ];

        // Gruppo che contiene tutte le parti del rover
        const roverGroup = new THREE.Group();
        roverGroup.name = id;

        // ── Chassis ──
        const chassisGeom = new THREE.BoxGeometry(chassisDim[0], chassisDim[1], chassisDim[2]);
        const chassisMat = new THREE.MeshStandardMaterial({
            color: chassisColor,
            roughness: 0.6,
            metalness: 0.3,
        });
        const chassis = new THREE.Mesh(chassisGeom, chassisMat);
        chassis.castShadow = true;
        roverGroup.add(chassis);

        // ── Ruote (più grandi e visibili) ──
        const wheelGeom = new THREE.CylinderGeometry(wheelRadius, wheelRadius, wheelWidth, 16);
        const wheelMat = new THREE.MeshStandardMaterial({
            color: wheelColor,
            roughness: 0.8,
        });

        const wheelMeshes = [];
        const steerPivots = [];  // Pivot groups per le ruote sterzanti
        for (let wi = 0; wi < wheelPositions.length; wi++) {
            const wp = wheelPositions[wi];
            const wheel = new THREE.Mesh(wheelGeom, wheelMat);
            wheel.rotation.z = Math.PI / 2;
            wheel.castShadow = true;

            // Le prime 2 ruote (Z negativo = davanti) sono sterzanti
            const isFront = wp[2] < 0;
            if (isFront) {
                const pivot = new THREE.Group();
                pivot.position.set(wp[0], wp[1], wp[2]);
                pivot.add(wheel);
                roverGroup.add(pivot);
                steerPivots.push(pivot);
            } else {
                wheel.position.set(wp[0], wp[1], wp[2]);
                roverGroup.add(wheel);
            }
            wheelMeshes.push(wheel);
        }

        // Salva riferimenti per animazione
        roverGroup.userData.wheels = wheelMeshes;
        roverGroup.userData.steerPivots = steerPivots;

        if (this._showDebugVectors) {
            const trackingArrow = new THREE.ArrowHelper(
                new THREE.Vector3(1, 0, 0),
                new THREE.Vector3(position[0], position[1] + 0.35, position[2]),
                1,
                0x66e2ff,
                0.32,
                0.18,
            );
            trackingArrow.visible = false;
            roverGroup.userData.trackingArrow = trackingArrow;
            this._scene.add(trackingArrow);
        }

        // Posizione iniziale
        roverGroup.position.set(position[0], position[1], position[2]);

        roverGroup.castShadow = true;
        this._scene.add(roverGroup);
        this._objects[id] = roverGroup;
    }

    // ─────────────────────────────────────────────────────────────
    // Aggiornamento stato veicoli (ogni frame)
    // ─────────────────────────────────────────────────────────────

    /**
     * Aggiorna posizioni e rotazioni dei veicoli dai dati del backend.
     * Chiamato ad ogni state_update (~60Hz).
     * 
     * @param {Object} vehiclesData - { vehicle_id: { position, rotation, ... } }
     */
    updateVehicles(vehiclesData) {
        for (const [id, state] of Object.entries(vehiclesData)) {
            const obj = this._objects[id];
            if (!obj) continue;
            this._targetStates[id] = state;
        }
    }

    updateDynamicEntities(entitiesData) {
        for (const [id, state] of Object.entries(entitiesData || {})) {
            const obj = this._objects[id];
            if (!obj) continue;
            this._targetStates[id] = {
                ...(this._targetStates[id] || {}),
                ...state,
            };
        }
    }

    /**
     * Interpola posizioni/rotazioni dei veicoli verso lo stato target.
     * Chiamato ogni render frame per movimento fluido.
     * @param {number} dt - Delta time in secondi
     */
    interpolate(dt, skipVehicleId = null) {
        // Moderate smoothing: enough to hide websocket timing noise without
        // making movement feel excessively delayed.
        const posFactor = Math.min(1.0, 1 - Math.exp(-30 * dt));
        const rotFactor = Math.min(1.0, 1 - Math.exp(-24 * dt));

        for (const [id, state] of Object.entries(this._targetStates)) {
            const obj = this._objects[id];
            if (!obj) continue;

            if (state.position && id !== skipVehicleId) {
                this._tempVec.set(state.position[0], state.position[1], state.position[2]);
                obj.position.lerp(this._tempVec, posFactor);
            }

            if (state.rotation && id !== skipVehicleId) {
                this._tempQuat.set(
                    state.rotation[0], state.rotation[1],
                    state.rotation[2], state.rotation[3]
                );
                obj.quaternion.slerp(this._tempQuat, rotFactor);
            }

            if (obj.userData.rotors && state.rotors) {
                for (let i = 0; i < obj.userData.rotors.length; i++) {
                    obj.userData.rotors[i].rotation.y += (state.rotors[i] || 0) * 0.5;
                }
            }

            if (obj.userData.wheels && state.wheel_rotations) {
                for (let i = 0; i < obj.userData.wheels.length; i++) {
                    obj.userData.wheels[i].rotation.x = state.wheel_rotations[i] || 0;
                }
            }

            if (obj.userData.markerPlanes && state.marker_scale !== undefined) {
                for (const plane of obj.userData.markerPlanes) {
                    plane.scale.setScalar(state.marker_scale);
                }
            }

            // Sterzo visuale per ruote anteriori
            if (obj.userData.steerPivots && state.steer_angle !== undefined) {
                for (const pivot of obj.userData.steerPivots) {
                    pivot.rotation.y = state.steer_angle;
                }
            }

            this._updateTrackingArrow(obj, state);
        }
    }

    _updateTrackingArrow(obj, state) {
        const arrow = obj.userData.trackingArrow;
        if (!arrow) {
            return;
        }

        const debugVector = state?.debug_vector;
        if (!debugVector?.active || !Array.isArray(debugVector.vector)) {
            arrow.visible = false;
            return;
        }

        this._tempVec.set(debugVector.vector[0], debugVector.vector[1], debugVector.vector[2]);
        if (debugVector.frame === 'local') {
            this._tempVec.applyQuaternion(obj.quaternion);
        }
        const length = this._tempVec.length();
        if (length < 1e-4) {
            arrow.visible = false;
            return;
        }

        this._tempVec.normalize();
        this._tempVecB.copy(obj.position);
        this._tempVecB.y += 0.35;
        arrow.position.copy(this._tempVecB);
        arrow.setDirection(this._tempVec);
        arrow.setLength(Math.max(0.6, length), 0.32, 0.18);
        arrow.setColor(new THREE.Color(
            debugVector.source_camera === 'up_cam' ? '#ffd166' : '#66e2ff'
        ));
        arrow.visible = true;
    }

    // ─────────────────────────────────────────────────────────────
    // Utility
    // ─────────────────────────────────────────────────────────────

    /**
     * Mostra/nasconde un veicolo (usato in FPV per non vedere il modello).
     */
    setVehicleVisibility(id, visible) {
        const obj = this._objects[id];
        if (obj) obj.visible = visible;
    }

    /**
     * Rimuove tutti gli oggetti creati dalla scena.
     */
    _clearScene() {
        this._targetStates = {};
        this._obstacleIds.clear();
        for (const obj of this._staticObjects) {
            this._scene.remove(obj);
            if (obj.geometry) obj.geometry.dispose();
            if (obj.material) {
                if (Array.isArray(obj.material)) {
                    obj.material.forEach((material) => material.dispose());
                } else {
                    obj.material.dispose();
                }
            }
        }
        this._staticObjects = [];
        for (const [id, obj] of Object.entries(this._objects)) {
            if (obj.userData.trackingArrow) {
                this._scene.remove(obj.userData.trackingArrow);
                obj.userData.trackingArrow.line.geometry.dispose();
                obj.userData.trackingArrow.line.material.dispose();
                obj.userData.trackingArrow.cone.geometry.dispose();
                obj.userData.trackingArrow.cone.material.dispose();
            }
            if (obj.parent) {
                obj.parent.remove(obj);
            }
            // Libera risorse GPU
            obj.traverse((child) => {
                if (child.geometry) child.geometry.dispose();
                if (child.material) {
                    if (Array.isArray(child.material)) {
                        child.material.forEach(m => m.dispose());
                    } else {
                        child.material.dispose();
                    }
                }
            });
        }
        this._objects = {};
        this._vehicleConfigs = {};
        this._textureCache = {};
    }

    /**
     * Restituisce un oggetto Three.js per ID.
     */
    getObject(id) {
        return this._objects[id] || null;
    }

    /**
     * Restituisce posizione e quaternione interpolati di un veicolo.
     * Usato dalla camera per tracciare la posizione reale del mesh.
     */
    getVehicleTransform(id) {
        const obj = this._objects[id];
        if (!obj) return null;
        return { position: obj.position, quaternion: obj.quaternion };
    }

    getObstacleObjects() {
        return Array.from(this._obstacleIds)
            .map((id) => this._objects[id])
            .filter(Boolean);
    }

    getVehicleConfig(id) {
        return this._vehicleConfigs[id] || null;
    }

    applyVehicleTransform(id, position, quaternion) {
        const obj = this._objects[id];
        if (!obj) return;
        obj.position.copy(position);
        obj.quaternion.copy(quaternion);
        this._updateTrackingArrow(obj, this._targetStates[id]);
    }
}
