/**
 * renderer.js — Setup del renderer Three.js.
 * 
 * Responsabilità:
 *   - Crea il WebGLRenderer, la Scene e la Camera principale
 *   - Configura luci di base (ambient + directional)
 *   - Gestisce il resize della finestra
 *   - Fornisce il metodo render() chiamato ogni frame
 * 
 * NON gestisce: oggetti specifici della scena (vedi scene_builder.js),
 * controllo camera (vedi camera_controller.js).
 */

import * as THREE from 'three';

export class Renderer {
    /**
     * @param {HTMLCanvasElement} canvas - Il canvas dove disegnare
     */
    constructor(canvas) {
        // ── Renderer WebGL ──
        this.webglRenderer = new THREE.WebGLRenderer({
            canvas: canvas,
            antialias: true,      // Bordi smussati
            alpha: false,
        });
        this.webglRenderer.setPixelRatio(window.devicePixelRatio);
        this.webglRenderer.setSize(window.innerWidth, window.innerHeight);
        this.webglRenderer.shadowMap.enabled = true;
        this.webglRenderer.shadowMap.type = THREE.PCFSoftShadowMap;

        // Colore di sfondo (cielo)
        this.webglRenderer.setClearColor(0x87CEEB, 1); // Azzurro cielo

        // ── Scena Three.js ──
        this.scene = new THREE.Scene();

        // Nebbia leggera per profondità visiva
        this.scene.fog = new THREE.Fog(0x87CEEB, 40, 80);

        // ── Camera prospettica ──
        this.camera = new THREE.PerspectiveCamera(
            60,                                    // FOV
            window.innerWidth / window.innerHeight, // Aspect ratio
            0.03,                                  // Near plane
            200                                    // Far plane
        );
        // Posizione iniziale: leggermente in alto e indietro
        this.camera.position.set(8, 6, 8);
        this.camera.lookAt(0, 0, 0);

        // ── Luci di default (verranno aggiornate dalla scena) ──
        this._ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
        this.scene.add(this._ambientLight);

        this._directionalLight = new THREE.DirectionalLight(0xffffff, 0.8);
        this._directionalLight.position.set(10, 20, 10);
        this._directionalLight.castShadow = true;
        // Configurazione ombre
        this._directionalLight.shadow.mapSize.width = 2048;
        this._directionalLight.shadow.mapSize.height = 2048;
        this._directionalLight.shadow.camera.near = 0.5;
        this._directionalLight.shadow.camera.far = 80;
        this._directionalLight.shadow.camera.left = -30;
        this._directionalLight.shadow.camera.right = 30;
        this._directionalLight.shadow.camera.top = 30;
        this._directionalLight.shadow.camera.bottom = -30;
        this.scene.add(this._directionalLight);

        this._perf = {
            renderCalls: 0,
            renderMsTotal: 0,
            renderMsMax: 0,
        };

        // ── Resize handler ──
        window.addEventListener('resize', () => this._onResize());
    }

    /**
     * Renderizza un frame.
     * Chiamato ogni frame dal render loop in main.js.
     */
    render() {
        const startedAt = performance.now();
        this.webglRenderer.render(this.scene, this.camera);
        const renderMs = performance.now() - startedAt;
        this._perf.renderCalls += 1;
        this._perf.renderMsTotal += renderMs;
        this._perf.renderMsMax = Math.max(this._perf.renderMsMax, renderMs);
        return renderMs;
    }

    consumePerfSnapshot() {
        const snapshot = {
            renderCalls: this._perf.renderCalls,
            renderMsTotal: this._perf.renderMsTotal,
            renderMsAvg: this._perf.renderCalls > 0 ? this._perf.renderMsTotal / this._perf.renderCalls : 0,
            renderMsMax: this._perf.renderMsMax,
            pixelRatio: this.webglRenderer.getPixelRatio(),
            canvasWidth: this.webglRenderer.domElement.width,
            canvasHeight: this.webglRenderer.domElement.height,
        };
        this._perf.renderCalls = 0;
        this._perf.renderMsTotal = 0;
        this._perf.renderMsMax = 0;
        return snapshot;
    }

    /**
     * Aggiorna la luce ambient dalla configurazione della scena.
     */
    setAmbientLight(color, intensity) {
        if (color) this._ambientLight.color.set(color);
        if (intensity !== undefined) this._ambientLight.intensity = intensity;
    }

    /**
     * Aggiorna la luce direzionale dalla configurazione della scena.
     */
    setDirectionalLight(color, intensity, position) {
        if (color) this._directionalLight.color.set(color);
        if (intensity !== undefined) this._directionalLight.intensity = intensity;
        if (position) this._directionalLight.position.set(...position);
    }

    /**
     * Gestisce il ridimensionamento della finestra.
     */
    _onResize() {
        const w = window.innerWidth;
        const h = window.innerHeight;
        this.camera.aspect = w / h;
        this.camera.updateProjectionMatrix();
        this.webglRenderer.setSize(w, h);
    }
}
