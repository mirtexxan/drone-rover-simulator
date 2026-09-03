/**
 * hud.js — HUD (Head-Up Display) overlay.
 * 
 * Mostra informazioni in overlay sopra il viewport 3D:
 *   - Veicolo selezionato
 *   - Posizione corrente
 *   - Velocità
 *   - Modalità camera
 *   - FPS
 *   - Stato connessione
 * 
 * Tutto tramite DOM (no canvas 2D): semplice e CSS-stylabile.
 * 
 * HOOK per espansione futura:
 *   - Pannello configurazione laterale
 *   - Minimap
 *   - Log eventi/collisioni
 */

export class HUD {
    constructor() {
        // ── Riferimenti agli elementi DOM ──
        this._vehicleEl = document.getElementById('hud-vehicle');
        this._positionEl = document.getElementById('hud-position');
        this._speedEl = document.getElementById('hud-speed');
        this._scriptEl = document.getElementById('hud-script');
        this._visionEl = document.getElementById('hud-vision');
        this._cameraEl = document.getElementById('hud-camera');
        this._fpsEl = document.getElementById('hud-fps');
        this._versionEl = document.getElementById('hud-version');
        this._connectionEl = document.getElementById('connection-status');
        this._eventToastEl = document.getElementById('hud-event-toast');

        // ── Contatori FPS ──
        this._frameCount = 0;
        this._lastFpsUpdate = performance.now();
        this._currentFps = 0;
        this._eventToastTimer = null;
    }

    /**
     * Aggiorna le informazioni del veicolo selezionato.
     * 
     * @param {string} vehicleId - ID del veicolo
     * @param {Object} state - Stato corrente { position, rotation, ... }
     */
    updateVehicleInfo(vehicleId, state) {
        if (this._vehicleEl) {
            this._vehicleEl.textContent = `Veicolo: ${vehicleId}`;
        }

        if (this._positionEl && state.position) {
            const p = state.position;
            this._positionEl.textContent = 
                `Pos: X=${p[0].toFixed(1)} Y=${p[1].toFixed(1)} Z=${p[2].toFixed(1)}`;
        }

        // Velocità (calcolata come modulo del vettore, se disponibile)
        if (this._speedEl && state.position) {
            // La velocità la calcoleremo dal delta posizione in futuro
            // Per ora mostriamo throttle/thrust se disponibile
            if (state.rotors) {
                const avgThrust = state.rotors.reduce((a, b) => a + b, 0) / state.rotors.length;
                this._speedEl.textContent = `Spinta: ${avgThrust.toFixed(1)} N`;
            } else if (state.throttle !== undefined) {
                this._speedEl.textContent = `Throttle: ${(state.throttle * 100).toFixed(0)}%`;
            }
        }

        if (this._scriptEl) {
            if (!state.has_script) {
                this._scriptEl.textContent = 'Script: nessuno';
                this._scriptEl.className = 'hud-script-none';
            } else if (state.script_enabled) {
                this._scriptEl.textContent = 'Script: attivo [M]';
                this._scriptEl.className = 'hud-script-active';
            } else {
                this._scriptEl.textContent = 'Script: sospeso [M]';
                this._scriptEl.className = 'hud-script-inactive';
            }
        }
    }

    updateVisionStatus(status) {
        if (!this._visionEl) {
            return;
        }

        const mode = status?.mode || 'off';
        const rawInfo = status?.rawInfo || '';
        if (mode === 'active') {
            const count = Number(status?.detectionCount || 0);
            const cameraId = status?.cameraId || '-';
            const processor = status?.processor || 'script_cv';
            this._visionEl.textContent = `Vision: ${processor} su ${cameraId} · ${count} detection${count === 1 ? '' : 's'}${rawInfo ? ` · ${rawInfo}` : ''}`;
            this._visionEl.className = 'hud-vision-active';
            return;
        }

        if (mode === 'idle') {
            const cameraId = status?.cameraId || '-';
            this._visionEl.textContent = `Vision: attiva su ${cameraId} · nessun marker visibile${rawInfo ? ` · ${rawInfo}` : ''}`;
            this._visionEl.className = 'hud-vision-idle';
            return;
        }

        this._visionEl.textContent = 'Vision: off';
        this._visionEl.className = 'hud-vision-off';
    }

    /**
     * Aggiorna la modalità camera visualizzata.
     * 
     * @param {string} mode - 'follow' o 'fpv'
     */
    setCameraMode(mode) {
        const labels = {
            'follow': 'Segui',
            'fpv': 'Prima Persona',
        };
        if (this._cameraEl) {
            this._cameraEl.textContent = `Camera: ${labels[mode] || mode}`;
        }
    }

    setVersion(version) {
        if (this._versionEl) {
            this._versionEl.textContent = `Versione UI: ${version}`;
        }
    }

    /**
     * Aggiorna lo stato di connessione.
     * 
     * @param {boolean} connected 
     */
    setConnectionStatus(connected) {
        if (this._connectionEl) {
            if (connected) {
                this._connectionEl.textContent = 'Connesso';
                this._connectionEl.className = 'connected';
            } else {
                this._connectionEl.textContent = 'Disconnesso';
                this._connectionEl.className = 'disconnected';
            }
        }
    }

    /**
     * Aggiorna il contatore FPS.
     * Chiamato ogni frame dal render loop.
     */
    updateFPS() {
        this._frameCount++;
        const now = performance.now();
        const elapsed = now - this._lastFpsUpdate;

        // Aggiorna il display FPS ogni secondo
        if (elapsed >= 1000) {
            this._currentFps = Math.round(this._frameCount * 1000 / elapsed);
            this._frameCount = 0;
            this._lastFpsUpdate = now;

            if (this._fpsEl) {
                this._fpsEl.textContent = `FPS: ${this._currentFps}`;
            }
        }
    }

    // ─────────────────────────────────────────────────────────────
    // HOOK per espansione futura
    // ─────────────────────────────────────────────────────────────

    /**
     * Placeholder per futuro pannello configurazione.
     * @param {Object} config - Configurazione da mostrare nel pannello
     */
    // showConfigPanel(config) { /* TODO: implementare GUI config */ }

    /**
     * Placeholder per futuro log eventi.
     * @param {string} message - Messaggio da aggiungere al log
     */
    // addLogMessage(message) { /* TODO: implementare log overlay */ }

    showEventMessage(message, tone = 'warning') {
        if (!this._eventToastEl || !message) {
            return;
        }

        this._eventToastEl.textContent = message;
        this._eventToastEl.className = `hud-event-toast visible ${tone}`;

        if (this._eventToastTimer) {
            clearTimeout(this._eventToastTimer);
        }
        this._eventToastTimer = setTimeout(() => {
            if (this._eventToastEl) {
                this._eventToastEl.className = 'hud-event-toast';
            }
            this._eventToastTimer = null;
        }, 2600);
    }

    /**
     * Placeholder per futura minimap.
     * @param {Object} sceneState - Stato della scena per la minimap
     */
    // updateMinimap(sceneState) { /* TODO: implementare minimap */ }
}
