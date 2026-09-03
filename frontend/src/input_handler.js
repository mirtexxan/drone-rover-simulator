/**
 * input_handler.js — Gestione input tastiera.
 * 
 * Cattura i tasti premuti e li converte in azioni per i veicoli.
 * 
 * Mappatura tasti:
 *   W / Freccia Su     → move_forward (drone) / throttle (rover)
 *   S / Freccia Giù    → move_backward / reverse
 *   A / Freccia Sx      → move_left (drone) / steering left (rover)
 *   D / Freccia Dx      → move_right / steering right
 *   Space               → ascend (drone) / brake (rover)
 *   Shift               → descend (drone)
 *   Q                   → yaw left
 *   E                   → yaw right
 *   In freecam:
 *     I/K               → avanti/indietro
 *     J/L               → sinistra/destra
 *     Y/H               → su/giù
 *     U/O               → yaw sinistra/destra
 *   Tab                 → cambia veicolo
 *   C                   → cambia camera
 * 
 * L'input è "continuous": finché il tasto è premuto, l'azione è attiva.
 * Quando il tasto viene rilasciato, l'azione torna a 0.
 */

export class InputHandler {
    constructor() {
        // Set dei tasti attualmente premuti
        this._keysDown = new Set();

        // Callback per eventi singoli (impostati da main.js)
        this.onSwitchVehicle = null;  // Tab premuto
        this.onSwitchCamera = null;   // C premuto
        this.onSwitchFPVCamera = null; // V premuto
        this.onToggleScript = null;   // M premuto

        // ── Listener tastiera ──
        window.addEventListener('keydown', (e) => this._onKeyDown(e));
        window.addEventListener('keyup', (e) => this._onKeyUp(e));

        // Previeni che Tab cambi focus fuori dalla pagina
        window.addEventListener('keydown', (e) => {
            if (e.code === 'Tab') e.preventDefault();
        });
    }

    /**
     * Restituisce le azioni correnti basate sui tasti premuti.
     * Chiamato ogni frame dal render loop.
     * 
     * I valori sono -1.0, 0.0, o 1.0 (digitale, non analogico).
     * Per input analogico futuro (gamepad) basta restituire valori intermedi.
     * 
     * @returns {Object} Azioni nel formato atteso dal backend
     */
    getActions() {
        // ── Movimento avanti/indietro ──
        let forward = 0;
        if (this._isDown('KeyW') || this._isDown('ArrowUp')) forward += 1;
        if (this._isDown('KeyS') || this._isDown('ArrowDown')) forward -= 1;

        // ── Movimento laterale ──
        let right = 0;
        if (this._isDown('KeyD') || this._isDown('ArrowRight')) right += 1;
        if (this._isDown('KeyA') || this._isDown('ArrowLeft')) right -= 1;

        // ── Verticale (drone: su/giù, rover: brake) ──
        let ascend = 0;
        if (this._isDown('Space')) ascend += 1;
        if (this._isDown('ShiftLeft') || this._isDown('ShiftRight')) ascend -= 1;

        // ── Rotazione yaw ──
        let yaw = 0;
        if (this._isDown('KeyE')) yaw += 1;
        if (this._isDown('KeyQ')) yaw -= 1;

        // ── Brake (Space per rover) ──
        let brake = this._isDown('Space') ? 1 : 0;

        // ── Zoom/scale per target ArUco controllabili ──
        let scaleDelta = 0;
        if (this._isDown('Equal') || this._isDown('NumpadAdd')) scaleDelta += 1;
        if (this._isDown('Minus') || this._isDown('NumpadSubtract')) scaleDelta -= 1;

        return {
            // Input per drone
            move_forward: forward,
            move_right: right,
            ascend: ascend,
            yaw: yaw,
            // Input per rover (il backend ignora quelli non pertinenti)
            throttle: forward,
            steering: Math.max(-1, Math.min(1, right + yaw)),
            brake: brake,
            scale_delta: scaleDelta,
        };
    }

    getFreeCameraActions() {
        let forward = 0;
        if (this._isDown('KeyI')) forward -= 1;
        if (this._isDown('KeyK')) forward += 1;

        let right = 0;
        if (this._isDown('KeyL')) right -= 1;
        if (this._isDown('KeyJ')) right += 1;

        let up = 0;
        if (this._isDown('KeyY')) up += 1;
        if (this._isDown('KeyH')) up -= 1;

        let yaw = 0;
        if (this._isDown('KeyO')) yaw -= 1;
        if (this._isDown('KeyU')) yaw += 1;

        return { forward, right, up, yaw };
    }

    clearVehicleControlKeys() {
        const keysToClear = [
            'KeyW', 'KeyA', 'KeyS', 'KeyD',
            'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
            'Space', 'ShiftLeft', 'ShiftRight',
            'KeyQ', 'KeyE',
            'Equal', 'Minus', 'NumpadAdd', 'NumpadSubtract',
        ];
        for (const code of keysToClear) {
            this._keysDown.delete(code);
        }
    }

    /**
     * Controlla se un tasto è attualmente premuto.
     * @param {string} code - Il KeyboardEvent.code (es. 'KeyW', 'Space')
     */
    _isDown(code) {
        return this._keysDown.has(code);
    }

    /**
     * Gestisce il keydown.
     */
    _onKeyDown(event) {
        this._keysDown.add(event.code);

        if (event.repeat) {
            return;
        }

        // ── Eventi singoli (non continui) ──
        switch (event.code) {
            case 'Tab':
                if (this.onSwitchVehicle) this.onSwitchVehicle();
                break;
            case 'KeyC':
                if (this.onSwitchCamera) this.onSwitchCamera();
                break;
            case 'KeyV':
                if (this.onSwitchFPVCamera) this.onSwitchFPVCamera();
                break;
            case 'KeyM':
                if (this.onToggleScript) this.onToggleScript();
                break;
        }
    }

    /**
     * Gestisce il keyup.
     */
    _onKeyUp(event) {
        this._keysDown.delete(event.code);
    }
}
