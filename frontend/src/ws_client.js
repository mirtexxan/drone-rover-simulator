/**
 * ws_client.js — Client WebSocket per comunicazione col backend Python.
 * 
 * Gestisce:
 *   - Connessione/riconnessione automatica al server
 *   - Parsing dei messaggi JSON ricevuti
 *   - Routing ai callback appropriati (scene_init, state_update, collision)
 *   - Invio messaggi al server (input, cambio veicolo, etc.)
 * 
 * Riconnessione automatica: se la connessione cade, riprova ogni 2 secondi.
 */

export class WebSocketClient {
    constructor() {
        this._ws = null;
        this._connected = false;
        this._reconnectInterval = 2000; // ms tra tentativi di riconnessione
        this._reconnectTimer = null;
        this._messageCounts = {};
        this._receivedBytes = 0;

        // ── Callback (impostati da main.js) ──
        this.onSceneInit = null;    // Dati iniziali della scena
        this.onSceneVehicleAdded = null;
        this.onSceneVehicleRemoved = null;
        this.onSceneVehicleScriptChanged = null;
        this.onLeadVehicleChanged = null;
        this.onStateUpdate = null;  // Aggiornamento posizioni veicoli
        this.onCollision = null;    // Notifica collisione
        this.onConnect = null;      // Connessione stabilita
        this.onDisconnect = null;   // Connessione persa
    }

    /**
     * Apre la connessione WebSocket al server.
     * L'URL del server viene calcolato automaticamente dalla posizione della pagina.
     */
    connect() {
        // Calcola l'URL WebSocket dalla posizione corrente
        // Se la pagina è su http://localhost:8080, il WS sarà ws://localhost:8080/ws
        const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
        const url = `${protocol}//${window.location.host}/ws`;

        console.log(`[WS] Connessione a ${url}...`);

        this._ws = new WebSocket(url);

        // ── Connessione aperta ──
        this._ws.onopen = () => {
            console.log('[WS] Connesso al server');
            this._connected = true;
            this._clearReconnect();
            if (this.onConnect) this.onConnect();
        };

        // ── Messaggio ricevuto ──
        this._ws.onmessage = (event) => {
            this._handleMessage(event.data);
        };

        // ── Connessione chiusa ──
        this._ws.onclose = () => {
            console.log('[WS] Disconnesso');
            this._connected = false;
            if (this.onDisconnect) this.onDisconnect();
            this._scheduleReconnect();
        };

        // ── Errore ──
        this._ws.onerror = (error) => {
            console.error('[WS] Errore:', error);
        };
    }

    /**
     * Invia un messaggio JSON al server.
     * 
     * @param {Object} message - Oggetto da inviare (verrà serializzato in JSON)
     */
    send(message) {
        if (this._connected && this._ws.readyState === WebSocket.OPEN) {
            this._ws.send(JSON.stringify(message));
        }
    }

    sendDebugNote(note, context = {}) {
        this.send({
            type: 'debug_note',
            data: {
                note,
                ...context,
            }
        });
    }

    sendPerfMetrics(summary, details = {}, context = {}) {
        this.send({
            type: 'perf_metrics',
            data: {
                source: 'frontend',
                label: 'main_app',
                summary,
                details,
                ...context,
            }
        });
    }

    /**
     * Controlla se la connessione è attiva.
     */
    isConnected() {
        return this._connected;
    }

    /**
     * Parsa e smista un messaggio ricevuto dal server.
     * 
     * @param {string} rawData - Stringa JSON dal server
     */
    _handleMessage(rawData) {
        this._receivedBytes += rawData.length;
        let msg;
        try {
            msg = JSON.parse(rawData);
        } catch (e) {
            console.error('[WS] Messaggio non-JSON ricevuto:', rawData.substring(0, 100));
            return;
        }

        this._messageCounts[msg.type] = (this._messageCounts[msg.type] || 0) + 1;

        // Smista in base al tipo di messaggio
        switch (msg.type) {
            case 'scene_init':
                // Scena completa: inviata una volta alla connessione
                if (this.onSceneInit) this.onSceneInit(msg.data);
                break;

            case 'state_update':
                // Aggiornamento posizioni: inviato ~60 volte al secondo
                if (this.onStateUpdate) this.onStateUpdate(msg.data);
                break;

            case 'scene_vehicle_added':
                if (this.onSceneVehicleAdded) this.onSceneVehicleAdded(msg.data);
                break;

            case 'scene_vehicle_removed':
                if (this.onSceneVehicleRemoved) this.onSceneVehicleRemoved(msg.data);
                break;

            case 'scene_vehicle_script_changed':
                if (this.onSceneVehicleScriptChanged) this.onSceneVehicleScriptChanged(msg.data);
                break;

            case 'collision':
                // Notifica collisione
                if (this.onCollision) this.onCollision(msg.data);
                break;

            default:
                console.log(`[WS] Tipo messaggio sconosciuto: ${msg.type}`);
        }
    }

    /**
     * Programma un tentativo di riconnessione.
     */
    _scheduleReconnect() {
        if (this._reconnectTimer) return; // Già programmato
        console.log(`[WS] Riconnessione tra ${this._reconnectInterval / 1000}s...`);
        this._reconnectTimer = setTimeout(() => {
            this._reconnectTimer = null;
            this.connect();
        }, this._reconnectInterval);
    }

    /**
     * Cancella il timer di riconnessione.
     */
    _clearReconnect() {
        if (this._reconnectTimer) {
            clearTimeout(this._reconnectTimer);
            this._reconnectTimer = null;
        }
    }

    consumePerfSnapshot() {
        const snapshot = {
            connected: this._connected,
            receivedBytes: this._receivedBytes,
            messageCounts: { ...this._messageCounts },
        };
        this._receivedBytes = 0;
        this._messageCounts = {};
        return snapshot;
    }
}
