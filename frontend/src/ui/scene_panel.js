export class ScenePanel {
    constructor({ debugMode = false } = {}) {
        this._debugMode = debugMode;
        this._toggleButton = document.getElementById('hud-panel-toggle');
        this._panel = document.getElementById('scene-panel');
        this._sceneTitleEl = document.getElementById('scene-panel-scene-title');
        this._sceneDescriptionEl = document.getElementById('scene-panel-scene-description');
        this._sceneSelectEl = document.getElementById('scene-panel-scene-select');
        this._loadSceneButton = document.getElementById('scene-panel-load-scene');
        this._templateListEl = document.getElementById('scene-panel-template-list');
        this._vehicleListEl = document.getElementById('scene-panel-vehicle-list');
        this._debugSectionEl = document.getElementById('scene-panel-debug-note-section');
        this._debugInputEl = document.getElementById('scene-panel-debug-note-input');
        this._debugSendButtonEl = document.getElementById('scene-panel-debug-note-send');
        this._debugStatusEl = document.getElementById('scene-panel-debug-note-status');

        this.onLoadScene = null;
        this.onAddVehicle = null;
        this.onRemoveVehicle = null;
        this.onToggleVehicleScript = null;
        this.onSendDebugNote = null;

        if (this._debugSectionEl) {
            this._debugSectionEl.hidden = !this._debugMode;
        }

        this._toggleButton?.addEventListener('click', () => this.toggle());
        this._loadSceneButton?.addEventListener('click', () => {
            if (this.onLoadScene && this._sceneSelectEl?.value) {
                this.onLoadScene(this._sceneSelectEl.value);
            }
        });
        this._debugSendButtonEl?.addEventListener('click', () => {
            const note = this._debugInputEl?.value?.trim() || '';
            if (!note) {
                this.setDebugStatus('Inserisci una nota prima di inviarla.', 'error');
                return;
            }
            if (this.onSendDebugNote) {
                this.onSendDebugNote(note);
                if (this._debugInputEl) {
                    this._debugInputEl.value = '';
                }
            }
        });
    }

    toggle(forceOpen = null) {
        if (!this._panel) {
            return;
        }
        const willOpen = forceOpen === null
            ? !this._panel.classList.contains('open')
            : forceOpen;
        this._panel.classList.toggle('open', willOpen);
        this._toggleButton?.classList.toggle('active', willOpen);
    }

    updateSceneData(data) {
        if (this._sceneTitleEl) {
            this._sceneTitleEl.textContent = data.scene_name || 'Scena';
        }
        if (this._sceneDescriptionEl) {
            this._sceneDescriptionEl.textContent = data.scene_description || 'Gestione scena e mezzi.';
        }
        this._renderSceneOptions(data.available_scenes || [], data.scene_file);
        this._renderTemplateButtons(data.vehicle_templates || []);
        this._renderVehicleList(data.vehicles || []);
    }

    _renderSceneOptions(scenes, currentSceneFile) {
        if (!this._sceneSelectEl) {
            return;
        }
        this._sceneSelectEl.innerHTML = '';
        const visibleScenes = scenes.filter((scene) => this._debugMode || !scene.id.startsWith('debug_'));
        for (const scene of visibleScenes) {
            const option = document.createElement('option');
            option.value = scene.id;
            option.textContent = scene.name;
            if (scene.id === currentSceneFile) {
                option.selected = true;
            }
            this._sceneSelectEl.appendChild(option);
        }
    }

    _renderTemplateButtons(templates) {
        if (!this._templateListEl) {
            return;
        }
        this._templateListEl.innerHTML = '';
        for (const template of templates) {
            const button = document.createElement('button');
            button.type = 'button';
            button.className = 'scene-panel-action';
            button.textContent = `+ ${template.label}`;
            button.title = template.description || template.label;
            button.addEventListener('click', () => {
                if (this.onAddVehicle) {
                    this.onAddVehicle(template.id);
                }
            });
            this._templateListEl.appendChild(button);
        }
    }

    _renderVehicleList(vehicles) {
        if (!this._vehicleListEl) {
            return;
        }
        this._vehicleListEl.innerHTML = '';
        for (const vehicle of vehicles) {
            const row = document.createElement('div');
            row.className = 'scene-panel-vehicle-row';

            const label = document.createElement('div');
            label.className = 'scene-panel-vehicle-label';
            label.textContent = `${vehicle.id} · ${vehicle.type}`;

            const controls = document.createElement('div');
            controls.className = 'scene-panel-vehicle-controls';

            const scriptBadge = document.createElement('span');
            if (!vehicle.has_script) {
                scriptBadge.className = 'scene-panel-script-badge none';
                scriptBadge.textContent = 'manuale';
            } else if (vehicle.script_enabled) {
                scriptBadge.className = 'scene-panel-script-badge active';
                scriptBadge.textContent = 'script attivo';
            } else {
                scriptBadge.className = 'scene-panel-script-badge inactive';
                scriptBadge.textContent = 'script sospeso';
            }
            controls.appendChild(scriptBadge);

            if (vehicle.has_script) {
                const scriptToggleButton = document.createElement('button');
                scriptToggleButton.type = 'button';
                scriptToggleButton.className = vehicle.script_enabled
                    ? 'scene-panel-script-toggle pause'
                    : 'scene-panel-script-toggle resume';
                scriptToggleButton.textContent = vehicle.script_enabled ? 'Sospendi' : 'Resume';
                scriptToggleButton.addEventListener('click', () => {
                    if (this.onToggleVehicleScript) {
                        this.onToggleVehicleScript(vehicle.id, !vehicle.script_enabled);
                    }
                });
                controls.appendChild(scriptToggleButton);
            }

            const removeButton = document.createElement('button');
            removeButton.type = 'button';
            removeButton.className = 'scene-panel-remove';
            removeButton.textContent = 'Rimuovi';
            removeButton.addEventListener('click', () => {
                if (this.onRemoveVehicle) {
                    this.onRemoveVehicle(vehicle.id);
                }
            });

            row.appendChild(label);
            controls.appendChild(removeButton);
            row.appendChild(controls);
            this._vehicleListEl.appendChild(row);
        }
    }

    setDebugStatus(message, tone = '') {
        if (!this._debugStatusEl || !this._debugMode) {
            return;
        }
        this._debugStatusEl.textContent = message || '';
        this._debugStatusEl.classList.remove('error', 'success');
        if (tone) {
            this._debugStatusEl.classList.add(tone);
        }
    }
}