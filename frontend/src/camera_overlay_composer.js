export class CameraOverlayComposer {
    constructor(rootElement) {
        this._rootElement = rootElement;
        this._layers = [];
        if (this._rootElement) {
            this._rootElement.textContent = '';
        }
    }

    registerLayer(id, render) {
        if (!this._rootElement) {
            return null;
        }

        const layer = document.createElement('div');
        layer.className = 'camera-overlay-layer';
        layer.dataset.layerId = id;
        this._rootElement.appendChild(layer);

        const entry = { id, render, element: layer };
        this._layers.push(entry);
        return entry;
    }

    render(context) {
        for (const layer of this._layers) {
            layer.render(context, layer.element);
        }
    }
}