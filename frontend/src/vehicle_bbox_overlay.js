export class VehicleBboxOverlay {
    constructor(rootElement) {
        this._rootElement = rootElement;
        this._elements = new Map();
    }

    render(detections) {
        if (!this._rootElement) {
            return;
        }

        const activeIds = new Set();
        for (const [index, detection] of (detections || []).entries()) {
            const detectionId = this._resolveDetectionId(detection, index);
            activeIds.add(detectionId);
            let element = this._elements.get(detectionId);
            if (!element) {
                element = this._createElement();
                this._elements.set(detectionId, element);
                this._rootElement.appendChild(element.container);
            }
            this._updateElement(element, detection);
        }

        for (const [detectionId, element] of this._elements.entries()) {
            if (activeIds.has(detectionId)) {
                continue;
            }
            element.container.classList.add('hidden');
        }
    }

    _resolveDetectionId(detection, index) {
        return String(
            detection.vehicleId ||
            detection.entity_id ||
            detection.entityId ||
            detection.target_entity_id ||
            detection.marker_id ||
            detection.id ||
            `det-${index}`
        );
    }

    _createElement() {
        const container = document.createElement('div');
        container.className = 'camera-cv-bbox hidden';

        const label = document.createElement('div');
        label.className = 'camera-cv-bbox-label';
        container.appendChild(label);

        return { container, label };
    }

    _updateElement(element, detection) {
        const rootWidth = this._rootElement.clientWidth;
        const rootHeight = this._rootElement.clientHeight;
        const scaleX = rootWidth;
        const scaleY = rootHeight;

        const color = detection.color || '#ffb703';
        element.container.style.left = `${detection.bbox.x * scaleX}px`;
        element.container.style.top = `${detection.bbox.y * scaleY}px`;
        element.container.style.width = `${detection.bbox.width * scaleX}px`;
        element.container.style.height = `${detection.bbox.height * scaleY}px`;
        element.container.style.borderColor = color;
        element.container.style.boxShadow = `0 0 0 1px rgba(0,0,0,0.45), 0 0 18px ${color}55`;
        element.container.style.background = `${color}18`;
        element.label.textContent = detection.label || detection.vehicleId || detection.entity_id || detection.marker_id || 'target';
        element.label.style.background = color;
        element.container.classList.remove('hidden');
    }
}