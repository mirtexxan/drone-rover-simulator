"""Wrapper opzionali per detector immagine esterni usati dagli script."""

import numpy as np


def _mask_to_detections(mask,
                        label: str,
                        entity_type: str | None,
                        min_pixels: int,
                        min_bbox_area: float = 0.0,
                        max_bbox_area: float = 1.0):
    if mask is None or mask.size == 0 or not np.any(mask):
        return []

    height, width = mask.shape[:2]
    visited = np.zeros_like(mask, dtype=bool)
    detections = []
    neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    for row in range(height):
        for col in range(width):
            if not mask[row, col] or visited[row, col]:
                continue

            stack = [(row, col)]
            visited[row, col] = True
            min_row = max_row = row
            min_col = max_col = col
            count = 0

            while stack:
                current_row, current_col = stack.pop()
                count += 1
                min_row = min(min_row, current_row)
                max_row = max(max_row, current_row)
                min_col = min(min_col, current_col)
                max_col = max(max_col, current_col)

                for d_row, d_col in neighbors:
                    next_row = current_row + d_row
                    next_col = current_col + d_col
                    if next_row < 0 or next_row >= height or next_col < 0 or next_col >= width:
                        continue
                    if visited[next_row, next_col] or not mask[next_row, next_col]:
                        continue
                    visited[next_row, next_col] = True
                    stack.append((next_row, next_col))

            if count < min_pixels:
                continue

            bbox = {
                "x": min_col / width,
                "y": min_row / height,
                "width": (max_col - min_col + 1) / width,
                "height": (max_row - min_row + 1) / height,
            }
            bbox_area = bbox["width"] * bbox["height"]
            if bbox_area < min_bbox_area or bbox_area > max_bbox_area:
                continue

            detections.append({
                "label": label,
                "entity_type": entity_type,
                "confidence": min(1.0, count / max(min_pixels * 8, 1)),
                "bbox": bbox,
                "pixel_count": count,
            })

    detections.sort(key=lambda detection: detection.get("pixel_count", 0), reverse=True)
    return detections


class PaletteBlobDetector:
    """Detector a palette RGB per blob con piu varianti dello stesso colore target."""

    def __init__(self,
                 target_rgbs,
                 tolerance: int = 32,
                 min_pixels: int = 12,
                 label: str = "blob",
                 entity_type: str | None = None,
                 min_bbox_area: float = 0.0,
                 max_bbox_area: float = 1.0):
        palette = np.array(target_rgbs, dtype=np.int16)
        if palette.ndim == 1:
            palette = palette.reshape(1, 3)
        self._target_rgbs = palette
        self._tolerance = max(1, int(tolerance))
        self._min_pixels = max(1, int(min_pixels))
        self._label = label
        self._entity_type = entity_type
        self._min_bbox_area = max(0.0, float(min_bbox_area))
        self._max_bbox_area = max(self._min_bbox_area, float(max_bbox_area))

    def __call__(self, image, frame):
        if image is None or image.size == 0:
            return []

        pixels = image.astype(np.int16)
        distances = np.abs(pixels[:, :, None, :] - self._target_rgbs[None, None, :, :])
        mask = np.any(np.all(distances <= self._tolerance, axis=3), axis=2)
        return _mask_to_detections(
            mask,
            label=self._label,
            entity_type=self._entity_type,
            min_pixels=self._min_pixels,
            min_bbox_area=self._min_bbox_area,
            max_bbox_area=self._max_bbox_area,
        )


class ColorBlobDetector:
    """Detector minimale che estrae blob da un target RGB sui pixel raw.

    E utile per esempi didattici o scene controllate. Non usa ground truth di scena:
    lavora solo sull'immagine fornita dallo stream camera raw.
    """

    def __init__(self,
                 target_rgb,
                 tolerance: int = 32,
                 min_pixels: int = 12,
                 label: str = "blob",
                 entity_type: str | None = None):
        self._delegate = PaletteBlobDetector(
            target_rgbs=[target_rgb],
            tolerance=tolerance,
            min_pixels=min_pixels,
            label=label,
            entity_type=entity_type,
        )

    def __call__(self, image, frame):
        return self._delegate(image, frame)


class BlueDominantBlobDetector:
    """Detector robusto a shading/luci per target blu dominanti rispetto al canale verde."""

    def __init__(self,
                 min_blue: int = 48,
                 min_blue_red_delta: int = 56,
                 min_blue_green_ratio: float = 1.22,
                 min_green_red_ratio: float = 1.08,
                 min_pixels: int = 12,
                 min_bbox_area: float = 0.0004,
                 max_bbox_area: float = 0.16,
                 label: str = "drone",
                 entity_type: str | None = "drone"):
        self._min_blue = max(0, int(min_blue))
        self._min_blue_red_delta = max(0, int(min_blue_red_delta))
        self._min_blue_green_ratio = max(1.0, float(min_blue_green_ratio))
        self._min_green_red_ratio = max(1.0, float(min_green_red_ratio))
        self._min_pixels = max(1, int(min_pixels))
        self._min_bbox_area = max(0.0, float(min_bbox_area))
        self._max_bbox_area = max(self._min_bbox_area, float(max_bbox_area))
        self._label = label
        self._entity_type = entity_type

    def __call__(self, image, frame):
        if image is None or image.size == 0:
            return []

        pixels = image.astype(np.float32)
        red = pixels[:, :, 0]
        green = pixels[:, :, 1]
        blue = pixels[:, :, 2]
        mask = (
            (blue >= self._min_blue)
            & ((blue - red) >= self._min_blue_red_delta)
            & (blue >= green * self._min_blue_green_ratio)
            & (green >= red * self._min_green_red_ratio)
        )
        return _mask_to_detections(
            mask,
            label=self._label,
            entity_type=self._entity_type,
            min_pixels=self._min_pixels,
            min_bbox_area=self._min_bbox_area,
            max_bbox_area=self._max_bbox_area,
        )


class EnsembleDetector:
    """Esegue piu detector in cascata e restituisce il primo set non vuoto."""

    def __init__(self, detectors):
        self._detectors = list(detectors or [])

    def __call__(self, image, frame):
        for detector in self._detectors:
            detections = detector(image, frame)
            if detections:
                return detections
        return []


class UltralyticsYoloDetector:
    """Adapter minimale per usare YOLO direttamente sui frame dei sensori camera.

    Richiede installazione manuale di `ultralytics` nel tuo environment Python.
    """

    def __init__(self, model="yolov8n.pt", conf=0.25, classes=None, **predict_kwargs):
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "Ultralytics non installato. Installa `ultralytics` per usare YOLO sui pixel stream."
            ) from exc

        self._model = YOLO(model)
        self._conf = conf
        self._classes = classes
        self._predict_kwargs = dict(predict_kwargs)

    def __call__(self, image, frame):
        results = self._model.predict(
            source=image,
            conf=self._conf,
            classes=self._classes,
            verbose=False,
            **self._predict_kwargs,
        )

        detections = []
        width = max(1, int(frame.get("width", image.shape[1])))
        height = max(1, int(frame.get("height", image.shape[0])))

        for result in results:
            names = getattr(result, "names", {}) or {}
            boxes = getattr(result, "boxes", None)
            if boxes is None:
                continue

            for box in boxes:
                xyxy = box.xyxy[0].tolist()
                conf = float(box.conf[0]) if box.conf is not None else None
                class_id = int(box.cls[0]) if box.cls is not None else -1
                x1, y1, x2, y2 = xyxy
                bbox = {
                    "x": max(0.0, min(1.0, x1 / width)),
                    "y": max(0.0, min(1.0, y1 / height)),
                    "width": max(0.0, min(1.0, (x2 - x1) / width)),
                    "height": max(0.0, min(1.0, (y2 - y1) / height)),
                }
                detections.append({
                    "label": names.get(class_id, str(class_id)),
                    "class_id": class_id,
                    "confidence": conf,
                    "bbox": bbox,
                })

        return detections