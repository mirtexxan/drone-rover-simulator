"""Rendering sintetico RGB da ground truth di scena.

DEBUG/TESTING ONLY: questo modulo non produce la vista reale della camera.
Costruisce un'immagine artificiale a partire da osservazioni geometriche gia note.
"""

import numpy as np

from scripting.cv import detect_camera_bboxes


TYPE_COLORS = {
    "drone": np.array([34, 136, 204], dtype=np.uint8),
    "rover": np.array([204, 102, 34], dtype=np.uint8),
    "box": np.array([200, 150, 64], dtype=np.uint8),
    "cylinder": np.array([136, 136, 136], dtype=np.uint8),
    "sphere": np.array([110, 110, 110], dtype=np.uint8),
}


def render_camera_pixels(vehicle, sensor_id, width=320, height=240,
                         entity_types=None, max_distance=None):
    frame = vehicle.get_camera_sensor_frame(
        sensor_id,
        entity_types=entity_types,
        max_distance=max_distance,
    )
    if frame is None:
        return None

    width = max(32, int(width))
    height = max(24, int(height))
    image = _make_background(width, height)

    detections = detect_camera_bboxes(
        vehicle,
        sensor_id,
        entity_types=entity_types,
        max_distance=max_distance,
    )

    annotations = []
    for detection in sorted(detections, key=lambda item: item.get("distance", 0.0), reverse=True):
        bbox = detection.get("bbox") or {}
        left = int(round(float(bbox.get("x", 0.0)) * width))
        top = int(round(float(bbox.get("y", 0.0)) * height))
        box_width = max(1, int(round(float(bbox.get("width", 0.0)) * width)))
        box_height = max(1, int(round(float(bbox.get("height", 0.0)) * height)))
        right = min(width, left + box_width)
        bottom = min(height, top + box_height)
        left = max(0, min(left, width - 1))
        top = max(0, min(top, height - 1))

        color = _resolve_entity_color(vehicle, detection)
        fill_color = np.clip(color.astype(int) + 22, 0, 255).astype(np.uint8)
        outline_color = color

        _fill_rect(image, left, top, right, bottom, fill_color, alpha=0.68)
        _stroke_rect(image, left, top, right, bottom, outline_color, thickness=2)
        _draw_center_cross(image, left, top, right, bottom, outline_color)

        annotations.append({
            "entity_id": detection.get("entity_id"),
            "entity_type": detection.get("entity_type"),
            "bbox_pixels": {
                "x": left,
                "y": top,
                "width": max(0, right - left),
                "height": max(0, bottom - top),
            },
            "bbox": dict(bbox),
            "distance": detection.get("distance"),
            "tags": list(detection.get("tags") or []),
        })

    pixel_frame = dict(frame)
    pixel_frame["width"] = width
    pixel_frame["height"] = height
    pixel_frame["channels"] = 3
    pixel_frame["color_space"] = "rgb"
    pixel_frame["image"] = image
    pixel_frame["pixel_annotations"] = annotations
    return pixel_frame


def _make_background(width, height):
    image = np.zeros((height, width, 3), dtype=np.uint8)
    top = np.array([95, 145, 205], dtype=float)
    horizon = np.array([170, 205, 235], dtype=float)
    ground = np.array([72, 112, 76], dtype=float)

    horizon_row = int(height * 0.58)
    horizon_row = max(1, min(height - 2, horizon_row))

    for row in range(height):
        if row <= horizon_row:
            t = row / max(1, horizon_row)
            color = top * (1.0 - t) + horizon * t
        else:
            t = (row - horizon_row) / max(1, height - horizon_row - 1)
            color = horizon * (1.0 - t) + ground * t
        image[row, :, :] = np.clip(color, 0, 255).astype(np.uint8)

    return image


def _resolve_entity_color(vehicle, detection):
    entity_type = detection.get("entity_type")
    scene = getattr(vehicle, "_scene", None)
    entity_id = detection.get("entity_id")
    entity_cfg = scene.get_entity_config_entry(entity_id) if scene is not None and entity_id else None

    if entity_cfg is not None:
        color = entity_cfg.get("color")
        if color:
            return _hex_to_rgb(color)

    entity = scene.entities.get(entity_id) if scene is not None and entity_id else None
    if entity is not None and hasattr(entity, "_config"):
        visual_cfg = entity._config.get("visual", {})
        for key in ["body_color", "chassis_color", "color"]:
            if visual_cfg.get(key):
                return _hex_to_rgb(visual_cfg[key])

    return TYPE_COLORS.get(entity_type, np.array([220, 220, 220], dtype=np.uint8)).copy()


def _hex_to_rgb(value):
    text = str(value or "").strip().lstrip("#")
    if len(text) != 6:
        return np.array([220, 220, 220], dtype=np.uint8)
    try:
        return np.array([
            int(text[0:2], 16),
            int(text[2:4], 16),
            int(text[4:6], 16),
        ], dtype=np.uint8)
    except ValueError:
        return np.array([220, 220, 220], dtype=np.uint8)


def _fill_rect(image, left, top, right, bottom, color, alpha=1.0):
    if right <= left or bottom <= top:
        return
    region = image[top:bottom, left:right].astype(np.float32)
    blend = region * (1.0 - alpha) + color.astype(np.float32) * alpha
    image[top:bottom, left:right] = np.clip(blend, 0, 255).astype(np.uint8)


def _stroke_rect(image, left, top, right, bottom, color, thickness=1):
    if right <= left or bottom <= top:
        return
    thickness = max(1, int(thickness))
    image[top:min(bottom, top + thickness), left:right] = color
    image[max(top, bottom - thickness):bottom, left:right] = color
    image[top:bottom, left:min(right, left + thickness)] = color
    image[top:bottom, max(left, right - thickness):right] = color


def _draw_center_cross(image, left, top, right, bottom, color):
    if right <= left or bottom <= top:
        return
    center_x = (left + right) // 2
    center_y = (top + bottom) // 2
    size = max(2, min((right - left), (bottom - top)) // 4)
    image[max(0, center_y - 1):min(image.shape[0], center_y + 1), max(0, center_x - size):min(image.shape[1], center_x + size)] = color
    image[max(0, center_y - size):min(image.shape[0], center_y + size), max(0, center_x - 1):min(image.shape[1], center_x + 1)] = color