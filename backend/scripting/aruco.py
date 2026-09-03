import os
from typing import Any, cast

import numpy as np

from core.raw_camera_utils import decode_raw_camera_image

try:
    import cv2
    from cv2 import aruco as cv2_aruco
except Exception:
    cv2 = cast(Any, None)
    cv2_aruco = cast(Any, None)


def is_aruco_supported() -> bool:
    return cv2 is not None and cv2_aruco is not None


def _get_dictionary(dict_name: str):
    if not is_aruco_supported() or not hasattr(cv2_aruco, dict_name):
        return None
    aruco_mod = cast(Any, cv2_aruco)
    dict_id = getattr(cv2_aruco, dict_name)
    if hasattr(aruco_mod, "getPredefinedDictionary"):
        return getattr(aruco_mod, "getPredefinedDictionary")(dict_id)
    if hasattr(aruco_mod, "Dictionary_get"):
        return getattr(aruco_mod, "Dictionary_get")(dict_id)
    return None


def _generate_marker_image(dictionary, marker_id: int, marker_size: int):
    aruco_mod = cast(Any, cv2_aruco)
    if hasattr(aruco_mod, "generateImageMarker"):
        return getattr(aruco_mod, "generateImageMarker")(dictionary, marker_id, marker_size)
    if hasattr(aruco_mod, "drawMarker"):
        return getattr(aruco_mod, "drawMarker")(dictionary, marker_id, marker_size)
    return None


def _has_binary_marker_levels(image_path: str) -> bool:
    cv2_mod = cast(Any, cv2)
    if cv2_mod is None or not os.path.exists(image_path):
        return False
    image = cv2_mod.imread(image_path, cv2_mod.IMREAD_GRAYSCALE)
    if image is None or image.size == 0:
        return False
    unique_values = np.unique(image)
    return len(unique_values) <= 2 and set(int(value) for value in unique_values.tolist()).issubset({0, 255})


def _build_detector(dictionary):
    if dictionary is None:
        return None, None
    aruco_mod = cast(Any, cv2_aruco)
    if hasattr(aruco_mod, "DetectorParameters"):
        parameters = getattr(aruco_mod, "DetectorParameters")()
    elif hasattr(aruco_mod, "DetectorParameters_create"):
        parameters = getattr(aruco_mod, "DetectorParameters_create")()
    else:
        parameters = None

    if parameters is not None:
        if hasattr(parameters, "minMarkerPerimeterRate"):
            parameters.minMarkerPerimeterRate = min(
                float(getattr(parameters, "minMarkerPerimeterRate", 0.03)),
                0.02,
            )
        if hasattr(parameters, "adaptiveThreshWinSizeMin"):
            parameters.adaptiveThreshWinSizeMin = 3
        if hasattr(parameters, "adaptiveThreshWinSizeMax"):
            parameters.adaptiveThreshWinSizeMax = 35
        if hasattr(parameters, "adaptiveThreshWinSizeStep"):
            parameters.adaptiveThreshWinSizeStep = 4
        if hasattr(parameters, "adaptiveThreshConstant"):
            parameters.adaptiveThreshConstant = 7
        if hasattr(parameters, "perspectiveRemovePixelPerCell"):
            parameters.perspectiveRemovePixelPerCell = max(
                int(getattr(parameters, "perspectiveRemovePixelPerCell", 4)),
                6,
            )
        if hasattr(aruco_mod, "CORNER_REFINE_SUBPIX") and hasattr(parameters, "cornerRefinementMethod"):
            parameters.cornerRefinementMethod = getattr(aruco_mod, "CORNER_REFINE_SUBPIX")

    if hasattr(aruco_mod, "ArucoDetector") and parameters is not None:
        return getattr(aruco_mod, "ArucoDetector")(dictionary, parameters), parameters
    return None, parameters


def _detect_markers(gray, dictionary):
    detector, parameters = _build_detector(dictionary)
    if detector is not None:
        return detector.detectMarkers(gray)

    detect_markers = getattr(cv2_aruco, "detectMarkers", None)
    if detect_markers is None or parameters is None:
        return None, None, None
    return detect_markers(gray, dictionary, parameters=parameters)


def _iter_detection_candidates(gray):
    yield gray, 1.0

    height, width = gray.shape[:2]
    if max(width, height) <= 480:
        scaled = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        yield scaled, 2.0

    _threshold, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    yield binary, 1.0

    if max(width, height) <= 480:
        scaled_binary = cv2.resize(binary, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_NEAREST)
        yield scaled_binary, 2.0


def ensure_aruco_images(output_dir: str,
                        marker_ids: list[int] | tuple[int, ...] | set[int] | None = None,
                        dict_name: str = "DICT_4X4_50",
                        marker_size: int = 256,
                        canvas_size: int = 320) -> list[str]:
    os.makedirs(output_dir, exist_ok=True)
    cv2_mod = cast(Any, cv2)
    dictionary = _get_dictionary(dict_name)
    if dictionary is None:
        return []

    resolved_ids = sorted({int(marker_id) for marker_id in (marker_ids or range(50)) if int(marker_id) >= 0})
    written_files = []
    margin = max(0, (int(canvas_size) - int(marker_size)) // 2)
    canvas_edge = max(int(canvas_size), int(marker_size))

    for marker_id in resolved_ids:
        output_path = os.path.join(output_dir, f"{marker_id}.png")
        if os.path.exists(output_path) and _has_binary_marker_levels(output_path):
            written_files.append(output_path)
            continue

        marker = _generate_marker_image(dictionary, marker_id, int(marker_size))
        if marker is None:
            continue

        if marker.dtype != np.uint8:
            marker = marker.astype(np.uint8)
        marker = np.where(marker > 127, 255, 0).astype(np.uint8)

        canvas = np.full((canvas_edge, canvas_edge), 255, dtype=np.uint8)
        top = max(0, margin)
        left = max(0, margin)
        bottom = min(canvas_edge, top + marker.shape[0])
        right = min(canvas_edge, left + marker.shape[1])
        canvas[top:bottom, left:right] = marker[:bottom - top, :right - left]
        cv2_mod.imwrite(output_path, canvas)
        written_files.append(output_path)

    return written_files


def detect_aruco_in_frame(frame: dict[str, Any], dict_name: str = "DICT_4X4_50") -> list[dict]:
    dictionary = _get_dictionary(dict_name)
    if dictionary is None:
        return []

    image = frame.get("image")
    if image is None and frame.get("image_bytes"):
        try:
            image = decode_raw_camera_image(frame)
        except Exception:
            image = None
    if image is None or getattr(image, "size", 0) == 0:
        return []

    if image.dtype != np.uint8:
        image = image.astype(np.uint8)
    gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY) if image.ndim == 3 else image

    corners = None
    ids = None
    scale = 1.0
    for candidate_gray, candidate_scale in _iter_detection_candidates(gray):
        candidate_corners, candidate_ids, _rejected = _detect_markers(candidate_gray, dictionary)
        if candidate_ids is None or len(candidate_ids) == 0:
            continue
        corners = candidate_corners
        ids = candidate_ids
        scale = candidate_scale
        break

    if ids is None:
        return []
    if corners is None:
        return []

    height, width = gray.shape[:2]
    detections = []
    for index, marker_id in enumerate(ids.flatten()):
        marker_corners = corners[index].reshape((4, 2)).astype(float) / max(scale, 1e-6)
        min_x = float(marker_corners[:, 0].min())
        min_y = float(marker_corners[:, 1].min())
        max_x = float(marker_corners[:, 0].max())
        max_y = float(marker_corners[:, 1].max())
        detections.append({
            "label": "aruco",
            "entity_type": "aruco_marker",
            "marker_id": int(marker_id),
            "confidence": 1.0,
            "bbox": {
                "x": max(0.0, min(1.0, min_x / max(width, 1))),
                "y": max(0.0, min(1.0, min_y / max(height, 1))),
                "width": max(0.0, min(1.0, (max_x - min_x) / max(width, 1))),
                "height": max(0.0, min(1.0, (max_y - min_y) / max(height, 1))),
            },
            "bbox_center": [
                max(0.0, min(1.0, ((min_x + max_x) * 0.5) / max(width, 1))),
                max(0.0, min(1.0, ((min_y + max_y) * 0.5) / max(height, 1))),
            ],
            "corners": marker_corners.tolist(),
        })
    return detections