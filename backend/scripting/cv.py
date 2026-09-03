"""CV simulata da ground truth geometrica su sorgenti camera dichiarate dal veicolo.

DEBUG/TESTING ONLY: queste detections non derivano da pixel reali.
"""


def _clamp_unit(value):
    return max(0.0, min(1.0, float(value)))


def detect_camera_bboxes(vehicle, sensor_id, entity_types=None, max_distance=None):
    """Restituisce detections con bounding box normalizzate per il source camera richiesto.

    La CV qui e simulata: usa le osservazioni geometriche gia disponibili dal source camera
    del veicolo per produrre output nello stile di un detector 2D.
    """
    if vehicle is None:
        return []

    frame = vehicle.get_camera_sensor_frame(
        sensor_id,
        entity_types=entity_types,
        max_distance=max_distance,
    )
    if frame is None:
        return []

    detections = []
    for observation in frame.get("observations") or []:
        projected_x, projected_y = observation["projected"]
        apparent_radius = max(0.02, float(observation.get("apparent_radius") or 0.0))

        left = (projected_x - apparent_radius + 1.0) * 0.5
        top = (1.0 - (projected_y + apparent_radius)) * 0.5
        width = apparent_radius
        height = apparent_radius
        center_x = left + width * 0.5
        center_y = top + height * 0.5
        area = width * height
        center_offset = [
            (center_x - 0.5) * 2.0,
            (center_y - 0.5) * 2.0,
        ]

        bbox = {
            "x": _clamp_unit(left),
            "y": _clamp_unit(top),
            "width": _clamp_unit(width),
            "height": _clamp_unit(height),
        }

        detections.append({
            "entity_id": observation["entity_id"],
            "entity_type": observation["entity_type"],
            "camera_id": observation["camera_id"],
            "label": observation["entity_id"],
            "distance": observation["distance"],
            "projected": list(observation["projected"]),
            "apparent_radius": apparent_radius,
            "bbox": bbox,
            "bbox_center": [_clamp_unit(center_x), _clamp_unit(center_y)],
            "bbox_size": [bbox["width"], bbox["height"]],
            "bbox_area": max(0.0, float(area)),
            "bbox_center_offset": center_offset,
            "tags": list(observation.get("tags") or []),
        })

    detections.sort(key=lambda detection: (
        detection["distance"],
        abs(detection["projected"][0]) + abs(detection["projected"][1]),
    ))
    return detections