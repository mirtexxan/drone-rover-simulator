import copy
import time

import numpy as np


def make_raw_camera_frame(width: int,
                          height: int,
                          image_bytes: bytes,
                          channels: int = 3,
                          color_space: str = "rgb",
                          source: str = "frontend_raw_capture",
                          captured_at: float | None = None) -> dict:
    return {
        "width": int(width),
        "height": int(height),
        "channels": int(channels),
        "color_space": str(color_space),
        "image_bytes": bytes(image_bytes),
        "image_size": len(image_bytes),
        "source": source,
        "captured_at": float(captured_at if captured_at is not None else time.time()),
    }


def clone_raw_camera_frame(frame: dict | None) -> dict | None:
    if frame is None:
        return None
    cloned = copy.deepcopy(frame)
    if "image_bytes" in frame:
        cloned["image_bytes"] = bytes(frame["image_bytes"])
    return cloned


def decode_raw_camera_image(frame: dict) -> np.ndarray:
    width = max(1, int(frame.get("width", 0)))
    height = max(1, int(frame.get("height", 0)))
    channels = max(1, int(frame.get("channels", 3)))
    buffer = frame.get("image_bytes") or b""
    expected = width * height * channels
    if len(buffer) != expected:
        raise ValueError(
            f"Dimensione raw frame non valida: attesi {expected} byte, trovati {len(buffer)}"
        )
    return np.frombuffer(buffer, dtype=np.uint8).reshape((height, width, channels)).copy()


def resize_rgb_image(image: np.ndarray, width: int, height: int) -> np.ndarray:
    target_width = max(1, int(width))
    target_height = max(1, int(height))

    src_height, src_width = image.shape[:2]
    if src_width == target_width and src_height == target_height:
        return image.copy()

    x_indices = np.floor(np.arange(target_width, dtype=np.float32) * (src_width / target_width)).astype(np.int32)
    y_indices = np.floor(np.arange(target_height, dtype=np.float32) * (src_height / target_height)).astype(np.int32)
    x_indices = np.clip(x_indices, 0, src_width - 1)
    y_indices = np.clip(y_indices, 0, src_height - 1)
    return image[y_indices[:, None], x_indices[None, :], :].copy()


def build_resized_raw_camera_frame(frame: dict, width: int | None = None, height: int | None = None) -> dict:
    image = decode_raw_camera_image(frame)
    target_width = max(1, int(width if width is not None else frame.get("width", image.shape[1])))
    target_height = max(1, int(height if height is not None else frame.get("height", image.shape[0])))
    resized = resize_rgb_image(image, target_width, target_height)

    payload = clone_raw_camera_frame(frame) or {}
    payload["width"] = target_width
    payload["height"] = target_height
    payload["channels"] = resized.shape[2]
    payload["color_space"] = frame.get("color_space", "rgb")
    payload["image"] = resized
    payload["image_bytes"] = resized.tobytes()
    payload["image_size"] = len(payload["image_bytes"])
    return payload


def summarize_raw_camera_frame(frame: dict) -> dict:
    image = decode_raw_camera_image(frame)
    return summarize_raw_camera_image(image)


def summarize_raw_camera_image(image: np.ndarray) -> dict:
    if image.size == 0:
        return {
            "min": 0,
            "max": 0,
            "mean": 0.0,
            "nonzero_ratio": 0.0,
        }

    return {
        "min": int(image.min()),
        "max": int(image.max()),
        "mean": float(image.mean()),
        "nonzero_ratio": float(np.count_nonzero(image) / image.size),
    }