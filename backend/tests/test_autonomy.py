import os
import sys
import json

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from core.raw_camera_utils import make_raw_camera_frame
from core.physics_engine import PhysicsEngine
from core.scene import Scene
from core.simulation import Simulation
from network.camera_stream_server import _serialize_raw_frame_payload
from scripting.examples.simple_patrol import SimplePatrol
from scripting.examples.target_follow_rover import TargetFollowRover
from scripting.examples.aruco_follow_drone import ArucoFollowDrone
from scripting.examples.aruco_follow_rover import ArucoFollowRover
from scripting.examples.aruco_spotter_drone import ArucoSpotterDrone
from scripting.cv import detect_camera_bboxes
from scripting.image_detectors import BlueDominantBlobDetector, PaletteBlobDetector
from scripting.aruco import detect_aruco_in_frame, is_aruco_supported
from scripting.script_manager import ScriptManager


def _config_dir() -> str:
    return os.path.normpath(os.path.join(os.path.dirname(__file__), '..', 'config'))


def _require_vehicle(scene, vehicle_id: str):
    vehicle = scene.get_vehicle(vehicle_id)
    assert vehicle is not None
    return vehicle

def _make_scene_data(drone_positions, rover_position):
    vehicles = []
    for index, position in enumerate(drone_positions, start=1):
        vehicles.append({
            'id': f'drone_{index}',
            'type': 'drone',
            'position': position,
            'rotation': [0, 0, 0],
            'config_file': 'drone_default.json',
            'script': None,
        })
    vehicles.append({
        'id': 'rover_1',
        'type': 'rover',
        'position': rover_position,
        'rotation': [0, 0, 0],
        'config_file': 'rover_default.json',
        'script': 'scripting/examples/target_follow_rover.py',
    })
    return {
        'name': 'Autonomy Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': vehicles,
    }


def test_camera_sensor_source_exposes_mount_and_observations():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    frame = rover.get_camera_sensor_frame('front_cam', entity_types=['drone'])

    assert frame is not None
    assert frame['id'] == 'front_cam'
    assert frame['camera_id'] == 'front_cam'
    assert frame['source'] == 'mounted_camera'
    assert frame['mount']['position'] == [0.0, 0.2, -0.35]
    assert frame['world_state']['fov'] == 80
    assert frame['observations']
    assert frame['observations'][0]['entity_id'] == 'drone_1'


def test_vehicle_sensor_manifest_is_explicit():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    drone = _require_vehicle(scene, 'drone_1')
    rover = _require_vehicle(scene, 'rover_1')

    assert drone.has_sensor('altimeter') is True
    assert drone.has_sensor('speedometer') is False
    assert rover.has_sensor('heading') is True
    assert rover.has_sensor('altimeter') is False


def test_simulated_camera_cv_returns_bbox_for_visible_vehicle():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    detections = detect_camera_bboxes(rover, 'front_cam', entity_types=['drone'])

    assert detections
    detection = detections[0]
    assert detection['entity_id'] == 'drone_1'
    assert detection['bbox']['width'] > 0.0
    assert detection['bbox']['height'] > 0.0
    assert 0.0 <= detection['bbox_center'][0] <= 1.0
    assert 0.0 <= detection['bbox_center'][1] <= 1.0
    assert detection['bbox_area'] > 0.0


def test_follower_bbox_helpers_are_student_friendly():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    script = TargetFollowRover()
    script._bind_vehicle(rover)
    script.on_start()

    detections = script.detect_objects_ground_truth('front_cam', entity_types=['drone'])

    assert detections
    detection = script.select_detection(detections, entity_type='drone')
    assert detection is not None

    center_x, center_y = script.get_bbox_center(detection)
    width, height = script.get_bbox_size(detection)
    offset_x, offset_y = script.get_bbox_center_offset(detection)

    assert 0.0 <= center_x <= 1.0
    assert 0.0 <= center_y <= 1.0
    assert width > 0.0
    assert height > 0.0
    assert -1.0 <= offset_x <= 1.0
    assert -1.0 <= offset_y <= 1.0
    assert script.get_bbox_area(detection) > 0.0

    summary = script.get_detection_summary(detection)
    assert summary['camera_id'] == 'front_cam'
    assert 0.0 <= summary['center'][0] <= 1.0
    assert 0.0 <= summary['center'][1] <= 1.0
    assert summary['area'] > 0.0


def test_select_detection_can_rank_matches_for_students():
    script = TargetFollowRover()
    detections = [
        {
            'entity_id': 'target_left_big',
            'entity_type': 'drone',
            'camera_id': 'front_cam',
            'confidence': 0.4,
            'bbox': {'x': 0.05, 'y': 0.30, 'width': 0.28, 'height': 0.28},
        },
        {
            'entity_id': 'target_center_small',
            'entity_type': 'drone',
            'camera_id': 'front_cam',
            'confidence': 0.9,
            'bbox': {'x': 0.43, 'y': 0.40, 'width': 0.10, 'height': 0.10},
        },
    ]

    largest = script.select_detection(detections, entity_type='drone', prefer='largest')
    centered = script.select_detection(detections, entity_type='drone', prefer='most_centered')
    confident = script.select_detection(detections, entity_type='drone', prefer='highest_confidence')

    assert largest['entity_id'] == 'target_left_big'
    assert centered['entity_id'] == 'target_center_small'
    assert confident['entity_id'] == 'target_center_small'


def test_follower_steers_from_bbox_center_and_area():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    script = TargetFollowRover()
    script._bind_vehicle(rover)
    script.on_start()

    left_and_far_detection = {
        'entity_id': 'drone_1',
        'camera_id': 'front_cam',
        'bbox': {
            'x': 0.10,
            'y': 0.35,
            'width': 0.08,
            'height': 0.08,
        },
    }
    script._drive_toward_detection(left_and_far_detection)

    assert rover._current_input['throttle'] > 0.0
    assert rover._current_input['steering'] < 0.0
    assert rover._current_input['brake'] == 0.0

    close_detection = {
        'entity_id': 'drone_1',
        'camera_id': 'front_cam',
        'bbox': {
            'x': 0.32,
            'y': 0.24,
            'width': 0.30,
            'height': 0.30,
        },
    }
    script._drive_toward_detection(close_detection)

    assert rover._current_input['throttle'] == 0.0
    assert rover._current_input['steering'] == 0.0
    assert rover._current_input['brake'] == script.search_brake


def test_drone_helpers_hold_altitude_and_follow_detection():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Drone Helper Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': [
            {
                'id': 'drone_1',
                'type': 'drone',
                'position': [0, 1.5, 0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'script': None,
            }
        ],
    })

    drone = _require_vehicle(scene, 'drone_1')
    script = ArucoFollowDrone()
    script._bind_vehicle(drone)
    script.on_start()

    hold = script.hold_altitude(2.5, gain=0.5, max_ascend=0.6, max_descend=0.4, deadband=0.01)
    assert hold > 0.0
    assert drone._current_input['ascend'] > 0.0

    command = script.fly_toward_detection(
        {
            'camera_id': 'front_cam',
            'entity_id': 'aruco_target_1',
            'bbox': {'x': 0.15, 'y': 0.40, 'width': 0.10, 'height': 0.10},
        },
        yaw_gain=1.0,
        forward_gain=20.0,
        vertical_gain=0.6,
        target_bbox_area=0.05,
        stop_bbox_area=0.10,
        target_altitude=2.0,
        altitude_gain=0.5,
    )

    assert command['forward'] > 0.0
    assert command['yaw'] < 0.0
    assert drone._current_input['move_forward'] > 0.0
    assert drone._current_input['yaw'] < 0.0
    assert drone.get_state()['debug_vector']['active'] is True


def test_aruco_follow_drone_can_read_target_marker_from_scene_vehicle():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Target Resolve Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': [
            {
                'id': 'drone_follower',
                'type': 'drone',
                'position': [0.0, 2.0, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'script': None,
            },
            {
                'id': 'aruco_target_1',
                'type': 'aruco_vehicle',
                'position': [0.0, 2.0, -2.0],
                'rotation': [0, 0, 0],
                'config_file': 'aruco_vehicle_default.json',
                'script': None,
            },
        ],
    })

    drone = _require_vehicle(scene, 'drone_follower')
    script = ArucoFollowDrone()
    script._bind_vehicle(drone)
    script._bind_script_config({
        'camera_id': 'front_cam',
        'target_vehicle_id': 'aruco_target_1',
    })
    script.on_start()

    assert script.target_vehicle_id == 'aruco_target_1'
    assert script.target_marker_id == 21


def test_aruco_follow_rover_uses_top_camera_and_scene_target_vehicle():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Rover Target Resolve Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': [
            {
                'id': 'rover_1',
                'type': 'rover',
                'position': [0.0, 0.1, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'rover_default.json',
                'script': None,
            },
            {
                'id': 'aruco_target_1',
                'type': 'aruco_vehicle',
                'position': [0.0, 2.0, -2.0],
                'rotation': [0, 0, 0],
                'config_file': 'aruco_vehicle_default.json',
                'script': None,
            },
        ],
    })

    rover = _require_vehicle(scene, 'rover_1')
    script = ArucoFollowRover()
    script._bind_vehicle(rover)
    script._bind_script_config({'target_vehicle_id': 'aruco_target_1'})
    script.on_start()

    assert script.camera_id == 'up_cam'
    assert script.target_marker_id == 21
    assert rover.has_sensor('front_center_proximity') is True


def test_aruco_follow_rover_avoids_after_collision():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Rover Avoidance Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [
            {
                'id': 'wall_ahead',
                'type': 'box',
                'position': [0.0, 0.45, -1.1],
                'size': [1.2, 0.9, 0.6],
                'color': '#888888',
                'mass': 0,
            }
        ],
        'vehicles': [
            {
                'id': 'rover_1',
                'type': 'rover',
                'position': [0.0, 0.1, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'rover_default.json',
                'script': None,
            },
            {
                'id': 'aruco_target_1',
                'type': 'aruco_vehicle',
                'position': [0.0, 2.0, -3.0],
                'rotation': [0, 0, 0],
                'config_file': 'aruco_vehicle_default.json',
                'script': None,
            },
        ],
    })

    rover = _require_vehicle(scene, 'rover_1')
    script = ArucoFollowRover()
    script._bind_vehicle(rover)
    script._bind_script_config({'target_vehicle_id': 'aruco_target_1'})
    script.on_start()

    script.on_collision('wall_ahead', {})
    script.on_update(0.1)
    assert rover._current_input['throttle'] < 0.0

    script.on_update(0.3)
    script.on_update(0.3)
    assert script._avoid_active is True
    assert rover._current_input['throttle'] > 0.0
    assert abs(rover._current_input['steering']) > 0.0
    assert rover._current_input['brake'] == 0.0


def test_script_config_reaches_loaded_script_and_changes_defaults():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    manager = ScriptManager()
    script_path = os.path.normpath(os.path.join(
        os.path.dirname(__file__), '..', 'scripting', 'examples', 'target_follow_rover.py'))

    loaded = manager.load_script(
        'rover_1',
        script_path,
        script_config={
            'max_throttle': 0.33,
            'target_bbox_area': 0.04,
            'search_brake': 0.42,
        },
    )

    assert loaded is True
    manager.tick(1.0 / 60.0, {'rover_1': rover})

    script = manager._scripts['rover_1']
    assert script.get_setting('max_throttle') == 0.33
    assert script.max_throttle == 0.33
    assert script.target_bbox_area == 0.04
    assert script.search_brake == 0.42


def test_script_can_read_rgb_camera_pixels():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    script = TargetFollowRover()
    script._bind_vehicle(rover)
    script.on_start()

    image = np.zeros((24, 32, 3), dtype=np.uint8)
    image[8:18, 11:20, :] = np.array([34, 136, 204], dtype=np.uint8)
    scene.set_raw_camera_frame(
        'rover_1',
        'front_cam',
        make_raw_camera_frame(32, 24, image.tobytes()),
    )

    frame = script.read_camera_pixels('front_cam', width=96, height=72, entity_types=['drone'])
    image = frame['image']

    assert image.shape == (72, 96, 3)
    assert image.dtype.name == 'uint8'
    assert frame['source'] == 'frontend_raw_capture'
    assert 'pixel_annotations' not in frame


def test_raw_camera_payload_is_json_serializable_and_excludes_bytes():
    image = np.zeros((8, 10, 3), dtype=np.uint8)
    image[:, :, 1] = 180
    frame = make_raw_camera_frame(10, 8, image.tobytes())
    frame['image'] = image

    payload = _serialize_raw_frame_payload(frame)

    assert payload is not None
    assert payload['width'] == 10
    assert payload['height'] == 8
    assert 'image_bytes' not in payload
    assert 'image_base64' in payload

    serialized = json.dumps(payload)
    assert 'image_bytes' not in serialized


def test_follower_can_extract_bbox_from_raw_camera_pixels():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict(_make_scene_data(
        drone_positions=[[0, 2, 0]],
        rover_position=[0, 0.1, 5],
    ))

    rover = _require_vehicle(scene, 'rover_1')
    script = TargetFollowRover()
    script._bind_vehicle(rover)
    script.on_start()

    image = np.zeros((72, 96, 3), dtype=np.uint8)
    image[18:44, 30:54, :] = np.array([34, 136, 204], dtype=np.uint8)
    scene.set_raw_camera_frame(
        'rover_1',
        'front_cam',
        make_raw_camera_frame(96, 72, image.tobytes()),
    )

    detections = script.detect_objects_with_detector(
        'front_cam',
        script.detector,
        width=96,
        height=72,
    )

    assert detections
    detection = detections[0]
    assert detection['entity_type'] == 'drone'
    assert detection['bbox']['width'] > 0.0
    assert detection['bbox']['height'] > 0.0
    assert detection['bbox_area'] > 0.0


def test_palette_blob_detector_matches_shaded_drone_blue():
    detector = PaletteBlobDetector(
        target_rgbs=[
            [34, 136, 204],
            [20, 84, 136],
        ],
        tolerance=26,
        min_pixels=8,
        entity_type='drone',
        max_bbox_area=0.2,
    )
    image = np.zeros((72, 128, 3), dtype=np.uint8)
    image[:36, :, :] = np.array([135, 206, 235], dtype=np.uint8)
    image[24:40, 58:72, :] = np.array([20, 84, 136], dtype=np.uint8)

    detections = detector(image, {'width': 128, 'height': 72})

    assert detections
    assert detections[0]['entity_type'] == 'drone'
    assert detections[0]['bbox']['width'] > 0.0


def test_blue_dominant_detector_rejects_bright_sky_and_finds_drone_blob():
    detector = BlueDominantBlobDetector(
        min_pixels=8,
        max_bbox_area=0.15,
        entity_type='drone',
    )
    image = np.zeros((72, 128, 3), dtype=np.uint8)
    image[:40, :, :] = np.array([135, 206, 235], dtype=np.uint8)
    image[28:44, 52:68, :] = np.array([26, 108, 170], dtype=np.uint8)

    detections = detector(image, {'width': 128, 'height': 72})

    assert detections
    assert detections[0]['entity_type'] == 'drone'
    bbox = detections[0]['bbox']
    assert bbox['width'] * bbox['height'] < 0.15


def test_front_proximity_sensor_detects_obstacle():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Proximity Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [
            {
                'id': 'wall_ahead',
                'type': 'box',
                'position': [0, 2.0, -2.0],
                'size': [1.0, 1.0, 1.0],
                'color': '#aaaaaa',
                'mass': 0,
            }
        ],
        'vehicles': [
            {
                'id': 'drone_1',
                'type': 'drone',
                'position': [0, 2.0, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'script': None,
            }
        ],
    })

    drone = _require_vehicle(scene, 'drone_1')
    reading = drone.get_proximity_sensor_reading('front_center_proximity')

    assert reading is not None
    assert reading['hit'] is True
    assert reading['target_entity_id'] == 'wall_ahead'
    assert reading['distance'] < reading['max_distance']


def test_patrol_switches_to_obstacle_avoidance_when_blocked():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Patrol Avoidance Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [
            {
                'id': 'wall_ahead',
                'type': 'box',
                'position': [0, 3.0, -1.8],
                'size': [1.0, 1.0, 1.0],
                'color': '#aaaaaa',
                'mass': 0,
            }
        ],
        'vehicles': [
            {
                'id': 'drone_1',
                'type': 'drone',
                'position': [0, 3.0, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'script': None,
            }
        ],
    })

    drone = _require_vehicle(scene, 'drone_1')
    script = SimplePatrol()
    script._bind_vehicle(drone)
    script.on_start()
    script.phase = 'forward_leg'
    script.phase_started_at = 0.0
    script._elapsed_time = 1.0

    script.on_update(1.0 / 60.0)

    assert script.phase == 'avoid_obstacle'
    assert abs(drone._current_input['yaw']) > 0.0
    assert drone._current_input['move_forward'] > 0.0


def test_template_scripts_load_module_local_classes():
    backend_dir = os.path.normpath(os.path.join(os.path.dirname(__file__), '..'))
    cwd = os.getcwd()
    os.chdir(backend_dir)
    try:
        sim = Simulation()
        sim.load_scene('config/default_scene.json')
        sim._add_vehicle_from_template('drone_patrol')
        sim._add_vehicle_from_template('rover_target_follower')

        loaded = sim.script_manager.get_loaded_scripts()

        patrol_script = loaded['patrol_1']
        follower_script = loaded['follower_1']

        assert patrol_script['class'] == 'SimplePatrol'
        assert follower_script['class'] == 'TargetFollowRover'
    finally:
        os.chdir(cwd)


def test_scene_exposes_attached_and_dynamic_aruco_markers():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Scene',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'aruco_markers': [
            {
                'id': 'marker_free',
                'aruco_id': 7,
                'position': [0.0, 2.0, -1.0],
                'size': [0.8, 0.8],
                'rotation': [0, 180, 0],
                'motion': {
                    'pattern': 'oscillate',
                    'amplitude': [0.0, 0.0, 1.0],
                    'frequency': 0.5,
                },
            }
        ],
        'vehicles': [
            {
                'id': 'drone_1',
                'type': 'drone',
                'position': [0, 2.0, 0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'aruco_markers': [
                    {
                        'id': 'drone_1_tag',
                        'aruco_id': 11,
                        'mount': {
                            'position': [0.0, 0.0, 0.3],
                            'rotation': [0, 180, 0],
                        },
                        'size': [0.4, 0.4],
                    }
                ],
            }
        ],
    })

    init_data = scene.get_init_data()['data']
    markers = {marker['id']: marker for marker in init_data['aruco_markers']}

    assert 'marker_free' in markers
    assert 'drone_1_tag' in markers
    assert markers['drone_1_tag']['attach_to'] == 'drone_1'

    before = scene.get_state_update()['data']['aruco_markers']['marker_free']['position']
    scene.update_dynamic_entities(0.5)
    after = scene.get_state_update()['data']['aruco_markers']['marker_free']['position']
    assert before != after


@pytest.mark.skipif(not is_aruco_supported(), reason='OpenCV ArUco non disponibile')
def test_detect_aruco_marker_from_raw_frame():
    image = np.full((320, 320, 3), 255, dtype=np.uint8)
    from scripting.aruco import ensure_aruco_images

    output_dir = os.path.join(_config_dir(), '..', 'tests', '_tmp_aruco')
    os.makedirs(output_dir, exist_ok=True)
    ensure_aruco_images(output_dir, marker_ids=[7])

    import cv2
    marker = cv2.imread(os.path.join(output_dir, '7.png'), cv2.IMREAD_GRAYSCALE)
    assert marker is not None
    image[:, :, 0] = marker
    image[:, :, 1] = marker
    image[:, :, 2] = marker

    frame = make_raw_camera_frame(320, 320, image.tobytes())
    detections = detect_aruco_in_frame(frame)

    assert detections
    assert detections[0]['marker_id'] == 7


def test_scene_supports_aruco_vehicle_type_and_scaling_input():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Vehicle Scene',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': [
            {
                'id': 'aruco_target_1',
                'type': 'aruco_vehicle',
                'position': [0.0, 2.0, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'aruco_vehicle_default.json',
                'script': None,
            }
        ],
    })

    vehicle = _require_vehicle(scene, 'aruco_target_1')
    before = vehicle.get_state()['marker_scale']
    vehicle.apply_input({'scale_delta': 1.0})
    vehicle.update(1.0)
    after = vehicle.get_state()['marker_scale']

    assert after > before


@pytest.mark.skipif(not is_aruco_supported(), reason='OpenCV ArUco non disponibile')
def test_aruco_follow_drone_publishes_overlay_and_debug_vector():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Follow Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': [
            {
                'id': 'drone_follower',
                'type': 'drone',
                'position': [0.0, 2.0, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'script': None,
            }
        ],
    })

    drone = _require_vehicle(scene, 'drone_follower')
    script = ArucoFollowDrone()
    script._bind_vehicle(drone)
    script._bind_script_config({
        'camera_id': 'front_cam',
        'target_marker_id': 7,
        'detector_interval': 0.1,
    })
    script.on_start()

    from scripting.aruco import ensure_aruco_images

    output_dir = os.path.join(_config_dir(), '..', 'tests', '_tmp_aruco_follow')
    os.makedirs(output_dir, exist_ok=True)
    ensure_aruco_images(output_dir, marker_ids=[7])

    import cv2
    marker = cv2.imread(os.path.join(output_dir, '7.png'), cv2.IMREAD_GRAYSCALE)
    rgb = cv2.cvtColor(marker, cv2.COLOR_GRAY2RGB)
    scene.set_raw_camera_frame(
        'drone_follower',
        'front_cam',
        make_raw_camera_frame(rgb.shape[1], rgb.shape[0], rgb.tobytes()),
    )

    script.on_update(1.0 / 60.0)
    state = drone.get_state()
    overlay = state['camera_overlays'].get('front_cam')

    assert overlay is not None
    assert overlay['detections']
    assert overlay['detections'][0]['label'] == 'aruco:7'
    assert overlay['meta']['target_marker_id'] == 7
    assert state['debug_vector']['active'] is True


@pytest.mark.skipif(not is_aruco_supported(), reason='OpenCV ArUco non disponibile')
def test_aruco_spotter_drone_publishes_overlay_without_touching_manual_inputs():
    engine = PhysicsEngine()
    engine.initialize()
    scene = Scene(engine, config_dir=_config_dir())
    scene.load_from_dict({
        'name': 'Aruco Spotter Test',
        'ground': {'width': 20, 'depth': 20},
        'obstacles': [],
        'vehicles': [
            {
                'id': 'drone_spotter',
                'type': 'drone',
                'position': [0.0, 2.0, 0.0],
                'rotation': [0, 0, 0],
                'config_file': 'drone_default.json',
                'script': None,
            }
        ],
    })

    drone = _require_vehicle(scene, 'drone_spotter')
    drone.apply_input({'move_forward': 0.35, 'yaw': -0.2})

    script = ArucoSpotterDrone()
    script._bind_vehicle(drone)
    script._bind_script_config({
        'camera_id': 'front_cam',
        'target_marker_id': 7,
        'detector_interval': 0.1,
    })
    script.on_start()

    from scripting.aruco import ensure_aruco_images

    output_dir = os.path.join(_config_dir(), '..', 'tests', '_tmp_aruco_spotter')
    os.makedirs(output_dir, exist_ok=True)
    ensure_aruco_images(output_dir, marker_ids=[7])

    import cv2
    marker = cv2.imread(os.path.join(output_dir, '7.png'), cv2.IMREAD_GRAYSCALE)
    rgb = cv2.cvtColor(marker, cv2.COLOR_GRAY2RGB)
    scene.set_raw_camera_frame(
        'drone_spotter',
        'front_cam',
        make_raw_camera_frame(rgb.shape[1], rgb.shape[0], rgb.tobytes()),
    )

    script.on_update(1.0 / 60.0)
    state = drone.get_state()
    overlay = state['camera_overlays'].get('front_cam')

    assert overlay is not None
    assert overlay['detections']
    assert state['debug_vector']['active'] is True
    assert drone._current_input['move_forward'] == pytest.approx(0.35)
    assert drone._current_input['yaw'] == pytest.approx(-0.2)