"""
physics_engine.py — Motore fisico arcade.

I veicoli impostano set_velocity() con la velocità desiderata.
L'engine applica damping, gravità opzionale e collisioni AABB.
Coordinate: Y-up, quaternioni [x, y, z, w].
Dipendenze: solo numpy.
"""

import numpy as np
import math
import time


def create_physics_engine():
    """Factory: crea il motore fisico arcade."""
    return PhysicsEngine()


class _Body:
    """Corpo fisico nel mondo arcade."""
    __slots__ = (
        'id', 'position', 'rotation', 'is_static',
        'shape', 'half_extents', 'radius', 'height',
        'local_collision_boxes',
        'velocity', 'angular_velocity',
        'linear_damping', 'angular_damping',
        'on_ground',
    )

    def __init__(self, body_id, position, mass, shape,
                 half_extents=None, radius=None, height=None,
                 local_collision_boxes=None):
        self.id = body_id
        self.position = np.array(position, dtype=float)
        self.rotation = np.array([0.0, 0.0, 0.0, 1.0])
        self.is_static = (mass == 0)
        self.shape = shape

        if shape == 'plane':
            self.half_extents = np.array([1000.0, 0.0, 1000.0])
        elif half_extents is not None:
            self.half_extents = np.array(half_extents, dtype=float)
        elif radius is not None:
            r = float(radius)
            self.half_extents = np.array([r, r, r])
        else:
            self.half_extents = np.array([0.5, 0.5, 0.5])

        self.radius = radius or 0.5
        self.height = height or 1.0
        self.local_collision_boxes = local_collision_boxes or []
        self.velocity = np.zeros(3)
        self.angular_velocity = np.zeros(3)
        self.linear_damping = 0.0
        self.angular_damping = 0.0
        self.on_ground = False


class PhysicsEngine:
    """
    Motore fisico arcade.

    I veicoli chiamano set_velocity() ogni frame. Il damping
    riduce la velocità a zero quando smettono.
    """

    def __init__(self):
        self._bodies: dict[int, _Body] = {}
        self._next_id = 0
        self._has_ground = False
        self._ground_bounds: tuple[float, float] | None = None
        self._gravity_enabled = set()
        self._gravity = -15.0
        self._timing_enabled = False
        self._last_step_metrics: dict = {}
        self._last_collisions: list[dict] = []

    def initialize(self):
        self._bodies.clear()
        self._next_id = 0
        self._gravity_enabled.clear()
        self._ground_bounds = None
        self._last_collisions = []

    def shutdown(self):
        self._bodies.clear()
        self._ground_bounds = None
        self._last_step_metrics = {}
        self._last_collisions = []

    def set_timing_enabled(self, enabled: bool):
        self._timing_enabled = enabled
        if not enabled:
            self._last_step_metrics = {}

    def get_body_counts(self) -> dict:
        dynamic_bodies = 0
        static_bodies = 0
        plane_bodies = 0
        local_box_bodies = 0

        for body in self._bodies.values():
            if body.shape == 'plane':
                plane_bodies += 1
                continue
            if body.is_static:
                static_bodies += 1
            else:
                dynamic_bodies += 1
            if body.local_collision_boxes:
                local_box_bodies += 1

        return {
            "total_bodies": len(self._bodies),
            "dynamic_bodies": dynamic_bodies,
            "static_bodies": static_bodies,
            "plane_bodies": plane_bodies,
            "local_box_bodies": local_box_bodies,
        }

    def get_last_step_metrics(self) -> dict:
        return dict(self._last_step_metrics)

    def remove_body(self, body_id: int):
        body = self._bodies.pop(body_id, None)
        if not body:
            return
        self._gravity_enabled.discard(body_id)
        if body.shape == 'plane':
            self._has_ground = any(b.shape == 'plane' for b in self._bodies.values())
            if not self._has_ground:
                self._ground_bounds = None

    # ── Creazione corpi ──

    def _new_id(self) -> int:
        self._next_id += 1
        return self._next_id

    def create_ground_plane(self, width: float | None = None, depth: float | None = None) -> int:
        body_id = self._new_id()
        self._bodies[body_id] = _Body(body_id, [0, 0, 0], mass=0, shape='plane')
        self._has_ground = True
        if width is not None and depth is not None:
            self._ground_bounds = (max(0.5, float(width) * 0.5), max(0.5, float(depth) * 0.5))
        else:
            self._ground_bounds = None
        return body_id

    def _is_inside_ground_bounds(self, position) -> bool:
        if self._ground_bounds is None:
            return True
        half_width, half_depth = self._ground_bounds
        return abs(float(position[0])) <= half_width and abs(float(position[2])) <= half_depth

    def create_box(self, position, half_extents, mass=0, local_collision_boxes=None, **_kw) -> int:
        body_id = self._new_id()
        self._bodies[body_id] = _Body(
            body_id, position, mass, 'box', half_extents=half_extents,
            local_collision_boxes=local_collision_boxes)
        return body_id

    def create_cylinder(self, position, radius, height, mass=0) -> int:
        body_id = self._new_id()
        he = [radius, height / 2, radius]
        self._bodies[body_id] = _Body(
            body_id, position, mass, 'cylinder',
            half_extents=he, radius=radius, height=height)
        return body_id

    def create_sphere(self, position, radius, mass=0) -> int:
        body_id = self._new_id()
        self._bodies[body_id] = _Body(
            body_id, position, mass, 'sphere', radius=radius)
        return body_id

    # ── Velocità ──

    def set_velocity(self, body_id: int, linear=None, angular=None):
        """Imposta la velocità corrente del corpo."""
        body = self._bodies.get(body_id)
        if not body or body.is_static:
            return
        if linear is not None:
            body.velocity = np.array(linear, dtype=float)
        if angular is not None:
            body.angular_velocity = np.array(angular, dtype=float)

    def get_velocity(self, body_id: int):
        body = self._bodies.get(body_id)
        if body:
            return body.velocity.tolist(), body.angular_velocity.tolist()
        return [0, 0, 0], [0, 0, 0]

    # ── Stato ──

    def get_position(self, body_id: int) -> list:
        body = self._bodies.get(body_id)
        return body.position.tolist() if body else [0, 0, 0]

    def get_rotation(self, body_id: int) -> list:
        body = self._bodies.get(body_id)
        return body.rotation.tolist() if body else [0, 0, 0, 1]

    def get_state(self, body_id: int):
        body = self._bodies.get(body_id)
        if body:
            return body.position.tolist(), body.rotation.tolist()
        return [0, 0, 0], [0, 0, 0, 1]

    def is_on_ground(self, body_id: int) -> bool:
        body = self._bodies.get(body_id)
        return body.on_ground if body else False

    # ── Configurazione ──

    def set_damping(self, body_id: int, linear=None, angular=None):
        body = self._bodies.get(body_id)
        if body:
            if linear is not None:
                body.linear_damping = linear
            if angular is not None:
                body.angular_damping = angular

    def enable_gravity(self, body_id: int, enabled: bool = True):
        if enabled:
            self._gravity_enabled.add(body_id)
        else:
            self._gravity_enabled.discard(body_id)

    def reset_body(self, body_id: int, position, rotation=None):
        body = self._bodies.get(body_id)
        if body:
            body.position = np.array(position, dtype=float)
            body.rotation = np.array(rotation or [0, 0, 0, 1], dtype=float)
            body.velocity = np.zeros(3)
            body.angular_velocity = np.zeros(3)

    # ── Retrocompatibilità (entity.py, scene.py, base_vehicle.py) ──

    def get_body_state(self, body_id: int):
        return self.get_state(body_id)

    def get_body_velocity(self, body_id: int):
        return self.get_velocity(body_id)

    def set_body_dynamics(self, body_id: int, **kwargs):
        body = self._bodies.get(body_id)
        if not body:
            return
        if 'linearDamping' in kwargs:
            body.linear_damping = kwargs['linearDamping']
        if 'angularDamping' in kwargs:
            body.angular_damping = kwargs['angularDamping']

    def apply_force(self, body_id: int, force, position=None):
        """Retrocompatibilità: converte forza in impulso di velocità."""
        body = self._bodies.get(body_id)
        if body and not body.is_static:
            body.velocity += np.array(force, dtype=float) / 60.0

    def apply_torque(self, body_id: int, torque):
        """Retrocompatibilità: converte coppia in impulso angolare."""
        body = self._bodies.get(body_id)
        if body and not body.is_static:
            body.angular_velocity += np.array(torque, dtype=float) / 60.0

    # ── Collisioni ──

    def get_collisions(self) -> list:
        return [collision.copy() for collision in self._last_collisions]

    def _record_collision(self,
                          body_a: _Body,
                          body_b: _Body,
                          normal: np.ndarray | None = None,
                          force: float | None = None):
        if body_a.shape == 'plane' or body_b.shape == 'plane':
            return

        collision_normal = normal
        if collision_normal is None:
            diff = body_a.position - body_b.position
            dist = np.linalg.norm(diff)
            collision_normal = diff / dist if dist > 0.001 else np.array([0.0, 1.0, 0.0], dtype=float)

        collision_force = force
        if collision_force is None:
            collision_force = max(np.linalg.norm(body_a.velocity), np.linalg.norm(body_b.velocity)) * 5.0

        self._last_collisions.append({
            "body_a": body_a.id,
            "body_b": body_b.id,
            "position": ((body_a.position + body_b.position) / 2.0).tolist(),
            "normal": np.array(collision_normal, dtype=float).tolist(),
            "force": float(collision_force),
        })

    def _get_aabb_half_extents(self, body: _Body) -> np.ndarray:
        """World-space AABB half extents for the body, accounting for yaw."""
        return self._get_aabb_half_extents_for_rotation(
            body.shape, body.half_extents, body.rotation)

    @staticmethod
    def _get_aabb_half_extents_for_rotation(shape: str,
                                            half_extents: np.ndarray,
                                            rotation: np.ndarray) -> np.ndarray:
        half = np.array(half_extents, dtype=float)
        if shape != 'box':
            return half

        qx, qy, qz, qw = rotation
        siny_cosp = 2.0 * (qw * qy + qx * qz)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        cos_yaw = abs(math.cos(yaw))
        sin_yaw = abs(math.sin(yaw))

        return np.array([
            cos_yaw * half[0] + sin_yaw * half[2],
            half[1],
            sin_yaw * half[0] + cos_yaw * half[2],
        ])

    @staticmethod
    def _quat_rotate_vector(q: np.ndarray, v: np.ndarray) -> np.ndarray:
        uv = np.cross(q[:3], v)
        uuv = np.cross(q[:3], uv)
        return v + 2.0 * (q[3] * uv + uuv)

    @staticmethod
    def _quat_conjugate(q: np.ndarray) -> np.ndarray:
        return np.array([-q[0], -q[1], -q[2], q[3]], dtype=float)

    def _quat_rotate_inverse_vector(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        return self._quat_rotate_vector(self._quat_conjugate(q), v)

    @staticmethod
    def _boxes_overlap(a_pos: np.ndarray, a_half: np.ndarray,
                       b_pos: np.ndarray, b_half: np.ndarray) -> bool:
        for ax in range(3):
            if (a_pos[ax] + a_half[ax] <= b_pos[ax] - b_half[ax] or
                    b_pos[ax] + b_half[ax] <= a_pos[ax] - a_half[ax]):
                return False
        return True

    def _get_collision_boxes(self, body: _Body) -> list[tuple[np.ndarray, np.ndarray]]:
        return self._get_collision_boxes_at(body, body.position, body.rotation)

    def _get_collision_boxes_aabb(self,
                                  boxes: list[tuple[np.ndarray, np.ndarray]]) -> tuple[np.ndarray, np.ndarray]:
        bounds_min = None
        bounds_max = None

        for center, half in boxes:
            box_min = center - half
            box_max = center + half
            bounds_min = box_min if bounds_min is None else np.minimum(bounds_min, box_min)
            bounds_max = box_max if bounds_max is None else np.maximum(bounds_max, box_max)

        if bounds_min is None or bounds_max is None:
            zero = np.zeros(3, dtype=float)
            return zero, zero

        center = (bounds_min + bounds_max) * 0.5
        half = (bounds_max - bounds_min) * 0.5
        return center, half

    def _get_oriented_collision_boxes(self, body: _Body):
        return self._get_oriented_collision_boxes_at(body, body.position, body.rotation)

    def _get_collision_boxes_at(self, body: _Body,
                                position: np.ndarray,
                                rotation: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
        position = np.array(position, dtype=float)
        rotation = np.array(rotation, dtype=float)
        if not body.local_collision_boxes:
            return [(
                position.copy(),
                self._get_aabb_half_extents_for_rotation(body.shape, body.half_extents, rotation)
            )]

        boxes = []
        for box in body.local_collision_boxes:
            local_center = np.array(box['center'], dtype=float)
            local_half = np.array(box['half_extents'], dtype=float)
            world_center = position + self._quat_rotate_vector(rotation, local_center)
            world_half = self._get_aabb_half_extents_for_rotation('box', local_half, rotation)
            boxes.append((world_center, world_half))
        return boxes

    def _get_oriented_collision_boxes_at(self, body: _Body,
                                         position: np.ndarray,
                                         rotation: np.ndarray):
        position = np.array(position, dtype=float)
        rotation = np.array(rotation, dtype=float)

        if body.shape != 'box':
            return [(position.copy(), self._get_aabb_half_extents_for_rotation(body.shape, body.half_extents, rotation), rotation)]

        if not body.local_collision_boxes:
            return [(position.copy(), np.array(body.half_extents, dtype=float), rotation)]

        boxes = []
        for box in body.local_collision_boxes:
            local_center = np.array(box['center'], dtype=float)
            local_half = np.array(box['half_extents'], dtype=float)
            world_center = position + self._quat_rotate_vector(rotation, local_center)
            boxes.append((world_center, local_half, rotation))
        return boxes

    @staticmethod
    def _normalize_xz(vector: np.ndarray) -> np.ndarray:
        axis = np.array([vector[0], vector[2]], dtype=float)
        norm = np.linalg.norm(axis)
        if norm < 1e-8:
            return np.array([1.0, 0.0], dtype=float)
        return axis / norm

    def _get_box_xz_axes(self, rotation: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        local_x = self._quat_rotate_vector(rotation, np.array([1.0, 0.0, 0.0], dtype=float))
        local_z = self._quat_rotate_vector(rotation, np.array([0.0, 0.0, 1.0], dtype=float))
        return self._normalize_xz(local_x), self._normalize_xz(local_z)

    @staticmethod
    def _clamp_value(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(maximum, value))

    def _resolve_box_list_contact(self,
                                  body_a: _Body,
                                  body_b: _Body) -> tuple[np.ndarray, float] | None:
        min_overlap = float('inf')
        best_normal = None

        for a_center, a_half in self._get_collision_boxes(body_a):
            for b_center, b_half in self._get_collision_boxes(body_b):
                if not self._boxes_overlap(a_center, a_half, b_center, b_half):
                    continue
                for ax in range(3):
                    overlap = (
                        min(a_center[ax] + a_half[ax], b_center[ax] + b_half[ax]) -
                        max(a_center[ax] - a_half[ax], b_center[ax] - b_half[ax])
                    )
                    if overlap < min_overlap:
                        min_overlap = overlap
                        direction = -1.0 if a_center[ax] < b_center[ax] else 1.0
                        best_normal = np.zeros(3, dtype=float)
                        best_normal[ax] = direction

        if best_normal is None:
            return None
        return best_normal, min_overlap

    def _resolve_sphere_sphere_contact(self,
                                       body_a: _Body,
                                       body_b: _Body) -> tuple[np.ndarray, float] | None:
        delta = body_b.position - body_a.position
        distance = np.linalg.norm(delta)
        min_distance = body_a.radius + body_b.radius
        penetration = min_distance - distance
        if penetration <= 0.0:
            return None

        if distance > 1e-8:
            normal = -delta / distance
        else:
            normal = np.array([1.0, 0.0, 0.0], dtype=float)
        return normal, penetration

    def _resolve_sphere_box_contact(self,
                                    sphere: _Body,
                                    box: _Body) -> tuple[np.ndarray, float] | None:
        return self._resolve_sphere_against_oriented_box(
            sphere.position,
            sphere.radius,
            box.position,
            box.half_extents,
            box.rotation,
        )

    def _resolve_sphere_against_oriented_box(self,
                                             sphere_center: np.ndarray,
                                             sphere_radius: float,
                                             box_center: np.ndarray,
                                             box_half_extents: np.ndarray,
                                             box_rotation: np.ndarray) -> tuple[np.ndarray, float] | None:
        relative = sphere_center - box_center
        local_point = self._quat_rotate_inverse_vector(box_rotation, relative)
        clamped_local = np.array([
            self._clamp_value(local_point[0], -box_half_extents[0], box_half_extents[0]),
            self._clamp_value(local_point[1], -box_half_extents[1], box_half_extents[1]),
            self._clamp_value(local_point[2], -box_half_extents[2], box_half_extents[2]),
        ], dtype=float)
        closest_world = box_center + self._quat_rotate_vector(box_rotation, clamped_local)
        delta = sphere_center - closest_world
        distance = np.linalg.norm(delta)

        if distance <= 1e-8:
            local_abs = np.abs(local_point)
            distances_to_faces = box_half_extents - local_abs
            if np.any(distances_to_faces < 0.0):
                return None
            axis = int(np.argmin(distances_to_faces))
            normal_local = np.zeros(3, dtype=float)
            normal_local[axis] = 1.0 if local_point[axis] >= 0.0 else -1.0
            normal = self._quat_rotate_vector(box_rotation, normal_local)
            penetration = sphere_radius + distances_to_faces[axis]
            return normal, penetration

        penetration = sphere_radius - distance
        if penetration <= 0.0:
            return None
        return delta / distance, penetration

    def _resolve_cylinder_cylinder_contact(self,
                                           body_a: _Body,
                                           body_b: _Body) -> tuple[np.ndarray, float] | None:
        delta = body_a.position - body_b.position
        overlap_y = (body_a.half_extents[1] + body_b.half_extents[1]) - abs(delta[1])
        if overlap_y <= 0.0:
            return None

        delta_xz = np.array([delta[0], delta[2]], dtype=float)
        distance_xz = np.linalg.norm(delta_xz)
        overlap_xz = (body_a.radius + body_b.radius) - distance_xz
        if overlap_xz <= 0.0:
            return None

        if overlap_y <= overlap_xz:
            normal = np.array([0.0, 1.0 if delta[1] >= 0.0 else -1.0, 0.0], dtype=float)
            return normal, overlap_y

        if distance_xz > 1e-8:
            normal_xz = delta_xz / distance_xz
        else:
            normal_xz = np.array([1.0, 0.0], dtype=float)
        normal = np.array([normal_xz[0], 0.0, normal_xz[1]], dtype=float)
        return normal, overlap_xz

    def _resolve_cylinder_box_contact(self,
                                      cylinder: _Body,
                                      box: _Body) -> tuple[np.ndarray, float] | None:
        return self._resolve_cylinder_against_oriented_box(
            cylinder.position,
            cylinder.radius,
            cylinder.half_extents[1],
            box.position,
            box.half_extents,
            box.rotation,
        )

    def _resolve_cylinder_against_oriented_box(self,
                                               cylinder_center: np.ndarray,
                                               cylinder_radius: float,
                                               cylinder_half_height: float,
                                               box_center: np.ndarray,
                                               box_half_extents: np.ndarray,
                                               box_rotation: np.ndarray) -> tuple[np.ndarray, float] | None:
        relative = cylinder_center - box_center
        local_center = self._quat_rotate_inverse_vector(box_rotation, relative)
        overlap_y = (cylinder_half_height + box_half_extents[1]) - abs(local_center[1])
        if overlap_y <= 0.0:
            return None

        closest_x = self._clamp_value(local_center[0], -box_half_extents[0], box_half_extents[0])
        closest_z = self._clamp_value(local_center[2], -box_half_extents[2], box_half_extents[2])
        delta_xz = np.array([local_center[0] - closest_x, local_center[2] - closest_z], dtype=float)
        distance_xz = np.linalg.norm(delta_xz)

        if distance_xz > 1e-8:
            overlap_xz = cylinder_radius - distance_xz
            if overlap_xz <= 0.0:
                return None
            normal_local = np.array([delta_xz[0] / distance_xz, 0.0, delta_xz[1] / distance_xz], dtype=float)
            normal = self._quat_rotate_vector(box_rotation, normal_local)
            return normal, min(overlap_xz, overlap_y) if overlap_y <= overlap_xz else overlap_xz

        dx_face = box_half_extents[0] - abs(local_center[0])
        dz_face = box_half_extents[2] - abs(local_center[2])
        if dx_face < 0.0 or dz_face < 0.0:
            return None
        if overlap_y <= min(dx_face + cylinder_radius, dz_face + cylinder_radius):
            normal_local = np.array([0.0, 1.0 if local_center[1] >= 0.0 else -1.0, 0.0], dtype=float)
            return self._quat_rotate_vector(box_rotation, normal_local), overlap_y

        if dx_face < dz_face:
            normal_local = np.array([1.0 if local_center[0] >= 0.0 else -1.0, 0.0, 0.0], dtype=float)
            penetration = cylinder_radius + dx_face
        else:
            normal_local = np.array([0.0, 0.0, 1.0 if local_center[2] >= 0.0 else -1.0], dtype=float)
            penetration = cylinder_radius + dz_face
        return self._quat_rotate_vector(box_rotation, normal_local), penetration

    def _resolve_compound_against_sphere_contact(self,
                                                 compound: _Body,
                                                 sphere: _Body) -> tuple[np.ndarray, float] | None:
        min_penetration = float('inf')
        best_normal = None

        for box_center, local_half, box_rotation in self._get_oriented_collision_boxes(compound):
            result = self._resolve_sphere_against_oriented_box(
                sphere.position,
                sphere.radius,
                box_center,
                local_half,
                box_rotation,
            )
            if result is None:
                continue
            normal, penetration = result
            if penetration < min_penetration:
                min_penetration = penetration
                best_normal = -normal

        if best_normal is None:
            return None
        return best_normal, min_penetration

    def _resolve_compound_against_cylinder_contact(self,
                                                   compound: _Body,
                                                   cylinder: _Body) -> tuple[np.ndarray, float] | None:
        min_penetration = float('inf')
        best_normal = None

        for box_center, local_half, box_rotation in self._get_oriented_collision_boxes(compound):
            result = self._resolve_cylinder_against_oriented_box(
                cylinder.position,
                cylinder.radius,
                cylinder.half_extents[1],
                box_center,
                local_half,
                box_rotation,
            )
            if result is None:
                continue
            normal, penetration = result
            if penetration < min_penetration:
                min_penetration = penetration
                best_normal = -normal

        if best_normal is None:
            return None
        return best_normal, min_penetration

    def _generate_contact(self,
                          body_a: _Body,
                          body_b: _Body) -> tuple[np.ndarray, float, str] | None:
        if body_a.local_collision_boxes and body_b.shape == 'sphere':
            result = self._resolve_compound_against_sphere_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, 'compound_sphere'

        if body_b.local_collision_boxes and body_a.shape == 'sphere':
            result = self._resolve_compound_against_sphere_contact(body_b, body_a)
            if result is None:
                return None
            normal, penetration = result
            return -normal, penetration, 'compound_sphere'

        if body_a.local_collision_boxes and body_b.shape == 'cylinder':
            result = self._resolve_compound_against_cylinder_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, 'compound_cylinder'

        if body_b.local_collision_boxes and body_a.shape == 'cylinder':
            result = self._resolve_compound_against_cylinder_contact(body_b, body_a)
            if result is None:
                return None
            normal, penetration = result
            return -normal, penetration, 'compound_cylinder'

        if body_a.local_collision_boxes or body_b.local_collision_boxes:
            result = self._resolve_box_list_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, "box_list"

        pair = (body_a.shape, body_b.shape)

        if pair == ('sphere', 'sphere'):
            result = self._resolve_sphere_sphere_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, 'sphere_sphere'

        if pair == ('sphere', 'box'):
            result = self._resolve_sphere_box_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, 'sphere_box'

        if pair == ('box', 'sphere'):
            result = self._resolve_sphere_box_contact(body_b, body_a)
            if result is None:
                return None
            normal, penetration = result
            return -normal, penetration, 'sphere_box'

        if pair == ('cylinder', 'cylinder'):
            result = self._resolve_cylinder_cylinder_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, 'cylinder_cylinder'

        if pair == ('cylinder', 'box'):
            result = self._resolve_cylinder_box_contact(body_a, body_b)
            if result is None:
                return None
            normal, penetration = result
            return normal, penetration, 'cylinder_box'

        if pair == ('box', 'cylinder'):
            result = self._resolve_cylinder_box_contact(body_b, body_a)
            if result is None:
                return None
            normal, penetration = result
            return -normal, penetration, 'cylinder_box'

        result = self._resolve_box_list_contact(body_a, body_b)
        if result is None:
            return None
        normal, penetration = result
        return normal, penetration, 'aabb_fallback'

    @staticmethod
    def _is_rounded_contact_pair(body_a: _Body, body_b: _Body) -> bool:
        rounded_shapes = {'sphere', 'cylinder'}
        return body_a.shape in rounded_shapes or body_b.shape in rounded_shapes

    def _resolve_oriented_box_against_static(self,
                                             body_center: np.ndarray,
                                             body_local_half: np.ndarray,
                                             body_rotation: np.ndarray,
                                             other_center: np.ndarray,
                                             other_half: np.ndarray):
        delta_y = body_center[1] - other_center[1]
        overlap_y = (body_local_half[1] + other_half[1]) - abs(delta_y)
        if overlap_y <= 0.0:
            return None

        local_x_axis, local_z_axis = self._get_box_xz_axes(body_rotation)
        delta_xz = np.array([
            body_center[0] - other_center[0],
            body_center[2] - other_center[2],
        ], dtype=float)

        min_overlap = overlap_y
        normal = np.array([0.0, 1.0 if delta_y >= 0.0 else -1.0, 0.0], dtype=float)
        axes = [
            np.array([1.0, 0.0], dtype=float),
            np.array([0.0, 1.0], dtype=float),
            local_x_axis,
            local_z_axis,
        ]

        for axis in axes:
            body_radius = (
                body_local_half[0] * abs(np.dot(axis, local_x_axis)) +
                body_local_half[2] * abs(np.dot(axis, local_z_axis))
            )
            other_radius = other_half[0] * abs(axis[0]) + other_half[2] * abs(axis[1])
            distance = np.dot(delta_xz, axis)
            overlap = (body_radius + other_radius) - abs(distance)
            if overlap <= 0.0:
                return None
            if overlap < min_overlap:
                direction = 1.0 if distance >= 0.0 else -1.0
                min_overlap = overlap
                normal = np.array([axis[0] * direction, 0.0, axis[1] * direction], dtype=float)

        return normal, min_overlap

    @staticmethod
    def _compute_static_axis_resolution(body_center: np.ndarray,
                                        body_half: np.ndarray,
                                        previous_center: np.ndarray,
                                        previous_half: np.ndarray,
                                        other_center: np.ndarray,
                                        other_half: np.ndarray,
                                        movement: np.ndarray) -> tuple[int, float, float]:
        eps = 1e-6
        directional_candidates = []
        fallback_candidates = []

        for ax in range(3):
            a_min = body_center[ax] - body_half[ax]
            a_max = body_center[ax] + body_half[ax]
            b_min = other_center[ax] - other_half[ax]
            b_max = other_center[ax] + other_half[ax]

            push_pos = b_max - a_min
            push_neg = a_max - b_min

            if push_pos < push_neg:
                fallback_push = push_pos
                fallback_dir = 1.0
            else:
                fallback_push = push_neg
                fallback_dir = -1.0
            fallback_candidates.append((fallback_push, ax, fallback_dir))

            prev_min = previous_center[ax] - previous_half[ax]
            prev_max = previous_center[ax] + previous_half[ax]
            delta = movement[ax]

            if prev_max <= b_min + eps and delta > eps:
                directional_candidates.append((-delta, push_neg, ax, -1.0))
            elif prev_min >= b_max - eps and delta < -eps:
                directional_candidates.append((-abs(delta), push_pos, ax, 1.0))

        if directional_candidates:
            directional_candidates.sort()
            _, push, axis, direction = directional_candidates[0]
            return axis, push, direction

        fallback_candidates.sort()
        push, axis, direction = fallback_candidates[0]
        return axis, push, direction

    # ── Step ──

    # Skin: tiny gap left after push-out to prevent re-triggering.
    _SKIN = 0.002

    def step(self, dt: float = 1.0 / 60.0):
        timed = self._timing_enabled
        step_start = time.perf_counter() if timed else 0.0
        self._last_collisions = []
        statics = [b for b in self._bodies.values()
                    if b.is_static and b.shape != 'plane']
        static_collision_data = {
            body.id: {
                "boxes": self._get_collision_boxes(body),
            }
            for body in statics
        }
        for body_id, data in static_collision_data.items():
            broad_center, broad_half = self._get_collision_boxes_aabb(data["boxes"])
            data["broad_center"] = broad_center
            data["broad_half"] = broad_half
        prepare_statics_ms = (time.perf_counter() - step_start) * 1000.0 if timed else 0.0

        clamp_velocity_ms = 0.0
        integrate_motion_ms = 0.0
        ground_clamp_ms = 0.0
        push_out_static_ms = 0.0
        dynamic_collisions_ms = 0.0
        final_ground_clamp_ms = 0.0
        narrowphase_ms = 0.0
        dynamic_response_ms = 0.0
        static_contact_generation_ms = 0.0
        step_counters = {
            "dynamic_broadphase_pairs": 0,
            "dynamic_narrowphase_tests": 0,
            "dynamic_contacts_resolved": 0,
            "rounded_contact_tests": 0,
            "rounded_contact_hits": 0,
        }

        for body in self._bodies.values():
            if body.is_static or body.shape == 'plane':
                continue

            # Gravità (opzionale, per corpi che la richiedono)
            if body.id in self._gravity_enabled:
                body.velocity[1] += self._gravity * dt

            # Damping: v *= (1 - damping * dt)
            lin_factor = max(0.0, 1.0 - body.linear_damping * dt)
            ang_factor = max(0.0, 1.0 - body.angular_damping * dt)
            body.velocity *= lin_factor
            body.angular_velocity *= ang_factor

            # Soglia minima (evita drift infinitesimale)
            if np.linalg.norm(body.velocity) < 0.0001:
                body.velocity[:] = 0
            if np.linalg.norm(body.angular_velocity) < 0.0001:
                body.angular_velocity[:] = 0

            # ── Pre-integration velocity clamp ──
            # Prevent velocity from pushing into obstacles we already touch.
            section_start = time.perf_counter() if timed else 0.0
            self._clamp_velocity_against_statics(body, statics, static_collision_data, dt)
            if timed:
                clamp_velocity_ms += (time.perf_counter() - section_start) * 1000.0

            # Integra posizione
            section_start = time.perf_counter() if timed else 0.0
            previous_position = body.position.copy()
            previous_rotation = body.rotation.copy()
            body.position += body.velocity * dt

            # Integra rotazione (solo yaw — asse Y)
            yaw_rate = body.angular_velocity[1]
            if abs(yaw_rate) > 0.001:
                _rotate_quat_y(body, yaw_rate * dt)
            if timed:
                integrate_motion_ms += (time.perf_counter() - section_start) * 1000.0

            # Collisione terreno
            section_start = time.perf_counter() if timed else 0.0
            body.on_ground = False
            if self._has_ground:
                min_y = self._get_aabb_half_extents(body)[1]
                if self._is_inside_ground_bounds(body.position) and body.position[1] <= min_y:
                    body.position[1] = min_y
                    body.on_ground = True
                    if body.velocity[1] < 0:
                        body.velocity[1] = 0
            if timed:
                ground_clamp_ms += (time.perf_counter() - section_start) * 1000.0

            # Push-out da ostacoli statici (risolve penetrazioni residue)
            section_start = time.perf_counter() if timed else 0.0
            static_contact_generation_ms += self._push_out_static(
                body,
                previous_position,
                previous_rotation,
                statics,
                static_collision_data,
                step_counters if timed else None,
            )
            if timed:
                push_out_static_ms += (time.perf_counter() - section_start) * 1000.0

        # Collisioni tra corpi dinamici
        section_start = time.perf_counter() if timed else 0.0
        dynamic_metrics = self._resolve_dynamic_collisions(step_counters if timed else None)
        if timed:
            dynamic_collisions_ms += (time.perf_counter() - section_start) * 1000.0
            narrowphase_ms = dynamic_metrics["narrowphase_ms"]
            dynamic_response_ms = dynamic_metrics["response_ms"]

        # Ri-clamp al terreno dopo push-out dinamico
        section_start = time.perf_counter() if timed else 0.0
        if self._has_ground:
            for body in self._bodies.values():
                if body.is_static or body.shape == 'plane':
                    continue
                min_y = self._get_aabb_half_extents(body)[1]
                if self._is_inside_ground_bounds(body.position) and body.position[1] < min_y:
                    body.position[1] = min_y
                    body.on_ground = True
                    if body.velocity[1] < 0:
                        body.velocity[1] = 0
        if timed:
            final_ground_clamp_ms += (time.perf_counter() - section_start) * 1000.0

        if timed:
            self._last_step_metrics = {
                **self.get_body_counts(),
                **step_counters,
                "static_candidates": len(statics),
                "step_total_ms": (time.perf_counter() - step_start) * 1000.0,
                "prepare_statics_ms": prepare_statics_ms,
                "clamp_velocity_ms": clamp_velocity_ms,
                "integrate_motion_ms": integrate_motion_ms,
                "ground_clamp_ms": ground_clamp_ms,
                "push_out_static_ms": push_out_static_ms,
                "dynamic_collisions_ms": dynamic_collisions_ms,
                "final_ground_clamp_ms": final_ground_clamp_ms,
                "narrowphase_ms": narrowphase_ms,
                "dynamic_response_ms": dynamic_response_ms,
                "static_contact_generation_ms": static_contact_generation_ms,
            }

    def _clamp_velocity_against_statics(self,
                                        body: _Body,
                                        statics: list,
                                        static_collision_data: dict[int, dict],
                                        dt: float):
        """
        Before integrating, check if moving on each axis would create overlap
        with any static body. If so, clamp velocity so the body stops at the
        obstacle surface. This prevents the enter→pushout→enter oscillation.

        Only acts when gap > 0 (obstacle ahead, not yet touching).
        If already overlapping (gap <= 0), push-out handles it instead.
        """
        body_boxes = self._get_collision_boxes(body)
        for other in statics:
            # Skip obstacles we already overlap — push-out handles those
            other_boxes = static_collision_data[other.id]["boxes"]
            if self._collision_boxes_overlap(body_boxes, other_boxes):
                continue

            for ax in range(3):
                v = body.velocity[ax]
                if abs(v) < 0.0001:
                    continue

                min_gap = float('inf')
                found_candidate = False
                for body_center, body_half in body_boxes:
                    for other_center, other_half in other_boxes:
                        other_axes_overlap = True
                        for oax in range(3):
                            if oax == ax:
                                continue
                            if (body_center[oax] + body_half[oax] <= other_center[oax] - other_half[oax] or
                                    other_center[oax] + other_half[oax] <= body_center[oax] - body_half[oax]):
                                other_axes_overlap = False
                                break
                        if not other_axes_overlap:
                            continue

                        if v > 0:
                            gap = (other_center[ax] - other_half[ax]) - (body_center[ax] + body_half[ax])
                        else:
                            gap = (body_center[ax] - body_half[ax]) - (other_center[ax] + other_half[ax])

                        if gap > 0:
                            min_gap = min(min_gap, gap)
                            found_candidate = True

                if not found_candidate:
                    continue

                if v > 0:
                    if v * dt > min_gap:
                        body.velocity[ax] = max(0.0, min_gap - self._SKIN) / dt
                else:
                    if (-v) * dt > min_gap:
                        body.velocity[ax] = -max(0.0, min_gap - self._SKIN) / dt

    def _resolve_dynamic_collisions(self,
                                    step_counters: dict | None = None) -> dict[str, float]:
        """Push-out tra corpi dinamici."""
        dynamics = [b for b in self._bodies.values()
                    if not b.is_static and b.shape != 'plane']
        timed = step_counters is not None
        narrowphase_ms = 0.0
        response_ms = 0.0

        for i in range(len(dynamics)):
            for j in range(i + 1, len(dynamics)):
                a, b = dynamics[i], dynamics[j]
                if timed:
                    step_counters["dynamic_broadphase_pairs"] += 1
                if not self._aabb_overlap(a, b):
                    continue
                if timed:
                    narrowphase_start = time.perf_counter()
                    step_counters["dynamic_narrowphase_tests"] += 1
                    if self._is_rounded_contact_pair(a, b):
                        step_counters["rounded_contact_tests"] += 1
                contact = self._generate_contact(a, b)
                if timed:
                    narrowphase_ms += (time.perf_counter() - narrowphase_start) * 1000.0
                if contact is None:
                    continue

                normal, penetration, contact_type = contact
                if timed and contact_type in {"sphere_sphere", "sphere_box", "cylinder_cylinder", "cylinder_box"}:
                    step_counters["rounded_contact_hits"] += 1

                push = (penetration + self._SKIN) * 0.5
                if timed:
                    response_start = time.perf_counter()
                a.position += normal * push
                b.position -= normal * push

                relative_velocity = a.velocity - b.velocity
                closing_speed = float(np.dot(relative_velocity, normal))
                if closing_speed < 0.0:
                    correction = normal * (closing_speed * 0.5)
                    a.velocity -= correction
                    b.velocity += correction

                if timed:
                    response_ms += (time.perf_counter() - response_start) * 1000.0
                    step_counters["dynamic_contacts_resolved"] += 1
                self._record_collision(a, b, normal=normal)

        return {
            "narrowphase_ms": narrowphase_ms,
            "response_ms": response_ms,
        }

    def _push_out_static(self, body: _Body,
                         previous_position: np.ndarray,
                         previous_rotation: np.ndarray,
                         statics: list[_Body],
                         static_collision_data: dict[int, dict],
                         step_counters: dict | None = None):
        """Push body out of any static obstacle it overlaps."""
        body_boxes = self._get_oriented_collision_boxes(body)
        body_broad_center, body_broad_half = self._get_collision_boxes_aabb([
            (center, self._get_aabb_half_extents_for_rotation('box', half, rotation))
            for center, half, rotation in body_boxes
        ])
        timed = step_counters is not None
        contact_generation_ms = 0.0

        for other in statics:
            other_broad_center = static_collision_data[other.id]["broad_center"]
            other_broad_half = static_collision_data[other.id]["broad_half"]
            if not self._boxes_overlap(body_broad_center, body_broad_half, other_broad_center, other_broad_half):
                continue

            contact = None
            if timed:
                contact_start = time.perf_counter()
                if self._is_rounded_contact_pair(body, other):
                    step_counters["rounded_contact_tests"] += 1
            if body.shape == 'box' and other.shape == 'box':
                min_push = float('inf')
                best_normal = None
                other_boxes = static_collision_data[other.id]["boxes"]
                for body_center, body_half, body_rotation in body_boxes:
                    for other_center, other_half in other_boxes:
                        resolution = self._resolve_oriented_box_against_static(
                            body_center,
                            body_half,
                            body_rotation,
                            other_center,
                            other_half,
                        )
                        if resolution is None:
                            continue
                        normal, push = resolution
                        if push < min_push:
                            min_push = push
                            best_normal = normal
                if best_normal is not None:
                    contact = (best_normal, min_push, "box_box_static")
            else:
                contact = self._generate_contact(body, other)
            if timed:
                contact_generation_ms += (time.perf_counter() - contact_start) * 1000.0

            if contact is None:
                continue

            normal, penetration, contact_type = contact
            if timed and contact_type in {"sphere_sphere", "sphere_box", "cylinder_cylinder", "cylinder_box"}:
                step_counters["rounded_contact_hits"] += 1

            body.position += normal * (penetration + self._SKIN)
            incoming = float(np.dot(body.velocity, normal))
            if incoming < 0.0:
                body.velocity -= normal * incoming
            self._record_collision(body, other, normal=normal)

        return contact_generation_ms

    def _collision_boxes_overlap(self,
                                 body_boxes: list[tuple[np.ndarray, np.ndarray]],
                                 other_boxes: list[tuple[np.ndarray, np.ndarray]]) -> bool:
        for body_center, body_half in body_boxes:
            for other_center, other_half in other_boxes:
                if self._boxes_overlap(body_center, body_half, other_center, other_half):
                    return True
        return False

    def _aabb_overlap(self, a: _Body, b: _Body) -> bool:
        for a_center, a_half in self._get_collision_boxes(a):
            for b_center, b_half in self._get_collision_boxes(b):
                if self._boxes_overlap(a_center, a_half, b_center, b_half):
                    return True
        return False


def _rotate_quat_y(body: _Body, angle: float):
    """Ruota il quaternione del body attorno a Y."""
    half = angle / 2
    s, c = math.sin(half), math.cos(half)
    q = body.rotation
    body.rotation = np.array([
        c * q[0] + s * q[2],
        c * q[1] + s * q[3],
        c * q[2] - s * q[0],
        c * q[3] - s * q[1],
    ])
    norm = np.linalg.norm(body.rotation)
    if norm > 0:
        body.rotation /= norm
