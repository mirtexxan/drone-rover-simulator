"""
test_physics.py — Test di validazione del motore fisico arcade.

Esegui con: python -m pytest backend/tests/test_physics.py -v
Oppure:     python backend/tests/test_physics.py
"""

import sys
import os

# Aggiungi backend al path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
from core.physics_engine import PhysicsEngine, create_physics_engine


# ═════════════════════════════════════════════════════════════
# Helper
# ═════════════════════════════════════════════════════════════

def step_n(engine, n=60):
    """Avanza la simulazione di n tick (default: 1 secondo a 60Hz)."""
    for _ in range(n):
        engine.step()


def approx(a, b, tol=0.5):
    """Confronto approssimato per vettori/scalari."""
    return abs(a - b) < tol


# ═════════════════════════════════════════════════════════════
# Test body creation
# ═════════════════════════════════════════════════════════════

def test_factory():
    """create_physics_engine() restituisce un PhysicsEngine."""
    engine = create_physics_engine()
    assert isinstance(engine, PhysicsEngine)
    print("  OK: factory crea PhysicsEngine")


def test_create_bodies():
    """Creazione di diversi tipi di corpi."""
    e = PhysicsEngine()
    e.initialize()

    gp = e.create_ground_plane()
    assert gp > 0

    box = e.create_box([1, 1, 1], [0.5, 0.5, 0.5], mass=1.0)
    assert box > 0

    cyl = e.create_cylinder([2, 1, 0], radius=0.3, height=1.0, mass=1.0)
    assert cyl > 0

    sph = e.create_sphere([0, 2, 0], radius=0.5, mass=1.0)
    assert sph > 0

    print("  OK: creazione corpi (ground, box, cylinder, sphere)")


# ═════════════════════════════════════════════════════════════
# Test velocity / damping
# ═════════════════════════════════════════════════════════════

def test_set_velocity():
    """set_velocity imposta la velocità, il corpo si muove."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    body = e.create_box([0, 1, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.set_velocity(body, linear=[3, 0, 0])

    pos_before = e.get_position(body)
    e.step()
    pos_after = e.get_position(body)

    assert pos_after[0] > pos_before[0], "Il corpo deve muoversi in X"
    print("  OK: set_velocity muove il corpo")


def test_damping_stops():
    """Con damping, il corpo si ferma dopo pochi secondi senza input."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    body = e.create_box([0, 1, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.set_damping(body, linear=5.0)
    e.set_velocity(body, linear=[5, 0, 0])

    # Avanza 2 secondi senza reimpostare la velocità
    step_n(e, 120)

    vel, _ = e.get_velocity(body)
    speed = np.linalg.norm(vel)
    assert speed < 0.01, f"Il corpo dovrebbe essere fermo, velocità={speed:.4f}"
    print("  OK: damping ferma il corpo")


def test_no_damping_drifts():
    """Con damping zero, il corpo mantiene la velocità (quasi)."""
    e = PhysicsEngine()
    e.initialize()

    body = e.create_box([0, 5, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.set_damping(body, linear=0.0, angular=0.0)
    e.set_velocity(body, linear=[3, 0, 0])

    step_n(e, 60)

    vel, _ = e.get_velocity(body)
    assert vel[0] > 2.5, f"Senza damping la velocità dovrebbe restare ~3, è {vel[0]:.2f}"
    print("  OK: senza damping il corpo continua")


# ═════════════════════════════════════════════════════════════
# Test ground collision
# ═════════════════════════════════════════════════════════════

def test_ground_collision():
    """Un corpo che cade non passa sotto Y=0."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    body = e.create_box([0, 0.5, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.enable_gravity(body)

    # Avanza 3 secondi: il corpo cade con gravità
    step_n(e, 180)

    pos = e.get_position(body)
    assert pos[1] >= 0.19, f"Il corpo non deve passare sotto terra, Y={pos[1]:.3f}"
    print("  OK: collisione con il terreno funziona")


def test_is_on_ground():
    """Un corpo a livello terra ha on_ground=True."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    body = e.create_box([0, 0.5, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.enable_gravity(body)
    step_n(e, 180)

    assert e.is_on_ground(body), "Il corpo dovrebbe essere a terra"
    print("  OK: is_on_ground corretto")


# ═════════════════════════════════════════════════════════════
# Test obstacle collision (AABB push-out)
# ═════════════════════════════════════════════════════════════

def test_obstacle_pushout():
    """Un corpo che si muove verso un ostacolo viene respinto."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    # Ostacolo statico a X=3
    e.create_box([3, 0.5, 0], [0.5, 0.5, 0.5], mass=0)

    # Corpo dinamico che si muove verso l'ostacolo
    body = e.create_box([0, 0.5, 0], [0.2, 0.2, 0.2], mass=1.0)

    # Spingi verso l'ostacolo per 2 secondi
    for _ in range(120):
        e.set_velocity(body, linear=[5, 0, 0])
        e.step()

    pos = e.get_position(body)
    assert pos[0] < 3.0, f"Il corpo non deve penetrare l'ostacolo, X={pos[0]:.2f}"
    print("  OK: push-out da ostacolo")


def test_corner_slide_prefers_entry_axis():
    """Su un angolo, la risoluzione deve fermare la penetrazione sulla faccia di ingresso."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    e.create_box([1.4, 0.5, 1.4], [0.5, 0.5, 0.5], mass=0)
    body = e.create_box([0.35, 0.5, 0.2], [0.45, 0.2, 0.45], mass=1.0)

    e.set_velocity(body, linear=[4.0, 0.0, 0.6])
    e.step()

    pos = e.get_position(body)
    assert pos[0] <= 0.45 + 1e-3, f"Il corpo deve restare sulla faccia X, X={pos[0]:.3f}"
    assert pos[2] > 0.2, f"Il corpo deve continuare a scorrere lungo Z, Z={pos[2]:.3f}"
    print("  OK: sugli angoli scivola sulla faccia di ingresso")


def test_sphere_hits_static_sphere_cleanly():
    """Una sfera dinamica non deve attraversare una sfera statica."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    e.create_sphere([2.0, 0.5, 0.0], radius=0.5, mass=0)
    body = e.create_sphere([0.0, 0.5, 0.0], radius=0.5, mass=1.0)

    for _ in range(60):
        e.set_velocity(body, linear=[4.0, 0.0, 0.0])
        e.step()

    pos = e.get_position(body)
    assert pos[0] <= 1.05, f"La sfera deve fermarsi prima dell'ostacolo, X={pos[0]:.3f}"
    print("  OK: sfera contro sfera statica")


def test_cylinder_hits_static_box_with_round_contact():
    """Un cilindro deve risolvere il contatto laterale con un box senza attraversarlo."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    e.create_box([2.0, 0.5, 0.0], [0.5, 0.5, 0.5], mass=0)
    body = e.create_cylinder([0.0, 0.5, 0.0], radius=0.4, height=1.0, mass=1.0)

    for _ in range(60):
        e.set_velocity(body, linear=[4.0, 0.0, 0.0])
        e.step()

    pos = e.get_position(body)
    assert pos[0] <= 1.12, f"Il cilindro deve fermarsi prima del box, X={pos[0]:.3f}"
    print("  OK: cilindro contro box statico")


def test_compound_body_clamps_before_static_box():
    """Un body composto rover-like deve fermarsi prima di un box statico anche in ingresso obliquo."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    obstacle = e.create_box([1.8, 0.75, -0.9], [0.6, 0.75, 0.6], mass=0)

    compound_boxes = [
        {"center": [0.0, 0.0, 0.0], "half_extents": [0.25, 0.125, 0.35]},
        {"center": [0.27, -0.005, -0.28], "half_extents": [0.04, 0.12, 0.12]},
        {"center": [-0.27, -0.005, -0.28], "half_extents": [0.04, 0.12, 0.12]},
        {"center": [0.27, -0.005, 0.28], "half_extents": [0.04, 0.12, 0.12]},
        {"center": [-0.27, -0.005, 0.28], "half_extents": [0.04, 0.12, 0.12]},
    ]
    body = e.create_box(
        [-3.5, 0.125, 3.6],
        [0.31, 0.125, 0.4],
        mass=5.0,
        local_collision_boxes=compound_boxes,
    )

    for _ in range(120):
        e.set_velocity(body, linear=[3.2, 0.0, -2.8])
        e.step()

    pos = e.get_position(body)
    body_boxes = e._get_collision_boxes(e._bodies[body])
    obstacle_boxes = e._get_collision_boxes(e._bodies[obstacle])
    assert not e._collision_boxes_overlap(body_boxes, obstacle_boxes), "Il body composto non deve restare in overlap col box"
    assert pos[0] <= 1.35, f"Il body composto deve essere clampato prima del box, X={pos[0]:.3f}"
    print("  OK: body composto clampato contro box statico")


def test_compound_body_hits_static_cylinder_with_reduced_gap():
    """Un body composto deve usare il contatto rounded contro un cilindro statico."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    e.create_cylinder([1.8, 0.75, 0.0], radius=0.7, height=1.5, mass=0)
    body = e.create_box(
        [0.0, 0.125, 0.0],
        [0.25, 0.125, 0.35],
        mass=5.0,
        local_collision_boxes=[
            {"center": [0.0, 0.0, 0.0], "half_extents": [0.25, 0.125, 0.35]},
        ],
    )

    for _ in range(60):
        e.set_velocity(body, linear=[4.0, 0.0, 0.0])
        e.step()

    pos = e.get_position(body)
    assert pos[0] <= 0.98, f"Il body composto deve fermarsi piu vicino al cilindro, X={pos[0]:.3f}"
    print("  OK: body composto contro cilindro statico")


def test_compound_body_hits_static_sphere_with_reduced_gap():
    """Un body composto deve usare il contatto rounded contro una sfera statica."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    e.create_sphere([1.7, 0.5, 0.0], radius=0.6, mass=0)
    body = e.create_box(
        [0.0, 0.125, 0.0],
        [0.25, 0.125, 0.35],
        mass=5.0,
        local_collision_boxes=[
            {"center": [0.0, 0.0, 0.0], "half_extents": [0.25, 0.125, 0.35]},
        ],
    )

    for _ in range(60):
        e.set_velocity(body, linear=[4.0, 0.0, 0.0])
        e.step()

    pos = e.get_position(body)
    assert pos[0] <= 0.93, f"Il body composto deve fermarsi piu vicino alla sfera, X={pos[0]:.3f}"
    print("  OK: body composto contro sfera statica")


def test_dynamic_spheres_separate_on_contact_normal():
    """Due sfere dinamiche devono separarsi lungo la normale di contatto."""
    e = PhysicsEngine()
    e.initialize()

    a = e.create_sphere([0.0, 1.0, 0.0], radius=0.5, mass=1.0)
    b = e.create_sphere([0.8, 1.0, 0.0], radius=0.5, mass=1.0)
    e.set_velocity(a, linear=[1.0, 0.0, 0.0])
    e.set_velocity(b, linear=[-1.0, 0.0, 0.0])

    e.step()

    pos_a = np.array(e.get_position(a), dtype=float)
    pos_b = np.array(e.get_position(b), dtype=float)
    distance = np.linalg.norm(pos_a - pos_b)
    vel_a, _ = e.get_velocity(a)
    vel_b, _ = e.get_velocity(b)

    assert distance >= 0.99, f"Le sfere devono risultare separate, distanza={distance:.3f}"
    assert vel_a[0] <= 0.01, f"La sfera A non deve continuare a entrare, vx={vel_a[0]:.3f}"
    assert vel_b[0] >= -0.01, f"La sfera B non deve continuare a entrare, vx={vel_b[0]:.3f}"
    print("  OK: sfere dinamiche si separano sulla normale")


# ═════════════════════════════════════════════════════════════
# Test drone hover
# ═════════════════════════════════════════════════════════════

def test_drone_hover():
    """Un corpo senza gravità resta in hover (non cade)."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    drone = e.create_box([0, 2, 0], [0.2, 0.05, 0.2], mass=1.0)
    # NO gravity: il drone non cade
    e.set_damping(drone, linear=6.0, angular=10.0)

    step_n(e, 120)

    pos = e.get_position(drone)
    assert approx(pos[1], 2.0, 0.1), f"Drone deve restare in hover, Y={pos[1]:.2f}"
    print("  OK: drone hover stabile (senza gravità)")


def test_drone_ascend():
    """Velocità verticale positiva → il drone sale."""
    e = PhysicsEngine()
    e.initialize()

    drone = e.create_box([0, 2, 0], [0.2, 0.05, 0.2], mass=1.0)

    for _ in range(60):
        e.set_velocity(drone, linear=[0, 3, 0])
        e.step()

    pos = e.get_position(drone)
    assert pos[1] > 2.5, f"Il drone dovrebbe salire, Y={pos[1]:.2f}"
    print("  OK: drone sale con velocità verticale")


def test_drone_forward():
    """Velocità -Z → il drone va avanti (Three.js convention)."""
    e = PhysicsEngine()
    e.initialize()

    drone = e.create_box([0, 2, 0], [0.2, 0.05, 0.2], mass=1.0)

    for _ in range(60):
        e.set_velocity(drone, linear=[0, 0, -5])
        e.step()

    pos = e.get_position(drone)
    assert pos[2] < -1.0, f"Il drone dovrebbe avanzare in -Z, Z={pos[2]:.2f}"
    print("  OK: drone avanza in -Z")


# ═════════════════════════════════════════════════════════════
# Test rover movement
# ═════════════════════════════════════════════════════════════

def test_rover_forward():
    """Velocità -Z → rovers avanza."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    rover = e.create_box([0, 0.2, 0], [0.3, 0.1, 0.2], mass=5.0)

    for _ in range(60):
        e.set_velocity(rover, linear=[0, 0, -3])
        e.step()

    pos = e.get_position(rover)
    assert pos[2] < -0.5, f"Il rover dovrebbe avanzare, Z={pos[2]:.2f}"
    print("  OK: rover avanza in -Z")


def test_rover_steering():
    """Velocità angolare Y → il rover ruota."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    rover = e.create_box([0, 0.2, 0], [0.3, 0.1, 0.2], mass=5.0)

    for _ in range(60):
        e.set_velocity(rover, angular=[0, 2, 0])
        e.step()

    rot = e.get_rotation(rover)
    # Se ha ruotato, il quaternione non è più identity
    assert abs(rot[1]) > 0.01 or abs(rot[3] - 1.0) > 0.01, \
        f"Il rover dovrebbe aver ruotato, rot={rot}"
    print("  OK: rover ruota con velocità angolare Y")


def test_rover_stays_on_ground():
    """Il rover non sprofonda sotto il terreno."""
    e = PhysicsEngine()
    e.initialize()
    e.create_ground_plane()

    rover = e.create_box([0, 0.1, 0], [0.3, 0.1, 0.2], mass=5.0)
    e.enable_gravity(rover)

    step_n(e, 120)

    pos = e.get_position(rover)
    assert pos[1] >= 0.09, f"Il rover non deve sprofondare, Y={pos[1]:.3f}"
    print("  OK: rover resta sul terreno")


# ═════════════════════════════════════════════════════════════
# Test max speed clamping (via damping behavior)
# ═════════════════════════════════════════════════════════════

def test_damping_limits_speed():
    """Con damping, la velocità si bilancia al valore impostato."""
    e = PhysicsEngine()
    e.initialize()

    body = e.create_box([0, 2, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.set_damping(body, linear=5.0)

    # Imposta velocità ogni frame (come fa un veicolo arcade)
    for _ in range(120):
        e.set_velocity(body, linear=[10, 0, 0])
        e.step()

    vel, _ = e.get_velocity(body)
    # Dopo damping, la velocità effettiva sarà ~10 * (1 - 5/60) ≈ 9.2 per frame
    # Ma poiché reimpostiamo ogni frame, resta circa 10 * factor
    assert vel[0] > 5.0, f"La velocità dovrebbe essere alta, vx={vel[0]:.2f}"
    print("  OK: velocità mantenuta con set_velocity continuo")


# ═════════════════════════════════════════════════════════════
# Test reset
# ═════════════════════════════════════════════════════════════

def test_reset_body():
    """reset_body riporta il corpo alla posizione data."""
    e = PhysicsEngine()
    e.initialize()

    body = e.create_box([0, 1, 0], [0.2, 0.2, 0.2], mass=1.0)
    e.set_velocity(body, linear=[5, 3, -2])
    step_n(e, 30)

    e.reset_body(body, position=[0, 2, 0])
    pos = e.get_position(body)
    vel, _ = e.get_velocity(body)

    assert approx(pos[0], 0, 0.01) and approx(pos[1], 2, 0.01) and approx(pos[2], 0, 0.01), \
        f"Posizione dopo reset dovrebbe essere [0,2,0], è {pos}"
    assert np.linalg.norm(vel) < 0.01, f"Velocità dopo reset dovrebbe essere 0, è {vel}"
    print("  OK: reset_body funziona")


# ═════════════════════════════════════════════════════════════
# Test backward compatibility
# ═════════════════════════════════════════════════════════════

def test_backward_compat():
    """get_body_state e get_body_velocity funzionano."""
    e = PhysicsEngine()
    e.initialize()

    body = e.create_box([1, 2, 3], [0.1, 0.1, 0.1], mass=1.0)

    pos, rot = e.get_body_state(body)
    assert approx(pos[0], 1, 0.01) and approx(pos[1], 2, 0.01)

    vel, ang = e.get_body_velocity(body)
    assert len(vel) == 3 and len(ang) == 3
    print("  OK: retrocompatibilità get_body_state / get_body_velocity")


def test_set_body_dynamics():
    """set_body_dynamics accetta i vecchi parametri."""
    e = PhysicsEngine()
    e.initialize()

    body = e.create_box([0, 1, 0], [0.1, 0.1, 0.1], mass=1.0)
    e.set_body_dynamics(body, linearDamping=3.0, angularDamping=5.0)
    # Se non lancia eccezione, è OK
    print("  OK: set_body_dynamics accetta parametri legacy")


# ═════════════════════════════════════════════════════════════
# Runner
# ═════════════════════════════════════════════════════════════

ALL_TESTS = [
    test_factory,
    test_create_bodies,
    test_set_velocity,
    test_damping_stops,
    test_no_damping_drifts,
    test_ground_collision,
    test_is_on_ground,
    test_obstacle_pushout,
    test_corner_slide_prefers_entry_axis,
    test_sphere_hits_static_sphere_cleanly,
    test_cylinder_hits_static_box_with_round_contact,
    test_compound_body_clamps_before_static_box,
    test_compound_body_hits_static_cylinder_with_reduced_gap,
    test_compound_body_hits_static_sphere_with_reduced_gap,
    test_drone_hover,
    test_drone_ascend,
    test_drone_forward,
    test_rover_forward,
    test_rover_steering,
    test_rover_stays_on_ground,
    test_damping_limits_speed,
    test_reset_body,
    test_dynamic_spheres_separate_on_contact_normal,
    test_backward_compat,
    test_set_body_dynamics,
]

if __name__ == "__main__":
    print("=" * 60)
    print("TEST MOTORE FISICO ARCADE")
    print("=" * 60)

    passed = 0
    failed = 0
    errors = []

    for test_fn in ALL_TESTS:
        name = test_fn.__name__
        try:
            test_fn()
            passed += 1
        except Exception as ex:
            failed += 1
            errors.append((name, str(ex)))
            print(f"  FAIL: {name} — {ex}")

    print("=" * 60)
    print(f"Risultati: {passed} passati, {failed} falliti su {len(ALL_TESTS)} test")
    if errors:
        print("\nErrori:")
        for name, err in errors:
            print(f"  - {name}: {err}")
    print("=" * 60)

    sys.exit(0 if failed == 0 else 1)
