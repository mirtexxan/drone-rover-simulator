"""Debug script: test collision behavior with the new physics engine."""
import sys
sys.path.insert(0, '.')
from core.physics_engine import PhysicsEngine

# === TEST 1: Rover driving into crate ===
print("=" * 60)
print("TEST 1: Rover driving into crate_1 (continuous velocity)")
print("=" * 60)

pe = PhysicsEngine()
pe.initialize()
pe.create_ground_plane()

# crate_1: position [-3, 0.5, 5], size [1,1,1] => half [0.5, 0.5, 0.5]
crate = pe.create_box([-3, 0.5, 5], [0.5, 0.5, 0.5], mass=0)

# rover: chassis_dim [0.5, 0.25, 0.7] => half [0.25, 0.125, 0.35]
rover = pe.create_box([0, 0.125, 5], [0.25, 0.125, 0.35], mass=5)

print(f"Crate X: [-3.5, -2.5]  Rover should stop at x = -2.5 - 0.25 = -2.75")
print()

for frame in range(180):
    pe.set_velocity(rover, linear=[-2.5, 0, 0])
    pe.step()
    pos = pe.get_position(rover)
    vel, _ = pe.get_velocity(rover)
    
    if frame % 20 == 0 or (frame > 55 and frame < 70):
        rover_left = pos[0] - 0.25
        print(f"f{frame:3d}: x={pos[0]:+.4f} (left_edge={rover_left:+.4f}) vx={vel[0]:+.3f}")

final = pe.get_position(rover)
print(f"\nFinal: x={final[0]:.4f} (left edge = {final[0]-0.25:.4f})")
print(f"Expected stop: left_edge ~ -2.50")
print(f"Penetrating crate? {final[0] - 0.25 < -2.5}")

# === TEST 2: Position stability (no jitter when pressed against wall) ===
print()
print("=" * 60)
print("TEST 2: Stability — rover pressed against crate for 2 seconds")
print("=" * 60)

positions = []
for frame in range(120):
    pe.set_velocity(rover, linear=[-2.5, 0, 0])
    pe.step()
    pos = pe.get_position(rover)
    positions.append(pos[0])

# Check jitter: max deviation in last 60 frames
last60 = positions[-60:]
jitter = max(last60) - min(last60)
print(f"Position range over last 60 frames: {jitter:.6f}")
print(f"Jitter acceptable (< 0.01)? {jitter < 0.01}")

# === TEST 3: Sliding along wall ===
print()
print("=" * 60)
print("TEST 3: Sliding — rover moves diagonally into wall_1")
print("=" * 60)

pe2 = PhysicsEngine()
pe2.initialize()
pe2.create_ground_plane()

# wall_1: position [8, 1.5, 0], size [0.5, 3, 6] => half [0.25, 1.5, 3]
wall = pe2.create_box([8, 1.5, 0], [0.25, 1.5, 3], mass=0)

# rover drives diagonally toward wall (X and Z velocity)
slider = pe2.create_box([6, 0.125, 0], [0.25, 0.125, 0.35], mass=5)

for frame in range(120):
    pe2.set_velocity(slider, linear=[2.5, 0, -1.5])
    pe2.step()
    pos = pe2.get_position(slider)
    vel, _ = pe2.get_velocity(slider)
    if frame % 20 == 0:
        print(f"f{frame:3d}: x={pos[0]:+.4f} z={pos[2]:+.4f} vx={vel[0]:+.3f} vz={vel[2]:+.3f}")

final_s = pe2.get_position(slider)
print(f"\nFinal: x={final_s[0]:.4f} z={final_s[2]:.4f}")
print(f"Right edge: {final_s[0]+0.25:.4f} (wall left = 7.75)")
print(f"Sliding OK (z changed significantly)? {abs(final_s[2]) > 1.0}")
print(f"Not penetrating wall? {final_s[0]+0.25 <= 7.75 + 0.01}")
