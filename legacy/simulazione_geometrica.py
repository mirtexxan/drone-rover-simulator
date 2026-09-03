import math
import sys

import pygame


# -----------------------------
# Configurazione simulazione
# -----------------------------
WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 720
LEFT_PANEL_WIDTH = WINDOW_WIDTH // 2
RIGHT_PANEL_WIDTH = WINDOW_WIDTH - LEFT_PANEL_WIDTH

WORLD_HALF_SIZE = 420.0
ROVER_SPEED = 170.0
DRONE_SPEED_XY = 190.0
DRONE_SPEED_Z = 120.0

DRONE_MIN_Z = 0.0
DRONE_MAX_Z = 240.0
DRONE_PHYSICAL_RADIUS = 18.0
ROVER_CAMERA_Z = 26.0

FOV_HALF_ANGLE_DEG = 18.0
FOV_RANGE = 420.0
ROT_SPEED_YAW_DEG = 65.0
ROT_SPEED_PITCH_DEG = 45.0

BG_TOPDOWN = (240, 245, 250)
BG_RIGHT = (12, 14, 20)
GRID_COLOR = (210, 218, 228)
AXIS_COLOR = (180, 190, 205)
ROVER_COLOR = (40, 80, 230)
DRONE_COLOR = (230, 70, 45)
FOV_COLOR = (70, 180, 120)
HUD_TEXT = (245, 245, 245)


def clamp(value, lo, hi):
    return max(lo, min(value, hi))


def wrap_angle_rad(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def world_to_left_panel(x, y):
    sx = int((x + WORLD_HALF_SIZE) / (2.0 * WORLD_HALF_SIZE) * LEFT_PANEL_WIDTH)
    sy = int((WORLD_HALF_SIZE - y) / (2.0 * WORLD_HALF_SIZE) * WINDOW_HEIGHT)
    return sx, sy


def vec_length(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def normalize(v):
    n = vec_length(v)
    if n < 1e-9:
        return (0.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def direction_from_yaw_pitch(yaw, pitch):
    cp = math.cos(pitch)
    return normalize((cp * math.cos(yaw), cp * math.sin(yaw), math.sin(pitch)))


def sphere_visible_in_cone(rover_pos, forward_dir, cone_half_angle, cone_range, sphere_pos, sphere_radius):
    rel = (
        sphere_pos[0] - rover_pos[0],
        sphere_pos[1] - rover_pos[1],
        sphere_pos[2] - rover_pos[2],
    )
    dist = vec_length(rel)

    if dist <= sphere_radius:
        return True

    if dist - sphere_radius > cone_range:
        return False

    rel_dir = (rel[0] / dist, rel[1] / dist, rel[2] / dist)
    cos_angle = clamp(dot(forward_dir, rel_dir), -1.0, 1.0)
    center_angle = math.acos(cos_angle)

    angular_radius = math.asin(clamp(sphere_radius / dist, -1.0, 1.0))
    return center_angle <= (cone_half_angle + angular_radius)


def build_camera_basis(yaw, pitch):
    world_up = (0.0, 0.0, 1.0)
    forward = direction_from_yaw_pitch(yaw, pitch)

    right = cross(forward, world_up)
    if vec_length(right) < 1e-6:
        right = (1.0, 0.0, 0.0)
    right = normalize(right)
    up = normalize(cross(right, forward))

    return right, up, forward


def world_to_camera(relative_world, basis):
    right, up, forward = basis
    return (
        dot(relative_world, right),
        dot(relative_world, up),
        dot(relative_world, forward),
    )


def draw_topdown_grid(surface):
    step = 60.0
    x = -WORLD_HALF_SIZE
    while x <= WORLD_HALF_SIZE + 1e-6:
        sx0, sy0 = world_to_left_panel(x, -WORLD_HALF_SIZE)
        sx1, sy1 = world_to_left_panel(x, WORLD_HALF_SIZE)
        pygame.draw.line(surface, GRID_COLOR, (sx0, sy0), (sx1, sy1), 1)
        x += step

    y = -WORLD_HALF_SIZE
    while y <= WORLD_HALF_SIZE + 1e-6:
        sx0, sy0 = world_to_left_panel(-WORLD_HALF_SIZE, y)
        sx1, sy1 = world_to_left_panel(WORLD_HALF_SIZE, y)
        pygame.draw.line(surface, GRID_COLOR, (sx0, sy0), (sx1, sy1), 1)
        y += step

    sx0, sy0 = world_to_left_panel(-WORLD_HALF_SIZE, 0.0)
    sx1, sy1 = world_to_left_panel(WORLD_HALF_SIZE, 0.0)
    pygame.draw.line(surface, AXIS_COLOR, (sx0, sy0), (sx1, sy1), 2)

    sx0, sy0 = world_to_left_panel(0.0, -WORLD_HALF_SIZE)
    sx1, sy1 = world_to_left_panel(0.0, WORLD_HALF_SIZE)
    pygame.draw.line(surface, AXIS_COLOR, (sx0, sy0), (sx1, sy1), 2)


def projected_cone_half_angle_xy(cone_half_angle, pitch):
    cp = max(0.05, abs(math.cos(pitch)))
    eff = math.atan(math.tan(cone_half_angle) / cp)
    return clamp(eff, 0.04, math.pi - 0.04)


def _ray_on_cone_surface(forward, right, up, cone_half_angle, phi):
    s = math.sin(cone_half_angle)
    c = math.cos(cone_half_angle)
    side = (
        right[0] * math.cos(phi) + up[0] * math.sin(phi),
        right[1] * math.cos(phi) + up[1] * math.sin(phi),
        right[2] * math.cos(phi) + up[2] * math.sin(phi),
    )
    d = (
        forward[0] * c + side[0] * s,
        forward[1] * c + side[1] * s,
        forward[2] * c + side[2] * s,
    )
    return normalize(d)


def draw_fov_projection_left(surface, rover_xy, camera_z, yaw, pitch, cone_half_angle, cone_range):
    rx, ry = rover_xy
    rpx, rpy = world_to_left_panel(rx, ry)

    forward = direction_from_yaw_pitch(yaw, pitch)
    right, up, _ = build_camera_basis(yaw, pitch)

    # Intersezione realistica cono-pavimento (piano z=0) con origine in quota camera_z.
    intersections = []
    samples = 180
    for i in range(samples):
        phi = (2.0 * math.pi) * (i / samples)
        ray = _ray_on_cone_surface(forward, right, up, cone_half_angle, phi)
        if ray[2] >= -1e-5:
            continue

        t_floor = camera_z / (-ray[2])
        if 0.0 < t_floor <= cone_range:
            gx = rx + ray[0] * t_floor
            gy = ry + ray[1] * t_floor
            intersections.append(world_to_left_panel(gx, gy))

    if len(intersections) >= 3:
        overlay = pygame.Surface((LEFT_PANEL_WIDTH, WINDOW_HEIGHT), pygame.SRCALPHA)
        pygame.draw.polygon(overlay, (FOV_COLOR[0], FOV_COLOR[1], FOV_COLOR[2], 66), intersections)
        pygame.draw.polygon(overlay, (FOV_COLOR[0], FOV_COLOR[1], FOV_COLOR[2], 170), intersections, 2)
        pygame.draw.circle(overlay, (FOV_COLOR[0], FOV_COLOR[1], FOV_COLOR[2], 170), (rpx, rpy), 4)
        surface.blit(overlay, (0, 0))
    else:
        # Fallback minimale quando il cono non incrocia il pavimento (camera molto inclinata in alto).
        half_xy = projected_cone_half_angle_xy(cone_half_angle, pitch)
        proj_range = cone_range * 0.25
        points = [(rpx, rpy)]
        for i in range(17):
            t = i / 16.0
            a = (yaw - half_xy) + (2.0 * half_xy) * t
            px = rx + proj_range * math.cos(a)
            py = ry + proj_range * math.sin(a)
            points.append(world_to_left_panel(px, py))

        overlay = pygame.Surface((LEFT_PANEL_WIDTH, WINDOW_HEIGHT), pygame.SRCALPHA)
        pygame.draw.polygon(overlay, (FOV_COLOR[0], FOV_COLOR[1], FOV_COLOR[2], 45), points)
        pygame.draw.polygon(overlay, (FOV_COLOR[0], FOV_COLOR[1], FOV_COLOR[2], 120), points, 2)
        surface.blit(overlay, (0, 0))


def draw_right_background(surface, panel_rect, pitch, fov_y_rad):
    x0, y0, w, h = panel_rect
    cx = x0 + w // 2
    cy = y0 + h // 2

    focal = (h * 0.5) / math.tan(fov_y_rad * 0.5)
    horizon_y = int(cy + math.tan(pitch) * focal)

    sky = pygame.Rect(x0, y0, w, max(0, horizon_y - y0))
    ground = pygame.Rect(x0, max(y0, horizon_y), w, max(0, y0 + h - max(y0, horizon_y)))

    pygame.draw.rect(surface, (30, 42, 74), sky)
    pygame.draw.rect(surface, (114, 82, 46), ground)

    pygame.draw.line(surface, (220, 220, 180), (x0, horizon_y), (x0 + w, horizon_y), 2)

    # Griglia pavimento prospettica semplice (solo per aiutare la percezione profondita').
    for i in range(1, 8):
        k = i / 8.0
        y = int(horizon_y + (h - (horizon_y - y0)) * (k * k))
        if y0 <= y <= y0 + h:
            pygame.draw.line(surface, (145, 109, 65), (x0, y), (x0 + w, y), 1)

    for i in range(-6, 7):
        x = int(cx + i * (w / 14.0))
        pygame.draw.line(surface, (136, 102, 60), (x, max(y0, horizon_y)), (cx, y0 + h), 1)


def main():
    pygame.init()
    pygame.display.set_caption("Simulazione Geometrica - Rover / Drone")

    screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("consolas", 20)
    small_font = pygame.font.SysFont("consolas", 16)

    rover_x, rover_y, rover_z = -120.0, 0.0, 0.0
    drone_x, drone_y, drone_z = 130.0, 40.0, 60.0

    yaw = math.radians(15.0)
    pitch = math.radians(6.0)

    cone_half_angle = math.radians(FOV_HALF_ANGLE_DEG)
    right_panel_fov_y = math.radians(FOV_HALF_ANGLE_DEG * 2.0)

    running = True
    while running:
        dt = clock.tick(60) / 1000.0

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False

        keys = pygame.key.get_pressed()

        # Rover: frecce (solo XY)
        rvx = 0.0
        rvy = 0.0
        if keys[pygame.K_LEFT]:
            rvx -= ROVER_SPEED
        if keys[pygame.K_RIGHT]:
            rvx += ROVER_SPEED
        if keys[pygame.K_UP]:
            rvy += ROVER_SPEED
        if keys[pygame.K_DOWN]:
            rvy -= ROVER_SPEED

        rover_x += rvx * dt
        rover_y += rvy * dt

        # Drone: WASD su XY
        dvx = 0.0
        dvy = 0.0
        if keys[pygame.K_a]:
            dvx -= DRONE_SPEED_XY
        if keys[pygame.K_d]:
            dvx += DRONE_SPEED_XY
        if keys[pygame.K_w]:
            dvy += DRONE_SPEED_XY
        if keys[pygame.K_s]:
            dvy -= DRONE_SPEED_XY

        drone_x += dvx * dt
        drone_y += dvy * dt

        # Drone: quota Z con Q/E
        if keys[pygame.K_q]:
            drone_z += DRONE_SPEED_Z * dt
        if keys[pygame.K_e]:
            drone_z -= DRONE_SPEED_Z * dt

        # Rotazione campo visivo su piano XY (PagUp/PagDown)
        if keys[pygame.K_PAGEUP]:
            yaw += math.radians(ROT_SPEED_YAW_DEG) * dt
        if keys[pygame.K_PAGEDOWN]:
            yaw -= math.radians(ROT_SPEED_YAW_DEG) * dt

        # Inclinazione campo visivo su Z (Home/End)
        if keys[pygame.K_HOME]:
            pitch += math.radians(ROT_SPEED_PITCH_DEG) * dt
        if keys[pygame.K_END]:
            pitch -= math.radians(ROT_SPEED_PITCH_DEG) * dt

        yaw = wrap_angle_rad(yaw)
        pitch = clamp(pitch, math.radians(-80.0), math.radians(80.0))

        rover_x = clamp(rover_x, -WORLD_HALF_SIZE, WORLD_HALF_SIZE)
        rover_y = clamp(rover_y, -WORLD_HALF_SIZE, WORLD_HALF_SIZE)
        drone_x = clamp(drone_x, -WORLD_HALF_SIZE, WORLD_HALF_SIZE)
        drone_y = clamp(drone_y, -WORLD_HALF_SIZE, WORLD_HALF_SIZE)
        drone_z = clamp(drone_z, DRONE_MIN_Z, DRONE_MAX_Z)

        rover_pos = (rover_x, rover_y, ROVER_CAMERA_Z)
        drone_pos = (drone_x, drone_y, drone_z)

        forward = direction_from_yaw_pitch(yaw, pitch)
        drone_visible = sphere_visible_in_cone(
            rover_pos,
            forward,
            cone_half_angle,
            FOV_RANGE,
            drone_pos,
            DRONE_PHYSICAL_RADIUS,
        )

        screen.fill((0, 0, 0))

        left_panel = pygame.Rect(0, 0, LEFT_PANEL_WIDTH, WINDOW_HEIGHT)
        right_panel = pygame.Rect(LEFT_PANEL_WIDTH, 0, RIGHT_PANEL_WIDTH, WINDOW_HEIGHT)

        pygame.draw.rect(screen, BG_TOPDOWN, left_panel)
        pygame.draw.rect(screen, BG_RIGHT, right_panel)

        # Pannello sinistro (vista a volo di uccello)
        draw_topdown_grid(screen.subsurface(left_panel))
        draw_fov_projection_left(
            screen.subsurface(left_panel),
            (rover_x, rover_y),
            ROVER_CAMERA_Z,
            yaw,
            pitch,
            cone_half_angle,
            FOV_RANGE,
        )

        rover_px, rover_py = world_to_left_panel(rover_x, rover_y)
        drone_px, drone_py = world_to_left_panel(drone_x, drone_y)

        alt_scale = 1.0 + (drone_z / max(1.0, DRONE_MAX_Z)) * 1.2
        drone_draw_radius = int(8 + 7 * alt_scale)

        pygame.draw.circle(screen, ROVER_COLOR, (rover_px, rover_py), 12)
        pygame.draw.circle(screen, DRONE_COLOR, (drone_px, drone_py), drone_draw_radius)

        label_r = font.render("R", True, (255, 255, 255))
        label_d = font.render("D", True, (255, 255, 255))
        screen.blit(label_r, (rover_px - 6, rover_py - 12))
        screen.blit(label_d, (drone_px - 6, drone_py - 12))

        # Pannello destro (POV del rover): clip rigoroso per non sconfinare nel pannello sinistro.
        screen.set_clip(right_panel)
        draw_right_background(screen, (right_panel.x, right_panel.y, right_panel.width, right_panel.height), pitch, right_panel_fov_y)

        basis = build_camera_basis(yaw, pitch)
        rel_world = (drone_x - rover_x, drone_y - rover_y, drone_z - ROVER_CAMERA_Z)
        cam = world_to_camera(rel_world, basis)

        cx = right_panel.x + right_panel.width // 2
        cy = right_panel.y + right_panel.height // 2
        focal = (right_panel.height * 0.5) / math.tan(right_panel_fov_y * 0.5)

        if cam[2] > 0.05:
            px = cx + (cam[0] / cam[2]) * focal
            py = cy - (cam[1] / cam[2]) * focal
            radius_px = max(2, int((DRONE_PHYSICAL_RADIUS / cam[2]) * focal))

            in_panel = (
                right_panel.x - radius_px <= px <= right_panel.x + right_panel.width + radius_px
                and right_panel.y - radius_px <= py <= right_panel.y + right_panel.height + radius_px
            )

            if in_panel:
                draw_col = (255, 90, 70) if drone_visible else (150, 150, 150)
                pygame.draw.circle(screen, draw_col, (int(px), int(py)), radius_px)
                pygame.draw.circle(screen, (255, 255, 255), (int(px), int(py)), radius_px, 2)

        screen.set_clip(None)

        # Separator
        pygame.draw.line(screen, (150, 150, 150), (LEFT_PANEL_WIDTH, 0), (LEFT_PANEL_WIDTH, WINDOW_HEIGHT), 2)

        # HUD
        info_lines = [
            "Sinistra: top-down, Destra: POV rover",
            "Drone WASD + Q/E (quota) | Rover Frecce",
            "FOV rover: PageUp/PageDown yaw, Home/End pitch",
            f"R=({rover_x:6.1f},{rover_y:6.1f},0.0)  D=({drone_x:6.1f},{drone_y:6.1f},{drone_z:6.1f})",
            f"Yaw={math.degrees(yaw):6.1f}deg  Pitch={math.degrees(pitch):6.1f}deg",
            f"Drone nel campo visivo: {'SI' if drone_visible else 'NO'}",
            "ESC per uscire",
        ]

        y = 10
        for line in info_lines:
            txt = small_font.render(line, True, HUD_TEXT)
            screen.blit(txt, (LEFT_PANEL_WIDTH + 12, y))
            y += 22

        pygame.display.flip()

    pygame.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
