"""rover_zigzag.py - Rover dimostrativo: avanza zigzagando con pochi parametri."""

from scripting.api import RoverScript


class RoverZigZag(RoverScript):
    def on_start(self):
        self.cruise_throttle = self.get_float_setting("cruise_throttle", 0.65)
        self.steering_amplitude = self.get_float_setting("steering_amplitude", 0.75)
        self.switch_interval = self.get_float_setting("switch_interval", 1.25)
        self.brake_on_collision = self.get_float_setting("brake_on_collision", 1.0)

    def on_update(self, dt):
        phase_index = int(self.get_elapsed_time() / self.switch_interval)
        steering_sign = -1.0 if phase_index % 2 == 0 else 1.0
        steering = steering_sign * self.steering_amplitude

        self.set_throttle(self.cruise_throttle)
        self.set_steering(steering)
        self.set_brake(0.0)
        self.set_debug_vector([steering * 1.2, 0.0, -self.cruise_throttle * 2.2], frame="local")

    def on_collision(self, other_id, collision_info):
        self.set_throttle(0.0)
        self.set_brake(self.brake_on_collision)