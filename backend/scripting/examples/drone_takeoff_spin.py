"""drone_takeoff_spin.py - Esempio minimale: decollo, hover e rotazione continua."""

from scripting.api import DroneScript


class DroneTakeoffSpin(DroneScript):
    def on_start(self):
        self.target_altitude = self.get_float_setting("target_altitude", 2.6)
        self.yaw_rate = self.get_float_setting("yaw_rate", 0.4)
        self.forward_speed = self.get_float_setting("forward_speed", 0.0)
        self.altitude_gain = self.get_float_setting("altitude_gain", 0.5)

    def on_update(self, dt):
        altitude = self.read_altimeter()
        self.hold_altitude(
            self.target_altitude,
            gain=self.altitude_gain,
            max_ascend=0.6,
            max_descend=0.4,
            deadband=0.08,
        )
        self.rotate(self.yaw_rate)
        self.move_forward(self.forward_speed if altitude >= self.target_altitude - 0.2 else 0.0)
        self.set_debug_vector([0.0, 0.0, -max(0.0, self.forward_speed) * 2.4], frame="local")

    def on_collision(self, other_id, collision_info):
        self.stop()
        self.set_thrust(0.2)