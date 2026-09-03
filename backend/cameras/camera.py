"""
camera.py — Sistema telecamere.

Ogni telecamera è definita con posizione e rotazione RELATIVE al veicolo parent.
Quando il frontend richiede la vista FPV, il backend calcola la posizione/rotazione
mondiale della telecamera combinando la posa del veicolo con l'offset locale.

Le telecamere possono essere:
  - Montate su un veicolo (posizione relativa)
  - Libere nella scena (posizione assoluta — gestita dal frontend con OrbitControls)

Rotazioni locali: angoli di Eulero [pitch, yaw, roll] in gradi per semplicità
di configurazione. Internamente converite in quaternioni per il protocollo.
"""

import numpy as np
import math


class Camera:
    """
    Telecamera configurabile, montabile su veicoli.
    
    Attributes:
        camera_id:       Identificatore univoco (es. "front_cam")
        name:            Nome leggibile (es. "Camera Frontale")
        local_position:  Posizione relativa al veicolo [x, y, z]
        local_rotation:  Rotazione relativa [pitch, yaw, roll] in gradi
        fov:             Campo visivo in gradi
    """

    def __init__(self, camera_id: str, name: str = "",
                 local_position=None, local_rotation=None,
                 fov: float = 90):
        self.camera_id = camera_id
        self.name = name or camera_id
        self.local_position = np.array(local_position or [0, 0, 0], dtype=float)
        self.local_rotation_euler = np.array(local_rotation or [0, 0, 0], dtype=float)
        self.fov = fov

        # Pre-calcola il quaternione locale dalla rotazione Euler
        self._local_quat = self._euler_to_quaternion(self.local_rotation_euler)

    def get_world_state(self, parent_position, parent_rotation) -> dict:
        """
        Calcola la posizione e rotazione mondiali della telecamera.
        
        Args:
            parent_position: [x, y, z] posizione del veicolo parent
            parent_rotation: [qx, qy, qz, qw] rotazione del veicolo parent
            
        Returns:
            Dizionario con position e rotation mondiali
        """
        parent_pos = np.array(parent_position)
        parent_quat = np.array(parent_rotation)

        # Ruota l'offset locale per l'orientamento del parent
        world_offset = self._rotate_vector_by_quaternion(
            self.local_position, parent_quat)

        # Posizione mondiale = posizione parent + offset ruotato
        world_pos = parent_pos + world_offset

        # Rotazione mondiale = rotazione parent * rotazione locale
        world_quat = self._multiply_quaternions(parent_quat, self._local_quat)

        return {
            "position": world_pos.tolist(),
            "rotation": world_quat.tolist(),
            "fov": self.fov,
        }

    # ─────────────────────────────────────────────────────────────
    # Utility matematiche per quaternioni
    # Isolate qui per non dipendere da librerie esterne
    # ─────────────────────────────────────────────────────────────

    @staticmethod
    def _euler_to_quaternion(euler_degrees) -> np.ndarray:
        """
        Converte angoli di Eulero [pitch, yaw, roll] in gradi
        a quaternione [qx, qy, qz, qw].
        
        Ordine di rotazione: YXZ (yaw → pitch → roll)
        Compatibile con Three.js default.
        """
        pitch = math.radians(euler_degrees[0])
        yaw = math.radians(euler_degrees[1])
        roll = math.radians(euler_degrees[2])

        # Quaternioni individuali per ogni asse
        cy = math.cos(yaw / 2)
        sy = math.sin(yaw / 2)
        cp = math.cos(pitch / 2)
        sp = math.sin(pitch / 2)
        cr = math.cos(roll / 2)
        sr = math.sin(roll / 2)

        # Combinazione YXZ
        qw = cy * cp * cr + sy * sp * sr
        qx = cy * sp * cr + sy * cp * sr
        qy = sy * cp * cr - cy * sp * sr
        qz = cy * cp * sr - sy * sp * cr

        return np.array([qx, qy, qz, qw])

    @staticmethod
    def _multiply_quaternions(q1, q2) -> np.ndarray:
        """
        Moltiplica due quaternioni: risultato = q1 * q2
        Formato: [qx, qy, qz, qw]
        """
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2

        return np.array([
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2,
        ])

    @staticmethod
    def _rotate_vector_by_quaternion(v, q) -> np.ndarray:
        """
        Ruota un vettore v per un quaternione q.
        v: [x, y, z]
        q: [qx, qy, qz, qw]
        
        Formula: v' = q * v * q^(-1)
        Implementazione ottimizzata senza creare quaternione intermediario.
        """
        qx, qy, qz, qw = q
        vx, vy, vz = v

        # Calcolo con prodotti incrociati (più efficiente)
        tx = 2 * (qy * vz - qz * vy)
        ty = 2 * (qz * vx - qx * vz)
        tz = 2 * (qx * vy - qy * vx)

        return np.array([
            vx + qw * tx + qy * tz - qz * ty,
            vy + qw * ty + qz * tx - qx * tz,
            vz + qw * tz + qx * ty - qy * tx,
        ])
