"""
entity.py — Classe base per ogni oggetto presente nella scena.

Ogni entità (ostacolo, veicolo, elemento decorativo) estende Entity.
Entity fornisce:
  - Identità univoca (id)
  - Posizione e rotazione nel mondo
    - Collegamento al body fisico del motore arcade
  - Serializzazione a dizionario per il protocollo WebSocket

Questa classe è volutamente minimale: i comportamenti specifici
(movimento, sensori, etc.) vanno nelle sottoclassi.
"""

import numpy as np


class Entity:
    """
    Rappresenta un oggetto generico nella scena 3D.
    
    Attributes:
        entity_id:   Identificatore univoco (es. "wall_1", "drone_1")
        entity_type: Tipo di entità (es. "box", "sphere", "drone", "rover")
        position:    Posizione [x, y, z] nel mondo (Y-up)
        rotation:    Rotazione come quaternione [x, y, z, w]
        physics_id:  ID del body nel motore fisico (None se non ha corpo fisico)
    """

    def __init__(self, entity_id: str, entity_type: str,
                 position=None, rotation=None):
        self.entity_id = entity_id
        self.entity_type = entity_type

        # Posizione nel mondo (default: origine)
        self.position = np.array(position or [0.0, 0.0, 0.0], dtype=float)

        # Rotazione come quaternione [x, y, z, w] (default: nessuna rotazione)
        self.rotation = np.array(rotation or [0.0, 0.0, 0.0, 1.0], dtype=float)

        # ID del body fisico assegnato da PhysicsEngine
        self.physics_id: int | None = None

    def get_state(self) -> dict:
        """
        Restituisce lo stato dell'entità come dizionario serializzabile JSON.
        Utilizzato per inviare aggiornamenti al frontend via WebSocket.
        
        Le sottoclassi possono sovrascrivere per aggiungere campi specifici
        (es. velocità rotori del drone, velocità ruote del rover).
        """
        return {
            "id": self.entity_id,
            "type": self.entity_type,
            "position": self.position.tolist(),
            "rotation": self.rotation.tolist(),
        }

    def sync_from_physics(self, physics_engine):
        """
        Aggiorna posizione e rotazione leggendo lo stato dal motore fisico.
        Chiamato ogni tick dalla simulazione DOPO il passo fisico.
        """
        if self.physics_id is not None:
            pos, rot = physics_engine.get_body_state(self.physics_id)
            self.position = np.array(pos)
            self.rotation = np.array(rot)

    def __repr__(self):
        return f"Entity('{self.entity_id}', type='{self.entity_type}', pos={self.position.tolist()})"
