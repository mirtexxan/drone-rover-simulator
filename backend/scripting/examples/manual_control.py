"""
manual_control.py — Script di esempio: controllo manuale.

Questo script NON fa nulla di automatico.
Lascia il controllo completo all'utente tramite tastiera.

È lo script di default quando nessuno script è assegnato a un veicolo:
l'input dell'utente arriva direttamente al veicolo.

Lo includiamo come esempio per mostrare la struttura base di uno script.
"""

from scripting.api import DroneScript


class ManualDroneControl(DroneScript):
    """
    Script che non override il controllo manuale.
    L'utente controlla il drone direttamente dalla tastiera.
    """

    def on_start(self):
        # Nessuna inizializzazione necessaria
        print("[ManualControl] Drone pronto per controllo manuale.")

    def on_update(self, dt):
        # Non facciamo nulla: l'input arriva direttamente dal client
        pass

    def on_collision(self, other_id, collision_info):
        print(f"[ManualControl] Collisione con: {other_id}")
