# Migrazione della riscrittura locale — 2026-09-03

Questo commit conserva come WIP la riscrittura locale del simulatore prima della
formattazione del PC. Il repository remoto conteneva in precedenza soltanto il
prototipo Pygame iniziale; quel file è stato spostato in `legacy/` e rimane anche
nella cronologia Git.

## Verifiche eseguite

- 49 test backend superati con Python 3.10;
- nessun file `.env`, database, chiave, token o credenziale rilevato nei sorgenti;
- frontend basato su Three.js 0.160.0 caricato da CDN;
- dipendenze backend documentate in `backend/requirements.txt` e
  `backend/requirements-dev.txt`.

## Materiale escluso perché ricostruibile

- `backend/output/`: otto tracciati di profiling JSONL, circa 152,8 MB;
- `__pycache__/`, `.pytest_cache/` e bytecode Python;
- `backend/tests/_tmp_*/`: immagini temporanee create dai test;
- `frontend/static/aruco/`: PNG generati automaticamente all’avvio in base alla
  scena caricata;
- eventuali ambienti virtuali e file PID.

Nessuno degli elementi esclusi contiene sorgente necessario al ripristino del
progetto. Per ricreare l’ambiente installare le dipendenze indicate nel README e
rieseguire i test.
