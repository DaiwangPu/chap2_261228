"""Three-lane signalised bus-lane study. No access to future demand in control."""
import hashlib
import os
from pathlib import Path


def fingerprint():
    digest = hashlib.sha256()
    root = Path(__file__).resolve().parent
    for p in [root.parent / "config.py", *sorted(root.glob("*.py"))]:
        digest.update(p.name.encode())
        digest.update(p.read_bytes())
    return digest.hexdigest()


# Numba's own timestamps do not detect edits to imported constants.
os.environ["NUMBA_CACHE_DIR"] = str(Path(__file__).resolve().parents[1] / ".jit" / fingerprint()[:16])
