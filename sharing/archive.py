"""Small lossless per-step trace. Stream in batches with read_frames(path)."""
import gzip
import struct

import numpy as np

FRAME = struct.Struct("<I8sBBBB5d")
DTYPE = np.dtype([("tick", "<u4"), ("id", "S8"), ("kind", "u1"), ("lane", "u1"),
                  ("signal", "u1"), ("mask", "u1"), ("x", "<f8"), ("v", "<f8"),
                  ("y", "<f8"), ("angle", "<f8"), ("lateral", "<f8")])


def read_frames(path, batch=65536):
    """signal is the ASCII byte (G/y/r), mask is a bit per geometrically occupied lane."""
    with gzip.open(path, "rb") as f:
        while raw := f.read(batch * DTYPE.itemsize):
            yield np.frombuffer(raw, dtype=DTYPE)
