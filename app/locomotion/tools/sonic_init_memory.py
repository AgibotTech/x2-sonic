"""Release unused startup allocations before loading another large model."""
import ctypes
import gc
import sys


def trim_unused_heap():
    gc.collect()
    if not sys.platform.startswith('linux'):
        return False
    try:
        trim=ctypes.CDLL(None).malloc_trim
    except AttributeError:
        return False
    trim.argtypes=[ctypes.c_size_t]
    trim.restype=ctypes.c_int
    return bool(trim(0))
