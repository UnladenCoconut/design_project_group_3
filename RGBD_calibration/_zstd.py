"""Decode the per-message Zstandard wrapper used by newer SDK recordings.

Uses the system libzstd through ctypes. Loaded lazily, so importing the package
never fails on a machine without libzstd; only decoding a compressed blob does.
"""
import ctypes
import ctypes.util

_MAGIC = b'\x28\xb5\x2f\xfd'
_lib = None


def _library():
    global _lib
    if _lib is None:
        name = ctypes.util.find_library('zstd')
        if name is None:
            raise RuntimeError('libzstd not found; needed only for Zstd-compressed recordings')
        lib = ctypes.CDLL(name)
        lib.ZSTD_getFrameContentSize.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
        lib.ZSTD_getFrameContentSize.restype = ctypes.c_ulonglong
        lib.ZSTD_decompress.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
        lib.ZSTD_decompress.restype = ctypes.c_size_t
        lib.ZSTD_isError.argtypes = [ctypes.c_size_t]
        lib.ZSTD_isError.restype = ctypes.c_uint
        _lib = lib
    return _lib


def decode(blob):
    """Return raw CDR bytes; uncompressed blobs pass through unchanged."""
    blob = bytes(blob)
    if not blob.startswith(_MAGIC):
        return blob
    lib = _library()
    size = lib.ZSTD_getFrameContentSize(blob, len(blob))
    if not 0 < size <= 64*1024*1024:
        raise ValueError('Invalid/unknown/oversize Zstd frame length')
    dest = ctypes.create_string_buffer(size)
    result = lib.ZSTD_decompress(dest, size, blob, len(blob))
    if lib.ZSTD_isError(result) or result != size:
        raise ValueError('Zstd decompression failed')
    return dest.raw
