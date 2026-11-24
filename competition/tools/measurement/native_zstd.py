"""Small binding to the installed Zstandard library; no package/system writes.

Ubuntu provides libzstd; Windows can use Git for Windows' native libzstd DLL.
CARLTRON_ZSTD_LIBRARY may explicitly select another installed native library.
Only one-shot, bounded native payload compression/decompression is exposed.
"""
import ctypes as C
import ctypes.util
from functools import lru_cache
import os
from pathlib import Path
import shutil
import sys


@lru_cache(maxsize=1)
def library():
    candidates=[os.environ.get('CARLTRON_ZSTD_LIBRARY'),ctypes.util.find_library('zstd')]
    git=shutil.which('git')
    if sys.platform=='win32' and git:
        candidates.append(str(Path(git).resolve().parents[1]/'mingw64/bin/libzstd.dll'))
    errors=[]
    for name in filter(None,candidates):
        try:
            directory=None
            if sys.platform=='win32' and Path(name).is_file():
                directory=os.add_dll_directory(str(Path(name).parent))
            try:lib=C.CDLL(name)
            finally:
                if directory:directory.close()
            lib.ZSTD_compressBound.argtypes=[C.c_size_t];lib.ZSTD_compressBound.restype=C.c_size_t
            lib.ZSTD_compress.argtypes=[C.c_void_p,C.c_size_t,C.c_void_p,C.c_size_t,C.c_int]
            lib.ZSTD_compress.restype=C.c_size_t
            lib.ZSTD_decompress.argtypes=[C.c_void_p,C.c_size_t,C.c_void_p,C.c_size_t]
            lib.ZSTD_decompress.restype=C.c_size_t
            lib.ZSTD_isError.argtypes=[C.c_size_t];lib.ZSTD_isError.restype=C.c_uint
            lib.ZSTD_getErrorName.argtypes=[C.c_size_t];lib.ZSTD_getErrorName.restype=C.c_char_p
            lib.ZSTD_versionString.argtypes=[];lib.ZSTD_versionString.restype=C.c_char_p
            return lib
        except (OSError,AttributeError) as error:errors.append(str(error))
    raise RuntimeError('Installed native Zstandard library required; set CARLTRON_ZSTD_LIBRARY. '+str(errors))


def checked(lib,size):
    if lib.ZSTD_isError(size):raise ValueError('Zstandard: '+lib.ZSTD_getErrorName(size).decode())
    return size


def version():
    return library().ZSTD_versionString().decode()


def compress(payload):
    lib=library();view=memoryview(payload).cast('B')
    source=None
    try:
        source=C.c_char_p(bytes(view)) if view.readonly else (C.c_char*view.nbytes).from_buffer(view)
        capacity=lib.ZSTD_compressBound(view.nbytes);dest=C.create_string_buffer(capacity)
        size=checked(lib,lib.ZSTD_compress(dest,capacity,source,view.nbytes,1))
        return C.string_at(dest,size)
    finally:
        del source
        view.release()


def decompress(payload,expected):
    if type(expected) is not int or not 0<=expected<=16*1024**2:
        raise ValueError('Decoded native payload exceeds bounds')
    lib=library();dest=C.create_string_buffer(expected)
    size=checked(lib,lib.ZSTD_decompress(dest,expected,C.c_char_p(payload),len(payload)))
    if size!=expected:raise ValueError('Decoded native payload length mismatch')
    return C.string_at(dest,size)
