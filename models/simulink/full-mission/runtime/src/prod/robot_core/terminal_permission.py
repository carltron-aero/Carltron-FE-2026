"""Check the foreground supervisor's keep-open pipe without waiting for input."""
import ctypes
import os
import sys


class _PollFd(ctypes.Structure):
    _fields_ = (("fd", ctypes.c_int), ("events", ctypes.c_short), ("revents", ctypes.c_short))


_poll = None
if sys.platform.startswith("linux"):
    import select
    # Ordinary Python I/O releases the interpreter even for a zero timeout.
    # Some callers hold the mission state lock. Only this bounded, zero-timeout
    # syscall may run with the interpreter held. No file contents are read.
    _poll = ctypes.PyDLL(None).poll
    _poll.argtypes = (ctypes.POINTER(_PollFd), ctypes.c_ulong, ctypes.c_int)
    _poll.restype = ctypes.c_int


def pipe_has_live_writer(fd: int) -> bool:
    """Check an empty keep-open pipe. Its writer signals shutdown by closing."""
    if _poll is not None:
        entry = _PollFd(fd, select.POLLIN, 0)
        # A closed writer, invalid descriptor, poll error or unexpected data
        # withdraws permission. The supervisor never writes to this pipe.
        return fd >= 0 and _poll(ctypes.byref(entry), 1, 0) == 0
    try:
        os.read(fd, 1)
    except BlockingIOError:
        return True
    except OSError:
        return False
    return False
