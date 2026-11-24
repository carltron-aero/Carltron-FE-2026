"""Tie numeric/input-only worker lifetime to its creating parent on Linux."""
import ctypes,os,signal,sys


def owned_child(expected_parent,target,*args):
    if sys.platform.startswith('linux'):
        if ctypes.CDLL(None,use_errno=True).prctl(1,signal.SIGTERM)!=0:
            raise OSError(ctypes.get_errno(),'Could not install numeric worker parent-death signal')
        # Close the race where the parent exits before prctl has been set.
        if os.getppid()!=expected_parent:return
    target(*args)
