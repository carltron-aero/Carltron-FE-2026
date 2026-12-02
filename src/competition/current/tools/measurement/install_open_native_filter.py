"""Build the tested planar filter kernel into the installed Open package."""

import ctypes
from pathlib import Path
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[2]
    source = root/'tools/measurement/obstacle_bench/native_slot_kernels.cpp'
    with tempfile.TemporaryDirectory(prefix='.open-native-', dir=root) as directory:
        output = Path(directory)/'native-slot-kernels.so'
        subprocess.run(['g++', '-O3', '-std=c++17', '-ffp-contract=off', '-Wall', '-Wextra',
                        '-shared', '-fPIC', str(source), '-o', str(output)], check=True)
        kernel = ctypes.CDLL(str(output))
        kernel.planar_predict
        kernel.planar_scalar_update
        output.replace(root/output.name)


if __name__ == '__main__':
    main()
