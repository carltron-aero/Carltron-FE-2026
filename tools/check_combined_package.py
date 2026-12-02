"""Check the combined Pi download and exercise its hardware-free startup paths."""

import argparse
from hashlib import sha256
import json
from pathlib import Path, PurePosixPath
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[1]
RUNTIME = "src/competition/current"
CONFIG = "config/pi5"
RELEASE = ROOT / "docs/testing/combined-package.json"


def verify_inventory(package, release):
    if sha256(package.read_bytes()).hexdigest() != release["sha256"]:
        raise ValueError("The ZIP fingerprint differs from the release receipt")
    with ZipFile(package) as archive:
        names = archive.namelist()
        inventory = json.loads(archive.read("SHA256.json"))
        if len(set(names)) != len(names) or set(names) != inventory.keys() | {"SHA256.json"}:
            raise ValueError("The ZIP inventory differs from the manifest")
        runtime = json.loads(archive.read(f"{RUNTIME}/runtime-manifest.json"))
        expected = {f"{RUNTIME}/{name}" for name in runtime["files"]}
        expected.add(f"{RUNTIME}/runtime-manifest.json")
        expected.update(f"{CONFIG}/{name}" for name in release["configuration"])
        if inventory.keys() != expected or len(inventory) != release["files"]:
            raise ValueError("The combined profile contents differ from the release receipt")
        for name, fingerprint in inventory.items():
            path = PurePosixPath(name)
            if path.is_absolute() or ".." in path.parts or "\\" in name:
                raise ValueError(f"Unexpected member path: {name}")
            if sha256(archive.read(name)).hexdigest() != fingerprint:
                raise ValueError(f"Changed archive member: {name}")
            source = (ROOT / name).read_bytes()
            if name.startswith(f"{CONFIG}/") and path.suffix != ".dtbo":
                source = source.replace(b"\r\n", b"\n")
            if sha256(source).hexdigest() != fingerprint:
                raise ValueError(f"Archive member differs from the journal source: {name}")
        for name, fingerprint in runtime["files"].items():
            if inventory[f"{RUNTIME}/{name}"] != fingerprint:
                raise ValueError(f"Runtime fingerprint changed: {name}")
        for kernel in ("native-slot-kernels.so", "obstacle-clearance-kernels.so"):
            blob = archive.read(f"{RUNTIME}/{kernel}")
            if blob[:6] != b"\x7fELF\x02\x01" or struct.unpack_from("<HH", blob, 16) != (3, 183):
                raise ValueError(f"{kernel} is not a little-endian AArch64 shared object")
    print(f"Verified {len(expected)} packaged files against the journal source and both AArch64 ELF headers.", flush=True)


def check_startup(package):
    with TemporaryDirectory(prefix="carltron-combined-") as directory:
        with ZipFile(package) as archive:
            archive.extractall(directory)
        runtime = Path(directory) / RUNTIME
        entry = "tools/measurement/run_combined_competition.py"
        result = subprocess.run(
            [sys.executable, "-B", entry, "--check", "--secondary-otos-bus", "3",
             "--require-fresh-start", "--obstacle-fast-straights", "--obstacle-volume-clearance",
             "--obstacle-rolling-preview"], cwd=runtime, text=True, capture_output=True, check=True,
        )
        options = json.loads(result.stdout)
        expected = dict(profile="combined", physical_start=True, fresh_press_required=True,
                        secondary_otos_bus=3, http_portal=False, hardware_accessed=False,
                        obstacle_fast_straights=True, obstacle_volume_clearance=True,
                        obstacle_rolling_preview=True)
        if any(options.get(key) != value for key, value in expected.items()):
            raise ValueError("The extracted launcher resolved a different competition profile")
        print("Checked the extracted combined entry point with two configured OTOS buses and a fresh start.", flush=True)
        subprocess.run([sys.executable, "-B", "tools/measurement/test_release_start.py"],
                       cwd=runtime, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inventory-only", action="store_true", help="skip the Python runtime checks")
    args = parser.parse_args()
    release = json.loads(RELEASE.read_bytes())
    package = ROOT / release["path"]
    verify_inventory(package, release)
    if not args.inventory_only:
        check_startup(package)


if __name__ == "__main__":
    main()
