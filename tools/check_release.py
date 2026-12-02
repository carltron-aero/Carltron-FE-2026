"""Verify the files shipped with this engineering journal edition."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "release-manifest.json"
EDITION = "International Final edition 1.4"


def checksum(path, normalize):
    content = path.read_bytes()
    if normalize:
        content = content.replace(b"\r\n", b"\n")
    return hashlib.sha256(content).hexdigest()


def write_manifest():
    # Match Git's text handling for an exported checkout. The archived source and
    # measurement files marked -text retain their exact recorded bytes.
    index = subprocess.check_output(
        ["git", "ls-files", "--eol", "--cached", "--others", "--exclude-standard", "-z"], cwd=ROOT
    ).decode("utf-8")
    files = {}
    for row in filter(None, index.split("\0")):
        metadata, name = row.split("\t", 1)
        if name == MANIFEST.name or not (ROOT / name).is_file():
            continue
        tags = metadata.split()
        normalize = any(tag in {"w/lf", "w/crlf", "w/mixed"} for tag in tags) and "attr/-text" not in tags
        files[name] = {"sha256": checksum(ROOT / name, normalize), "lf": normalize}
    MANIFEST.write_text(
        json.dumps({"edition": EDITION, "files": files}, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
        newline="\n",
    )


def verify_manifest():
    content = MANIFEST.read_bytes().replace(b"\r\n", b"\n")
    manifest = json.loads(content)
    if manifest["edition"] != EDITION or not manifest["files"]:
        raise SystemExit("The manifest does not identify this release.")
    problems = []
    for name, recorded in manifest["files"].items():
        path = ROOT / name
        if not path.is_file():
            problems.append(f"Missing: {name}")
        elif checksum(path, recorded["lf"]) != recorded["sha256"]:
            problems.append(f"Changed: {name}")
    if problems:
        raise SystemExit("\n".join(problems))
    print(f"{EDITION}: {len(manifest['files'])} files verified.")
    print(f"Manifest SHA-256: {hashlib.sha256(content).hexdigest()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="record a new edition from a Git worktree")
    if parser.parse_args().write:
        write_manifest()
    verify_manifest()


if __name__ == "__main__":
    main()
