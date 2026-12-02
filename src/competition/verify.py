"""Verify the archived source inventory and the selected competition source."""
import hashlib
import json
from pathlib import Path


def main():
    root = Path(__file__).resolve().parent
    archived = (root / "source-manifest.json").read_bytes().replace(b"\r\n", b"\n")
    manifest = json.loads(archived)
    update = json.loads((root / "dual-otos-manifest.json").read_text(encoding="utf-8"))
    if hashlib.sha256(archived).hexdigest() != update["field_source_manifest_sha256"]:
        raise SystemExit("The archived field source manifest has changed.")
    live_signs = json.loads((root / 'live-signs-manifest.json').read_text(encoding='utf-8'))
    expected = manifest["files"] | update["files"] | live_signs['files']
    for name, record in expected.items():
        data = (root / name).read_bytes()
        if record.get('normalize_lf'):
            data = data.replace(b'\r\n', b'\n')
        actual = hashlib.sha256(data).hexdigest()
        if actual != record["sha256"]:
            raise SystemExit(f"File differs from the competition source inventory: {name}")
    print(f'{manifest["build"]} source, dual-OTOS and live sign updates verified ({len(expected)} files).')


if __name__ == "__main__":
    main()
