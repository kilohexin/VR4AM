"""Check the Windows AR60 runtime and unified web build without loading the SDK."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def check(root, with_sdk):
    manifest = json.loads((root / "docs/ar60-release.json").read_text(encoding="utf8"))
    errors = []
    for directory, pattern in (("web/dist", "*"), ("backend/app", "*.py")):
        for path in (root / directory).rglob(pattern):
            name = path.relative_to(root).as_posix()
            if path.is_file() and name not in manifest:
                errors.append(f"unexpected: {name}")
    checked = 0
    for name, digest in manifest.items():
        if name.startswith(".venv/") and not with_sdk:
            continue
        path = root / name
        if not path.is_file():
            errors.append(f"missing: {name}")
        elif sha256(path.read_bytes()).hexdigest() != digest:
            errors.append(f"changed: {name}")
        else:
            checked += 1
    return checked, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--with-sdk", action="store_true", help="Also compare the installed SDK bytes")
    count, errors = check(ROOT, parser.parse_args().with_sdk)
    if errors:
        raise SystemExit("AR60 release mismatch\n" + "\n".join(errors))
    print(f"AR60 continuity verified: {count} files")
