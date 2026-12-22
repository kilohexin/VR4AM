"""Check the Windows AR60 runtime and unified web build without loading the SDK."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def manifest_for(root):
    return json.loads((root / "docs/ar60-release.json").read_text(encoding="utf8"))


def release_id(files):
    # Use only the public, path-independent inputs bound by the backend.
    # Proxy tooling is validated by check(), not loaded by the motion process.
    bound = {name: digest for name, digest in files.items()
             if name.startswith(("backend/app/", "scripts/", ".venv/", "web/dist/"))}
    return sha256(json.dumps(bound, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def require_release(root, actual):
    if release_id(manifest_for(root)) != actual:
        raise ValueError("ar60_release_mismatch")


def check(root, with_sdk):
    manifest = manifest_for(root)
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
    parser.add_argument("--release-id", action="store_true", help="Check SDK too and print only the release ID")
    args = parser.parse_args()
    count, errors = check(ROOT, args.with_sdk or args.release_id)
    if errors:
        raise SystemExit("AR60 release mismatch\n" + "\n".join(errors))
    print(release_id(manifest_for(ROOT)) if args.release_id else f"AR60 continuity verified: {count} files")
