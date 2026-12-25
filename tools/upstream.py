"""Verify the frozen upstream, compare a directory/ZIP or stage a fresh project."""
import argparse
import hashlib
import json
import shutil
import stat
from pathlib import Path, PurePosixPath
from zipfile import BadZipFile, ZipFile

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "tools/src3.json"
REQUIRED = {"engine.hpp", "cluster.cpp", "utils/hashtab.c", "rr.cl"}


def skip(p):
    return (any(part.startswith(".") or part == "__MACOSX" for part in p.parts)
            or p.suffix in {".o", ".obj", ".pyc", ".log"})


def entries(path):
    if path.is_dir():
        for f in sorted(path.rglob("*")):
            if skip(f.relative_to(path)):
                continue
            if f.is_symlink():
                raise ValueError(f"Unexpected symlink {f}")
            if f.is_file():
                yield f.relative_to(path).as_posix(), f.read_bytes()
    else:
        with ZipFile(path) as z:
            for info in z.infolist():
                if stat.S_ISLNK(info.external_attr >> 16):
                    raise ValueError(f"Unexpected symlink {info.filename}")
                if not info.is_dir():
                    yield info.filename, z.read(info)


def read(path, wrapped=False):
    files = {}
    seen = set()
    for name, data in entries(path):
        p = PurePosixPath(name)
        if not p.parts or p.is_absolute() or ".." in p.parts or "\\" in name or ":" in name:
            raise ValueError(f"Unsafe file name {name}")
        if skip(p):
            continue
        key = p.as_posix().casefold()
        if key in seen:
            raise ValueError(f"Duplicate path {p}")
        seen.add(key)
        files[p.as_posix()] = data
    if wrapped and files and len({s.split("/")[0] for s in files}) == 1 and all("/" in s for s in files):
        files = {s.split("/", 1)[1]: data for s, data in files.items()}
    if not REQUIRED.issubset(files):
        raise ValueError("Missing upstream sources " + str(sorted(REQUIRED - files.keys())))
    return files


def hashes(files):
    return {name: hashlib.sha256(data).hexdigest() for name, data in files.items()}


def differences(old, new):
    delta = sorted(name for name in old.keys() | new.keys() if old.get(name) != new.get(name))
    for name in delta:
        print("+" if name not in old else "-" if name not in new else "M", name)
    print(len(delta), "changed,", len(new), "upstream files")
    return delta


def current(expected):
    # The project root also contains independent additions. Check only the
    # paths delivered by the teacher and leave names like fast.cl alone.
    return {name: (ROOT / name).read_bytes() for name in expected
            if (ROOT / name).is_file() and not (ROOT / name).is_symlink()}


def stage(files, dest, expected):
    if dest.exists() or dest.is_symlink() or ROOT in dest.parents:
        raise ValueError("Choose a new, non-existing directory outside this project")
    # Reject colliding changes before writing anything. Source packages
    # may contain a top-level src/ wrapper but never our Git metadata.
    for name in files:
        if (name not in expected and (ROOT / name).exists()) or name == "tools/src3.json":
            raise ValueError("New upstream file conflicts with local project: " + name)
    dest.mkdir()
    # Copy only development files. Removed upstream files must stay removed.
    folders = {"gpu", "host", "tests", "examples", "tools", "utils"}
    top = {"Makefile", "README.md", "run_tests.sh", ".gitignore", ".gitattributes"}
    for f in ROOT.rglob("*"):
        rel = f.relative_to(ROOT)
        if rel.parts[0] not in folders and not (len(rel.parts) == 1 and (
                f.name in top or f.suffix in {".c", ".cpp", ".h", ".hpp", ".cl", ".clh"})):
            continue
        if (not f.is_file() or f.is_symlink() or f == MANIFEST or rel.as_posix() in expected
                or (skip(rel) and f.name not in top)):
            continue
        (dest / rel).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(f, dest / rel)
    for name, data in files.items():
        f = dest / name
        f.parent.mkdir(parents=True, exist_ok=True)
        with f.open("xb") as out:
            out.write(data)
    (dest / MANIFEST.relative_to(ROOT)).write_text(json.dumps(hashes(files), indent=2, sort_keys=True) + "\n")
    print("Created", dest, "Review changes, then run make test there.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="action", required=True)
    modes.add_parser("verify")
    for cmd in ("diff", "stage"):
        sub = modes.add_parser(cmd)
        sub.add_argument("source", type=Path)
        if cmd == "stage":
            sub.add_argument("destination", type=Path)
    args = parser.parse_args()
    expected = json.loads(MANIFEST.read_text())
    if differences(expected, hashes(current(expected))):
        raise ValueError("Local upstream differs from the manifest")
    if args.action != "verify":
        incoming = read(args.source, wrapped=True)
        differences(expected, hashes(incoming))
        if args.action == "stage":
            stage(incoming, args.destination.resolve(), expected)


if __name__ == "__main__":
    try:
        main()
    except (BadZipFile, OSError, ValueError) as err:
        raise SystemExit(str(err))
