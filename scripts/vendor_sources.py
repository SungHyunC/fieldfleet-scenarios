#!/usr/bin/env python3
"""Refresh or verify the exact first-party files used by the scenarios."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "vendor" / "lock.json"
PATHS = {
    f"fieldfleet-{name}": ("CMakeLists.txt", f"include/fieldfleet/{name}.hpp", f"src/{name}.cpp")
    for name in ("sim", "planner", "behavior", "coordinator")
}
PATHS["fieldfleet-analysis"] = (
    "README.md", "pyproject.toml",
    *(f"src/fieldfleet_analysis/{module}.py" for module in (
        "__init__", "__main__", "bag", "demo", "metrics", "output", "plot"
    )),
)


def url(repo):
    return f"https://github.com/SungHyunC/{repo}.git"


def git(*args, cwd=None):
    return subprocess.check_output(["git", *args], cwd=cwd)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def refresh(source_root):
    lock = {}
    snapshots = {}
    with tempfile.TemporaryDirectory(prefix="fieldfleet-vendor-") as temp:
        for repo, paths in PATHS.items():
            checkout = (source_root or Path(temp)) / repo
            if source_root is None:
                git("clone", "--quiet", "--depth", "1", "--branch", "main", url(repo), str(checkout))
            if git("remote", "get-url", "origin", cwd=checkout).decode().strip() != url(repo):
                raise ValueError(f"Unexpected origin for {repo}")
            commit = git("rev-parse", "refs/remotes/origin/main", cwd=checkout).decode().strip()
            remote = git("ls-remote", "--exit-code", "origin", "refs/heads/main", cwd=checkout)
            if commit != remote.decode().split()[0]:
                raise ValueError(f"Fetch current origin/main in {repo} first")
            snapshot = {path: git("show", f"{commit}:{path}", cwd=checkout) for path in paths}
            snapshots[repo] = snapshot
            lock[repo] = {"url": url(repo), "commit": commit,
                          "sha256": {path: digest(data) for path, data in snapshot.items()}}

    for repo, snapshot in snapshots.items():
        for path, data in snapshot.items():
            target = MANIFEST.parent / repo / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
    MANIFEST.write_text(json.dumps(lock, indent=2, sort_keys=True) + "\n", encoding="utf-8", newline="\n")


def verify(source_root):
    lock = json.loads(MANIFEST.read_text(encoding="utf-8"))
    if lock.keys() != PATHS.keys():
        raise ValueError("Lock repositories differ from the allowlist")
    for repo, paths in PATHS.items():
        source = MANIFEST.parent / repo
        entry = lock[repo]
        commit = entry["commit"]
        if (entry["url"] != url(repo) or set(entry["sha256"]) != set(paths)
                or len(commit) != 40 or any(c not in "0123456789abcdef" for c in commit)):
            raise ValueError(f"Invalid lock entry for {repo}")
        if {p.relative_to(source).as_posix() for p in source.rglob("*") if p.is_file()} != set(paths):
            raise ValueError(f"Vendored paths differ from the allowlist in {repo}")
        override = source_root / repo if source_root else None
        if override and git("rev-parse", "HEAD", cwd=override).decode().strip() != commit:
            raise ValueError(f"Checkout for {repo} does not match {commit}")
        for path in paths:
            if digest((source / path).read_bytes()) != entry["sha256"][path]:
                raise ValueError(f"Vendored checksum mismatch in {repo}/{path}")
            if override:
                blob = git("show", f"{commit}:{path}", cwd=override)
                worktree = (override / path).read_bytes().replace(b"\r\n", b"\n")
                if digest(blob) != entry["sha256"][path] or worktree != blob.replace(b"\r\n", b"\n"):
                    raise ValueError(f"Sibling source mismatch in {repo}/{path}")
        print(f"{repo} {commit}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("refresh", "verify"))
    parser.add_argument("--upstream-root", type=Path, help="directory containing the five sibling checkouts")
    args = parser.parse_args()
    try:
        source_root = args.upstream_root.resolve() if args.upstream_root else None
        if args.command == "refresh":
            refresh(source_root)
        verify(source_root)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"vendor_sources: {error}\n")


if __name__ == "__main__":
    main()
