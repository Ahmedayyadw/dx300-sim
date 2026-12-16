"""Read-only inventory of PR changes and untracked text. Run at repository root."""

import subprocess
from collections import Counter, defaultdict
from pathlib import Path


def git(*args):
    return subprocess.check_output(["git", *args]).decode().splitlines()


def category(name):
    ext = Path(name).suffix.lower()
    if ext in (".step", ".sldprt", ".sldasm", ".stl"):
        return "CAD"
    if ext in (".csv", ".npz", ".gz", ".mat"):
        return "Numerical files"
    if ext in (".png", ".gif", ".mp4", ".pdf"):
        return "Figures and documents"
    if ext in (".slx", ".mlapp"):
        return "MATLAB models/apps"
    if ext in (".py", ".m", ".sh"):
        return "Source"
    if ext in (".md", ".html", ".xlsx"):
        return "Documentation"
    return "Metadata and other"


def main():
    base = git("merge-base", "origin/master", "HEAD")[0]
    files = {}
    for item in git("ls-tree", "-rl", "HEAD"):
        fields, path = item.split("\t", 1)
        _, _, sha, size = fields.split()
        files[path] = (sha, int(size) if size != "-" else 0)
    stats = defaultdict(Counter)
    copies = Counter()
    totals = Counter()
    largest = []
    for entry in git("diff", "--numstat", "--no-renames", base, "HEAD"):
        plus, minus, name = entry.split("\t", 2)
        sha, size = files.get(name, (None, 0))
        if sha:
            copies[sha] += 1
        delta = Counter(
            files=1,
            binary=int(plus == "-"),
            added=int(plus.replace("-", "0")),
            deleted=int(minus.replace("-", "0")),
            bytes=size,
        )
        stats[category(name)].update(delta)
        totals.update(delta)
        largest.append((delta["added"], name))
    print("Base", base, "Head", git("rev-parse", "HEAD")[0])
    for label, c in sorted(stats.items()):
        print(label, *(c[k] for k in ("files", "binary", "added", "deleted", "bytes")))
    print(totals, "repeated blobs beyond first", sum(copies.values()) - len(copies))
    print("Largest", sorted(largest, reverse=True)[:6])
    local = Counter()
    for name in git("ls-files", "--others", "--exclude-standard"):
        path = Path(name)
        if path.is_symlink() or not path.is_file():
            continue
        data = path.read_bytes()
        if b"\x00" not in data[:8000]:
            local[category(name)] += data.count(b"\n") + int(
                bool(data) and not data.endswith(b"\n")
            )
    print("Untracked text estimate", local, sum(local.values()))


if __name__ == "__main__":
    main()
