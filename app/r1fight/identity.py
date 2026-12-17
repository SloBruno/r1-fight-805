"""Deterministic, path-bound SHA-256 identities; not artifact authentication."""
import hashlib
import os
import stat
from pathlib import Path

def tree_digest(root, python_only=False):
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise ValueError("identity root must be a directory, not a symlink")
    files = []
    for base, dirs, names in os.walk(root, followlinks=False):
        for name in dirs + names:
            p = Path(base) / name
            mode = p.lstat().st_mode
            if stat.S_ISLNK(mode) or not (stat.S_ISDIR(mode) or stat.S_ISREG(mode)):
                raise ValueError("unsupported identity tree entry")
            if stat.S_ISREG(mode) and (not python_only or p.suffix == ".py"):
                files.append(p)
    if not files:
        raise ValueError("empty identity tree")
    h = hashlib.sha256(b"r1-fight-tree-v1\0")
    for p in sorted(files, key=lambda x: x.relative_to(root).as_posix().encode()):
        name = p.relative_to(root).as_posix().encode()
        data = p.read_bytes()
        h.update(len(name).to_bytes(8, "big")); h.update(name)
        h.update(len(data).to_bytes(8, "big")); h.update(data)
    return h.hexdigest()
