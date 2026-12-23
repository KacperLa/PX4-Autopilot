"""Create a private, source-only NuttX tree for the Ron FMUv5 application."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def git(repo, *args):
    return subprocess.check_output(["git", "-C", repo, *args])


def prepare(source, build, config):
    # NuttX uses in-source object files. Never import another variant's .o
    # files, even if our own Ninja build directory is entirely new.
    digest = hashlib.sha256(config.read_bytes())
    digest.update(os.getenv("PX4_EXTRA_NUTTX_CONFIG", "").encode())
    for tree in ("nuttx", "apps"):
        repo = source / tree
        digest.update(git(repo, "rev-parse", "HEAD"))
        digest.update(git(repo, "diff", "--binary", "HEAD"))
    dest = build / ("ron-os-" + digest.hexdigest()[:16])
    if not dest.is_dir():
        with tempfile.TemporaryDirectory(dir=build) as tmp:
            stage = Path(tmp) / "os"
            for tree in ("nuttx", "apps"):
                repo = source / tree
                target = stage / tree
                target.mkdir(parents=True)
                git(repo, "checkout-index", "--all", f"--prefix={target}/")
                for name in git(repo, "diff", "--name-only", "-z").split(b"\0"):
                    if not name:
                        continue
                    src, out = repo / os.fsdecode(name), target / os.fsdecode(name)
                    out.unlink(missing_ok=True)
                    if src.exists() or src.is_symlink():
                        shutil.copy2(src, out, follow_symlinks=False)
            stage.rename(dest)
    print(dest)


if __name__ == "__main__":
    prepare(*map(Path, sys.argv[1:]))
