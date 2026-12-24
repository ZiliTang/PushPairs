"""Compile both reference policies against this Python installation."""
import os, shutil, subprocess, tempfile
from pathlib import Path
from pymunk import _chipmunk

ROOT = Path(__file__).resolve().parent


def main():
    for version in ("astra", "blocked"):
        out = ROOT / "build" / version
        out.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=out) as td:
            tmp = Path(td)
            for src in (ROOT / "astra").iterdir():
                if src.suffix in {".h", ".cpp", ".py"}:
                    shutil.copyfile(src, tmp / src.name)
            if version == "blocked":
                subprocess.run(
                    [
                        "patch",
                        "--batch",
                        "-p0",
                        "-i",
                        str(ROOT / "astra/blocked.patch"),
                    ],
                    cwd=tmp,
                    check=True,
                )
            subprocess.run(
                [
                    os.environ.get("CXX", "g++"),
                    "-std=c++17",
                    "-fPIC",
                    "-shared",
                    "-O3",
                    "-Wall",
                    "-Wextra",
                    "-ffp-contract=off",
                    "push.cpp",
                    _chipmunk.__file__,
                    "-o",
                    "push.so",
                ],
                cwd=tmp,
                check=True,
            )
            for file in ("policy.py", "push.so"):
                (tmp / file).replace(out / file)
            print("Built", version)


if __name__ == "__main__":
    main()
