"""Generate T11 in a fresh local folder. No network or repository writes."""
from inputs import R, HD, M, P, sha
import subprocess, sys


def run():
    if not __debug__:
        raise RuntimeError("Keep geometry assertions enabled")
    for c in M["chunks"]:
        if sha(HD / c["file"]) != c["sha256"]:
            raise ValueError("Geometry integrity failure")
    R.mkdir(parents=True, exist_ok=False)
    (R / "maps").mkdir()
    for args in [
        ("planes",),
        ("project", "apron"),
        ("project", "facade"),
        ("project", "horizontal"),
        ("finish",),
        ("export",),
    ]:
        print(args, flush=True)
        subprocess.run(
            [
                sys.executable,
                "-B",
                str(P(__file__).with_name(args[0] + ".py")),
                *args[1:],
            ],
            check=True,
        )
    print("Atlas SHA-256", sha(R / "maps/atlas.json"))


if __name__ == "__main__":
    run()
