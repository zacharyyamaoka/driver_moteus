"""Build ``librelease_core_657b5c5.so``: moteus 1.1.2's own control core (fw/bldc_servo_control.h and what it includes,
the pinned mjlib) compiled UNMODIFIED from the archived release checkout, behind release_core.cc's C ABI.

    python3 native/build_release_core.py [--source DIR] [--out DIR] [--variant NAME]

Writes ``<out>/<variant>/librelease_core.so`` and ``manifest.json`` beside it: the compile command, the g++ version,
the release commit, and the sha256 of every release / mjlib file the compiler actually read (from ``-MD`` deps), of the
shim and of the library. ``--source`` may point at a mutated copy of the release tree (a negative control); the
manifest says which tree it was and its files' hashes, so a mutated build can never pass for the release.

WHY g++ on the host and not the firmware image: this host has no arm-none-eabi toolchain, no STM32G4 emulator and no
bazel (see release_core.py MISSING_FOR_FULL_IMAGE); the control core is the part of the release that is portable C++
(the release's own fw/test builds it the same way, with g++ and boost).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

RELEASE_SOURCE = Path("/archive/datasets/bam_rig/pendulum_m1_sim/firmware-oracle-657b5c5/source-and-binaries")
RELEASE_COMMIT = "657b5c5d1fdca6ceddd066752c2ba26f3d0b3629"
OUT_ROOT = Path("/archive/datasets/bam_rig/pendulum_m1_sim/release-core-657b5c5")
SHIM = Path(__file__).resolve().parent / "release_core.cc"
MJLIB_SOURCES = ("mjlib/base/assert.cc",)

# Negative controls: a release file with ONE line changed, put in front of the release tree on the include path (the
# release tree itself is never touched). Each builds as its own variant; its manifest lists the overlay's hashes.
MUTATIONS = {
    # the oracle's own mutation (mutation/fw/bldc_servo_control.h: the synthetic-theta branch disabled)
    "oracle-synthetic-theta": {"overlay": RELEASE_SOURCE / "mutation"},
    # the position PID's error sign flipped (fw/pid.h): measured - desired -> desired - measured, positive feedback
    "pid-error-sign": {"file": "fw/pid.h", "old": "state_->error = measured - desired;",
                       "new": "state_->error = desired - measured;"},
}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _git(source: Path, *args: str) -> str:
    done = subprocess.run(["git", "-C", str(source), *args], capture_output=True, text=True)
    return done.stdout.strip() if done.returncode == 0 else f"not a git tree ({done.stderr.strip()[:80]})"


def overlay_for(mutation: str, out_root: Path = OUT_ROOT) -> Path:
    spec = MUTATIONS[mutation]
    if "overlay" in spec:
        return spec["overlay"]
    overlay = out_root / "mutations" / mutation
    target = overlay / spec["file"]
    text = (RELEASE_SOURCE / spec["file"]).read_text()
    if text.count(spec["old"]) != 1:
        raise RuntimeError(f"{mutation}: {spec['old']!r} is not exactly once in {spec['file']}")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text.replace(spec["old"], spec["new"]))
    return overlay


def build(source: Path = RELEASE_SOURCE, out_root: Path = OUT_ROOT, variant: str = "release",
          overlay: Path | None = None) -> dict:
    out = out_root / variant
    out.mkdir(parents=True, exist_ok=True)
    first = [f"-I{overlay}"] if overlay is not None else []
    library = out / "librelease_core.so"
    units = [str(SHIM)] + [str(source / "mjlib_source" / unit) for unit in MJLIB_SOURCES]
    # WHY one object per unit, then link: -MD writes one deps file per unit, which lists every release header read.
    objects = []
    read: set[Path] = set()
    mutated: set[Path] = set()
    for unit in units:
        obj = out / (Path(unit).stem + ".o")
        dep = out / (Path(unit).stem + ".d")
        subprocess.run(["g++", "-std=c++17", "-O2", "-fPIC", "-DNDEBUG", "-Wno-psabi", *first, f"-I{source}",
                        f"-I{source / 'mjlib_source'}", "-MD", "-MF", str(dep), "-c", unit, "-o", str(obj)], check=True)
        objects.append(str(obj))
        text = dep.read_text().replace("\\\n", " ")
        for token in text.split(":", 1)[1].split():
            path = Path(token).resolve()
            if overlay is not None and str(path).startswith(str(Path(overlay).resolve()) + "/"):
                mutated.add(path)
            elif str(path).startswith(str(source.resolve())):
                read.add(path)
    subprocess.run(["g++", "-shared", "-o", str(library), *objects], check=True)
    gxx = subprocess.run(["g++", "--version"], capture_output=True, text=True, check=True).stdout.splitlines()[0]
    manifest = {
        "what": "moteus 1.1.2 control core (BldcServoControl) compiled on host from the release tree, behind "
                "driver_moteus native/release_core.cc",
        "variant": variant,
        "release_commit": RELEASE_COMMIT,
        "source_tree": str(source),
        "is_release_tree": source.resolve() == RELEASE_SOURCE.resolve(),
        "source_head": _git(source, "rev-parse", "HEAD"),
        "tracked_files_modified": _git(source, "status", "--porcelain", "--untracked-files=no").splitlines(),
        "compiler": gxx,
        "flags": "-std=c++17 -O2 -fPIC -DNDEBUG",
        "built_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "shim": {"path": str(SHIM), "sha256": sha256(SHIM)},
        "release_files_compiled": {str(path.relative_to(source.resolve())): sha256(path) for path in sorted(read)},
        "library": {"path": str(library), "sha256": sha256(library)},
        "mutated_overlay": (None if overlay is None else
                            {"dir": str(overlay), "files": {str(p.relative_to(Path(overlay).resolve())): sha256(p)
                                                            for p in sorted(mutated)}}),
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--source", type=Path, default=RELEASE_SOURCE)
    parser.add_argument("--out", type=Path, default=OUT_ROOT)
    parser.add_argument("--variant", default="release")
    parser.add_argument("--mutation", choices=sorted(MUTATIONS), help="build a negative-control variant of that name")
    args = parser.parse_args(argv)
    if args.mutation:
        manifest = build(args.source, args.out, args.mutation, overlay_for(args.mutation, args.out))
    else:
        manifest = build(args.source, args.out, args.variant)
    print(json.dumps({"library": manifest["library"], "files": len(manifest["release_files_compiled"])}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
