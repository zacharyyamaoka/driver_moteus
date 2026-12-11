"""The rack's gates with every board's control tick on moteus 1.1.2's own control core (opt in).

    python -m driver_moteus.rack_release_core gate shoulder_pendulum.servo.S3
    python -m driver_moteus.rack_release_core gate wrist_pendulum.servo.S3 --library <a mutated build>
    python -m driver_moteus.rack_release_core controls --out negative-controls.json

``ReleaseCoreRack`` is ``rack_acceptance.RackTwinAcceptance`` with one change: after the rack is built (each board of
record on the shared bus, its record config written, any fault injected), each twin's board is swapped for a
``release_core.ReleaseCoreBoard`` of its own image (CAN 11 r4.11, CAN 15 c1): its own native instance, its own config.
Frames still go MoteusServoPart(backend="real") -> SharedTwinBus -> FirmwareTwinWire -> FirmwareTwin -> board.

What it changes in the evidence: ``evidence.control_core`` (the build manifest: library, shim and every compiled
release file's sha256, the release tree's HEAD and that no tracked file is modified, any mutated overlay) and S1's
reason. S1 stays partial: the control core is release code, the firmware image is not executed
(``release_core.MISSING_FOR_FULL_IMAGE``).

WHY a subclass in its own file (2026-12-10): rack_acceptance.py and the twin's board.py / firmware_twin.py carry peers'
in-flight work; the release core is an opt-in that must not change the default path.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from . import rack_acceptance as ra
from .release_core import CORE, LIBRARY, MISSING_FOR_FULL_IMAGE, manifest, use_release_core

PORT_CORE = "python-port-e158ce7"
# the release files S1's reason names by hash (every compiled file's hash is in evidence.control_core)
KEY_FILES = ("fw/bldc_servo_control.h", "fw/bldc_servo_position.h", "fw/pid.h", "fw/torque_model.h")


class ReleaseCoreRack(ra.RackTwinAcceptance):
    """``RackTwinAcceptance`` on the release control core; ``library`` picks the build (a mutation for a control)."""

    control_core = CORE

    def __init__(self, faults=(), *, library: str | Path = LIBRARY, **kwargs: Any) -> None:
        super().__init__(faults, **kwargs)
        self.library = Path(library)
        self.build = manifest(self.library)

    def rack(self, board=None):
        bus, twins, plants, adapter = super().rack(board)
        images = {b.slot: b.image for b in self._bus_boards(board)}
        for slot, twin in twins.items():
            use_release_core(twin, family=images[slot], library=self.library)
        return bus, twins, plants, adapter

    def core_evidence(self) -> dict:
        built = self.build
        return {"name": CORE, "what": built["what"], "release_commit": built["release_commit"],
                "variant": built["variant"], "source_tree": built["source_tree"], "source_head": built["source_head"],
                "tracked_files_modified": built["tracked_files_modified"], "library": built["library"],
                "shim": built["shim"], "compiler": built["compiler"], "flags": built["flags"],
                "mutated_overlay": built.get("mutated_overlay"),
                "release_files_compiled": built["release_files_compiled"],
                "full_image": {"executed": False, "missing": list(MISSING_FOR_FULL_IMAGE)}}

    def _evidence(self, board, **extra: Any) -> dict:
        out = super()._evidence(board, **extra)
        out["control_core"] = self.core_evidence()
        firmware = ("control tick: moteus 1.1.2 (657b5c5) BldcServoControl compiled on host from the release tree "
                    "(evidence.control_core); the rest of the twin board (CAN register map, conf console, wire "
                    "identity) is driver_moteus's port of e158ce7; the full 1.1.2 image is not executed")
        twin_only = out.get("twin_only") or {}
        if "firmware" in twin_only:
            out["twin_only"] = {**twin_only, "firmware": firmware}
        elif twin_only:
            out["twin_only"] = {slot: {**rows, "firmware": firmware} for slot, rows in twin_only.items()}
        return out

    def _gate_S1(self, board) -> dict:
        answer = super()._gate_S1(board)
        if answer["status"] != "fail":
            answer["evidence"]["reason"] = s1_reason(self.core_evidence(), board)
        return answer


def s1_reason(core: dict, board) -> str:
    files = core["release_files_compiled"]
    hashes = ", ".join(f"{name} {files[name]}" for name in KEY_FILES if name in files)
    mutated = core["mutated_overlay"]
    return (f"control core: genuine 657b5c5 bldc_servo_control compiled on host (sha256s: library "
            f"{core['library']['sha256']}, {hashes}; all {len(files)} compiled release files in "
            f"evidence.control_core)"
            + (f"; MUTATED overlay {sorted(mutated['files'])}, a negative control" if mutated else "")
            + f"; full image: not executed (missing: {'; '.join(core['full_image']['missing'])}). "
            f"CAN id and routing measured on the shared bus"
            f"{', uuid against the record' if board.uuid else ' (no uuid on record: not judged)'}; the firmware of "
            f"record ({board.firmware}, {board.firmware_git}) as an image is NOT shown, so S1 stays partial.")


def controls(*, library: str | Path = LIBRARY) -> dict:
    """``rack_acceptance.controls`` on the release core: every installed gate nominal and under each of its faults."""

    rows = []
    for gate in ra.GATE_IDS:
        nominal = ReleaseCoreRack(library=library).run_gate(gate)
        for fault in ra._variants(gate):
            faulted = ReleaseCoreRack((fault,), library=library).run_gate(gate)
            rows.append({"gate": gate, "nominal": nominal["status"], "fault": ra.FAULTS[ra._fault_kind(fault)],
                         "fault_id": fault, "under_fault": faulted["status"],
                         "control_red": faulted["status"] == "fail",
                         "control_judgeable": (faulted.get("evidence") or {}).get("sign_judged", True),
                         "nominal_answer": nominal, "fault_answer": faulted})
    # the same rule as rack_acceptance.controls: an S3 control on a board whose sign is not independently evidenced
    # must merely never read pass
    ok = all(r["nominal"] != "fail" and (r["control_red"] or (not r["control_judgeable"] and r["under_fault"] != "pass"))
             for r in rows)
    return {"schema": "driver_moteus/rack-twin-controls/1", "deployment": ra.DEPLOYMENT, "scenario": "installed",
            "control_core": CORE, "library": str(library), "ok": ok, "rows": rows}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.rack_release_core", description=__doc__.splitlines()[0])
    parser.add_argument("--library", type=Path, default=LIBRARY, help="the release-core build (default: the release)")
    sub = parser.add_subparsers(dest="verb", required=True)
    warm = sub.add_parser("warmup")
    warm.add_argument("name")
    warm.add_argument("--time-factor", type=float, default=0.1)
    one = sub.add_parser("gate")
    one.add_argument("gate")
    one.add_argument("--fault", action="append", default=[])
    both = sub.add_parser("controls")
    both.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.verb == "warmup":
        print(json.dumps(ReleaseCoreRack(library=args.library).execute_joint_trajectory(args.name, args.time_factor),
                         default=str))
        return 0
    if args.verb == "gate":
        print(json.dumps(ReleaseCoreRack(args.fault, library=args.library).run_gate(args.gate), default=str))
        return 0
    result = controls(library=args.library)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=1, default=str) + "\n")
    for row in result["rows"]:
        print(f"{row['fault_id']:<36} nominal {row['nominal']:<8} under fault {row['under_fault']:<8} ({row['fault']})")
    print("controls ok" if result["ok"] else "CONTROLS NOT OK")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
