"""Can J2 home more repeatably than its archive stop spread allows? A study over the S4 receipt and the real homed history,
never an edit of the homing recipe (that is the M2 session's, bam_dev_pkgs fb-a2/deck-aware-home).

    python3 tools/pilot_m2_controls/j2_repeat_study.py [receipt.json]     # one JSON line: per candidate sigma and why

What the twin's 5 same-start homes show: each joint's homing zero is minus its stop's hidden shift plus a touch residual
(``zero + shift``). If the residual is tiny, the zero's spread IS the stop's, so
  (a) averaging several touches per home and (b) a slower final approach act only on the residual: their best case is the
      shift's own spread (they touch the same moved stop every time);
  (c) a reference independent of the stop (the board's absolute sub-turn encoder reading of record, the stop only picking
      the rotor turn; or the C1 crank-travel witness) removes the stop's shift, and leaves the reference's own noise,
      which nothing sources: unmodelled, never a pass on sigma ~ 0.
What the real archive spread physically is (full_arm/homed/homed_*.json, J2 zero mod one rotor turn): 11-14 / 11-14 /
11-19 agree within +-0.38 mrad; after the 11-21 five-bar reassembly, 11-22 sits ~3 mrad from 11-28 / 12-01 / 12-03, which
agree within 1.1 mrad. So the stall-archive span is mostly ONE step between days (a stop or magnet that settled after
reassembly), not touch-to-touch scatter.
"""

from __future__ import annotations

import glob
import json
import math
import statistics
import sys
from pathlib import Path

MRAD_PER_DEG = 1000.0 * math.pi / 180.0
ALLOCATION_J2 = None  # read from the receipt
HOMED = "/archive/datasets/bam_rig/full_arm/homed/homed_*.json"
ROTOR_TURN = 2 * math.pi / 10
WITNESS_SPREAD_DEG = (45.45, 45.65)  # memory homing-from-ready-belt: C1 crank travel on homed starts (0.2 deg wide)


def _homed_j2() -> list:
    seen = {}
    for path in sorted(glob.glob(HOMED)):
        joint = (json.loads(Path(path).read_text()).get("joints") or {}).get("revolute_6") or {}
        if joint.get("zero_board_rad") is not None:
            seen.setdefault(round(joint["zero_board_rad"], 9), (Path(path).name, joint["zero_board_rad"]))
    rows = list(seen.values())
    ref = rows[0][1]
    return [(name, 1000.0 * math.remainder(z - ref, ROTOR_TURN)) for name, z in rows]


def study(receipt_path: str) -> dict:
    receipt = json.loads(Path(receipt_path).read_text())
    allocation = receipt["joints"]["j2"]["allocation_mrad"]
    nominal = [h for h in receipt["homes"] if h["condition"] == "nominal" and h.get("frame_error_deg")]
    zeros = [h["frame_error_deg"]["j2"] * MRAD_PER_DEG for h in nominal]
    shifts = [h["hidden"]["stop_shift_deg"].get("j2", 0.0) * MRAD_PER_DEG for h in nominal]
    residual = [z + s for z, s in zip(zeros, shifts, strict=True)]
    sigma_zero, sigma_shift, sigma_touch = (statistics.stdev(v) for v in (zeros, shifts, residual))
    history = _homed_j2()
    witness_mrad = (WITNESS_SPREAD_DEG[1] - WITNESS_SPREAD_DEG[0]) * MRAD_PER_DEG
    candidates = {
        "baseline (the M2 owner's cold home)": {"sigma_mrad": sigma_zero, "pass": sigma_zero <= allocation},
        "a: average K touches per home": {
            "sigma_mrad_best_case": sigma_shift, "pass": sigma_shift <= allocation,
            "why": f"every touch of one home meets the same moved stop; averaging only shrinks the touch residual "
                   f"({sigma_touch:.4f} mrad), so the best case is the stop's own spread"},
        "b: slower final approach within the cap": {
            "sigma_mrad_best_case": sigma_shift, "pass": sigma_shift <= allocation,
            "why": "a slower approach changes how the stop is met (overshoot, compliance), i.e. the same residual; the "
                   "stop's shift between homes passes through 1:1"},
        "c1: absolute sub-turn encoder reading of record (stop only picks the rotor turn)": {
            "sigma_mrad": None, "status": "not_run",
            "why": "removes the stop's shift in the twin; what is left is the encoder/magnet's own repeatability, which "
                   "nothing sources (no encoder noise in any board model). The real history cannot split stop from "
                   "magnet: the 11-22 step moves the encoder reading at the stop, and only a third reference says which "
                   "one moved"},
        "c2: C1 crank-travel witness": {
            "sigma_mrad": None, "status": "not_run", "witness_spread_mrad": witness_mrad,
            "why": f"its measured spread on homed starts is {witness_mrad:.1f} mrad (45.45-45.65 deg), 7x the J2 "
                   f"allocation: a gross check, not a zero reference"},
    }
    return {"receipt": receipt_path, "allocation_mrad": allocation,
            "twin": {"sigma_zero_mrad": sigma_zero, "sigma_stop_shift_mrad": sigma_shift, "sigma_touch_residual_mrad": sigma_touch},
            "real_j2_zero_history_mrad_mod_rotor_turn": history, "candidates": candidates,
            "winner": None, "recommendation":
                "none of a / b can get J2 under its allocation against the archive spread; c removes the stop but "
                "needs a third reference to source its own noise and to say whether the 11-22 step was the stop or the "
                "magnet. Measure: five J2 cold homes on the real arm in one week with the overhead camera's J2 angle "
                "beside each, then score c against it"}


if __name__ == "__main__":
    path = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(str(Path.home() / ".local/share/driver_moteus/fivebar-s4/20*.json")))[-1]
    print(json.dumps(study(path), default=str))
