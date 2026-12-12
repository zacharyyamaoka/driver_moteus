"""servo.S4 on the pilot five-bar, measured in the pinned simulation: the M2 owner's deck-safe cold home run as it is
(bam_dev_pkgs 862bd4e32 ``deployment.home()``, a ``cold_home.ColdHome`` planned from the twin camera's pose), repeated from
the SAME start with a hidden draw per repeat. Runs inside the S4 harness environment (``tools/pilot_m2_s4.py`` builds it
from git archives and calls this); prints one JSON line.

    env.sh s4_home.py lever                          # tool-point lever arms (m/rad) at the deployment's READY
    env.sh s4_home.py home <condition> <repeat> '<allocation json>'   # one cold home, its hidden draw, its frame errors

Nothing here changes the homing recipe: it builds ``deployment.home(gravity=sim.twin_gravity())`` and runs it through
``sim.run_recipe`` exactly as tests/test_cold_home_camera.py does. What a repeat varies lives only in the twin (the World,
the plant's stops, the wire), each from a cited source (DRAWS below); anything without a source is left out and said so.
"""

from __future__ import annotations

import json
import math
import statistics
import sys
import time
from dataclasses import replace

import numpy as np

DEG = math.pi / 180.0
START = "sleep"  # sim.cold_world("sleep"): the deployment's deck rest every repeat starts from (the SAME start)
JOINTS = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")

# The hidden draw of one repeat, per source. WHY these and only these (the coordinator's brief, 2026-12-12: "build the
# draw ONLY from existing sources ... anything without a source stays out"):
DRAWS = {
    "camera": "uniform +/-3 deg per joint, independent (cold_home.CAMERA_BOUND_DEG; tests/test_cold_home_camera.py runs "
              "the uniform corners); the claw 0..+3 deg (it rests ON its closed stop: an estimate past it is not one, "
              "the same test's ERRORS)",
    "relatch": "each board's power-up encoder offset, a whole number of rotor turns (-2..+2) x 36 deg at the output "
               "(sim.py module docstring: 'a 10:1 board re-latches by whole rotor turns, 36 deg')",
    "stop_position": "every joint with >= 5 real homes in its current documented epoch (EPOCHS): a normal stop offset per "
                     "repeat at that epoch's sigma (STOP_SIGMA_MRAD, normal assumed; full_arm/homed/homed_*.json)",
}
LEFT_OUT = {
    "encoder_noise": "no source: driver_moteus' firmware twin carries none, robot_controllers' board model quantises only "
                     "(163840 counts/rev, in the plant already) and its plant says 'nothing in this plant is random'",
    "friction": "no fit uncertainty recorded for the five-bar's fitted Coulomb/viscous (bam_pid_tunning rack_truths "
                "TWIN_SEEDED_PLL, bam_ur_wrist_coverage it5: point values only)",
    "stop_compliance": "no source of its spread (the cad2robot hard stops give positions; no measured stiffness scatter)",
    "stop_position_j1": "no repeat home of J1 on record: one top-stop seek (2026-11-14, full_arm/j1home_054105), every "
                        "later J1 zero a deliberate shift (homed/latest_before_j1_zero_shift_*); five real J1 top-stop seeks "
                        "from cold, or J1 stall readings in each rehome, would source it",
    "start_jitter": "the brief's SAME start; no measured rest-to-rest scatter of the deck rest",
}
# The real arm's repeat homes, per joint, scored within ONE mechanical epoch (the roadmap coordinator, 2026-12-12): the homing
# zero of every distinct homing run in the full-arm homed history (HOMED_HISTORY, zero_board_rad), modulo one rotor turn at the
# output (2 pi / 10: a power-up re-latches by whole rotor turns), in mrad relative to the joint's first run. An epoch boundary
# is placed ONLY at a documented event (cited); never where the data merely jumps. The current epoch needs >= 5 homes.
HOMED_HISTORY = "/archive/datasets/bam_rig/full_arm/homed/homed_*.json (zero_board_rad per distinct homing run, mod one rotor turn)"
_FIVEBAR_REBUILD = ("2026-11-22T17:04:48Z", "the five-bar's reassembly (Daily Note - Nov 22 2026: 'reassemble the robot arm'; "
                    "Nov 21: 'every post-reassembly command') and its CAN 12 / 13 board swap, the live boards config-recorded "
                    "2026-11-22T17:04:48Z (bam_dev_pkgs f6e8b9e4d, records/fivebar-bench/deployment.json)")
_WRIST_KEPT = ("no boundary: 'wrists and claw not disassembled 2026-11-21' (homed_*.json sign_status); the claw's 2026-11-19 "
               "CLAW_SEEK_MISMATCH +0.10016 rev after a power cut is a whole rotor turn (bam_dev_pkgs ba6b71e07), removed by the "
               "modulo; no documented wrist or claw rebuild since the first wrist_home_v1 / claw_jog run")
_WRIST_STAMPS = ("2026-11-13T17:24:48Z", "2026-11-13T17:50:48Z", "2026-11-13T18:24:48Z", "2026-11-14T01:17:08Z",
                 "2026-11-19T13:17:16Z", "2026-11-22T17:56:25Z", "2026-11-28T12:42:15Z", "2026-12-01T20:09:05Z",
                 "2026-12-03T17:50:47Z")
EPOCHS = {
    "j1": {"boundary": None, "why": "one J1 top-stop seek on record (2026-11-14, full_arm/j1home_054105); every later J1 zero "
                                    "is a deliberate shift (homed/latest_before_j1_zero_shift_*), not a home",
           "homes": (("2026-11-14T05:58:18Z", 0.0),)},
    "j2": {"boundary": _FIVEBAR_REBUILD, "homes": tuple(zip(
        ("2026-11-14T01:11:04Z", "2026-11-14T05:17:36Z", "2026-11-19T13:12:46Z", "2026-11-22T17:50:16Z", "2026-11-28T12:39:44Z",
         "2026-12-01T20:06:42Z", "2026-12-03T16:36:36Z"), (0.0, 0.38, -0.38, 239.97, 237.10, 236.04, 236.90)))},
    "c1": {"boundary": _FIVEBAR_REBUILD, "homes": tuple(zip(
        ("2026-11-14T01:11:04Z", "2026-11-14T05:17:36Z", "2026-11-22T17:50:16Z", "2026-12-01T20:06:42Z", "2026-12-03T16:36:36Z"),
        (0.0, 0.10, 13.81, 13.52, 13.36)))},
    "w1": {"boundary": None, "why": _WRIST_KEPT,
           "homes": tuple(zip(_WRIST_STAMPS, (0.0, -0.048, -0.010, 0.153, 1.639, 1.467, 1.246, 0.508, -1.908)))},
    "w2": {"boundary": None, "why": _WRIST_KEPT,
           "homes": tuple(zip(_WRIST_STAMPS, (0.0, -2.042, -0.805, -0.920, 1.870, -0.451, -0.623, -0.105, 0.451)))},
    # WHY the 11-13 17:24 home stays in: its W3 seek stopped 144 mrad (8.3 deg) short of the eight later ones (contact, 1 N.m,
    # wrist_home_v1_172448) and no event explains it - a home that lands elsewhere is what S4 must see
    "w3": {"boundary": None, "why": _WRIST_KEPT,
           "homes": tuple(zip(_WRIST_STAMPS, (0.0, -144.415, -143.926, -143.964, -143.878, -143.629, -143.609, -144.022,
                                              -144.932)))},
    # WHY the boundary (documented, 2026-11-16): adhesive pads fitted by hand on both claw fingers - Zach asked for the fingers
    # limp to fit them (bam_dev_pkgs fa8e50ba5, 2026-11-16T16:22Z), the pads entered the claw model with their contact measured
    # at board -0.7840 (8a578369d / bdece1e00); the closed stop the claw homes on is the pads' contact from then on
    "claw": {"boundary": ("2026-11-16T16:22:12Z", "adhesive pads fitted on both claw fingers (Zach, 2026-11-16: fingers limp to "
                                                  "fit them by hand; bam_dev_pkgs fa8e50ba5, 8a578369d / bdece1e00: pad contact "
                                                  "measured at board -0.7840) - the closed stop the claw homes on moved"),
             "why": "the claw's closed stop is its pads' contact since 2026-11-16", "homes": tuple(zip(
        ("2026-11-13T17:22:43Z", "2026-11-13T17:50:48Z", "2026-11-14T01:17:08Z", "2026-11-19T13:17:16Z", "2026-11-22T17:56:25Z",
         "2026-11-28T12:42:15Z", "2026-12-01T20:09:05Z", "2026-12-03T17:50:47Z"),
        (0.0, 2.224, -0.173, 36.854, 37.266, 37.707, 41.015, 39.903)))},
}
MIN_HOMES = 5


def epoch_repeatability(homes, boundary) -> dict:
    """The current epoch's homes (after ``boundary`` = (utc, documented event), or all when None): n, sigma (ddof 1, mrad), or a
    not_run reason under MIN_HOMES."""
    current = [mrad for stamp, mrad in homes if boundary is None or stamp > boundary[0]]
    n = len(current)
    if n < MIN_HOMES:
        since = f"since {boundary[0]} ({boundary[1]})" if boundary else "on record"
        return {"n": n, "sigma_mrad": None, "boundary": boundary,
                "not_run": f"too few homes in the current build: {n} {since}, need {MIN_HOMES}"}
    return {"n": n, "sigma_mrad": statistics.stdev(current), "boundary": boundary, "not_run": None}


REPEATABILITY = {}
for _joint, _spec in EPOCHS.items():
    _fit = epoch_repeatability(_spec["homes"], _spec["boundary"])
    REPEATABILITY[_joint] = {**_fit, "not_run": _fit["not_run"], "source": None if _fit["not_run"] else (
        f"stop / zero: the real arm's {_fit['n']} homes in its current epoch ({_spec.get('why') or 'boundary ' + str(_spec['boundary'])}), "
        f"sigma {_fit['sigma_mrad']:.3f} mrad, normal assumed ({HOMED_HISTORY})")}
STOP_SIGMA_MRAD = {j: r["sigma_mrad"] for j, r in REPEATABILITY.items() if r["sigma_mrad"] is not None}
SOURCED_NOISE = {j: r["source"] for j, r in REPEATABILITY.items()}
# The two must-fail controls, applied on every joint that has an allocation (each joint judged alone):
CONTROLS = {
    "zero_noise": "noise on the homing zero (a loose encoder magnet): every define the recipe sends a joint is off by one "
                  "hidden normal draw per repeat, the 5 draws' sample sigma = 4 x that joint's allocation",
    "stop_breaks_allocation": "the stop moves between homes at a level that breaks the allocation: each joint's true stop "
                              "(the plant's, never the recipe's) shifted by a hidden normal draw per repeat on top of the nominal "
                              "draw, the 5 draws' sample sigma = 2 x allocation; a joint resting on that stop rests on it moved",
}


REPEATS = 5


def _control_column(condition: str, repeat: int, allocation_mrad: dict, times: float) -> dict:
    """A control's hidden offsets (mrad) for one repeat: normal draws over the 5 repeats, rescaled so their sample sigma
    is exactly ``times`` x the joint's allocation. WHY rescaled (2026-12-12, first run): plain draws at 4 x the allocation
    gave W2 a 5-sample sigma of 0.67 mrad (under its 0.853), a control that missed by luck; the control's size must be
    the size it claims."""
    rng = np.random.default_rng([sum(map(ord, condition)), 99])
    table = rng.standard_normal((REPEATS, len(allocation_mrad)))
    table = (table - table.mean(axis=0)) / table.std(axis=0, ddof=1)
    return {j: float(table[repeat, k] * times * a) for k, (j, a) in enumerate(sorted(allocation_mrad.items()))}


def draw(condition: str, repeat: int, allocation_mrad: dict) -> dict:
    """The hidden draw of one repeat (seeded by condition and repeat: reproducible, never seen by the scorer)."""
    rng = np.random.default_rng([sum(map(ord, condition)), repeat, 4])
    camera = {j: float(rng.uniform(-3.0, 3.0)) for j in JOINTS[:-1]}
    camera["claw"] = float(rng.uniform(0.0, 3.0))
    relatch = {j: int(rng.integers(-2, 3)) for j in JOINTS}
    stop = {j: float(rng.normal(0.0, sigma)) / 1000.0 / DEG for j, sigma in sorted(STOP_SIGMA_MRAD.items())}
    zero = {}
    if condition == "zero_noise":
        zero = {j: v / 1000.0 / DEG for j, v in _control_column(condition, repeat, allocation_mrad, 4.0).items()}
    if condition == "stop_breaks_allocation":
        extra = _control_column(condition, repeat, allocation_mrad, 2.0)
        stop = {j: stop.get(j, 0.0) + v / 1000.0 / DEG for j, v in extra.items()}
    return {"camera_deg": camera, "relatch_turns": relatch, "stop_shift_deg": stop, "zero_noise_deg": zero}


def _levers(fivebar, q, step: float) -> dict:
    """||d tool / d q_j|| (m/rad) of the six drives at one drive pose q, central difference, the loop closed."""
    out = {}
    for i, j in enumerate(("j1", "j2", "c1", "w1", "w2", "w3")):
        dq = np.zeros_like(q)
        dq[i] = step
        out[j] = float(np.linalg.norm(fivebar.tool_position(q + dq) - fivebar.tool_position(q - dq)) / (2 * step))
    return out


def pick_poses(grasps_file: str) -> list:
    """The real pick loop's grasp poses as the plant's six drive angles (rad), converted exactly as the deployment's own
    warmup.py does it: FullArm(registry.load("bam_fb_v2")).urdf_q(tree, pan, wrist with w3 += claw_mount_yaw_rad)."""
    from bam_cad_descriptions import registry
    from bam_cad_descriptions.gate1_topdown import FullArm
    from bam_cad_descriptions.homing.bam_fb_v2 import ARM, URDF

    arm = FullArm(registry.load("bam_fb_v2"))
    rows = json.load(open(grasps_file))
    out = []
    for row in rows:
        wrist = list(row["w"])
        wrist[2] += float(row["yaw"] or 0.0)
        joints = arm.urdf_q(row["tree"], row["j1"], tuple(wrist), 0.0)
        out.append([float(joints[URDF[d]]) for d in ARM])
    return out


def lever(grasps_file: str | None = None) -> dict:
    """Tool-site lever arms (m/rad) at the deployment's READY and, given the pick loop's grasps, their worst case over
    those poses; the claw from the articulated model (its hinge's effect on the same tool site)."""
    import mujoco
    from bam_cad_descriptions.homing.bam_fb_v2 import ARM, URDF
    from robot_controllers.bench import fivebar
    import deployment

    ready = deployment.named_pose("ready_to_pick")
    q = np.array([ready.position_of(URDF[j]) for j in ARM], dtype=float)
    at_ready, half_step = _levers(fivebar, q, 1e-5), _levers(fivebar, q, 5e-6)
    model = fivebar.load_model(nominal=True, articulated_claw=True)
    data = mujoco.MjData(model)
    chain = fivebar._Chain(model)
    data.qpos[:] = chain.close(q)
    claw = model.joint(fivebar.CLAW_JOINT)
    site = model.site(fivebar.TOOL_SITE).id
    moved = []
    for sign in (-1, 1):
        data.qpos[claw.qposadr[0]] = 0.3 + sign * 1e-3
        mujoco.mj_kinematics(model, data)
        moved.append(data.site_xpos[site].copy())
    site_body, claw_body = model.site_bodyid[site], model.jnt_bodyid[claw.id]
    downstream, b = False, site_body
    while b > 0:
        downstream |= b == claw_body
        b = model.body_parentid[b]
    out = {"ready_deg": {j: float(v) / DEG for j, v in zip(ARM, q, strict=True)}, "tool_site": fivebar.TOOL_SITE,
           "tool_site_body": model.body(site_body).name, "claw_joint_body": model.body(claw_body).name,
           "tool_site_downstream_of_claw": bool(downstream), "lever_at_ready_m_per_rad": at_ready,
           "lever_at_ready_half_step_m_per_rad": half_step,
           "claw_lever_m_per_rad": float(np.linalg.norm(moved[1] - moved[0]) / 2e-3)}
    if grasps_file:
        poses = pick_poses(grasps_file)
        per_pose = [_levers(fivebar, np.asarray(p), 1e-5) for p in poses]
        worst = {j: max(range(len(poses)), key=lambda k: per_pose[k][j]) for j in at_ready}
        out.update(poses=len(poses), lever_worst_m_per_rad={j: per_pose[k][j] for j, k in worst.items()},
                   lever_worst_half_step_m_per_rad={j: _levers(fivebar, np.asarray(poses[k]), 5e-6)[j] for j, k in worst.items()},
                   worst_pose_deg={j: [float(v) / DEG for v in poses[k]] for j, k in worst.items()},
                   worst_pose_index=worst,
                   lever_p50_m_per_rad={j: float(np.median([r[j] for r in per_pose])) for j in at_ready})
    return out


PICK_JOINTS = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")


def pick_levers(run_dirs: list) -> dict:
    """The real pick loop's commanded poses (every sample of every plan of each run: hover, descend, close, lift, ...) at the
    pick executor's own tool point, the grasp centre between the jaw tips (bam_rack_twin full_arm_pan.fk over the bench's
    calibrated five-bar, bench_real; the same FK the executor plans and judges with). Per joint ||d tcp / d q|| (m/rad),
    central difference; the five-bar motors J2 / C1 through forward_pose (the loop re-closed per step). FK is checked
    against the tool position each plan stored (``tcp``) before any lever is trusted."""
    from bam_fivebar.kinematics import forward_pose, tool_point
    from bam_rack_twin.hardware.fivebar_run import bench_real
    from bam_rack_twin.hardware.full_arm_pan import fk

    bench = bench_real()

    def tcp(q, yaw):
        pan, j2m, c1m, w1, w2, w3, theta = q
        pose = forward_pose(bench, j2m, c1m)
        if pose is None:
            return None
        return fk(pan, tool_point(bench, pose.j2, pose.j3), pose.j2, pose.j3, (w1, w2, w3), theta, yaw)[0]

    import glob
    import hashlib
    from pathlib import Path

    poses, gaps, sources = [], [], {}
    for run in run_dirs:
        info = json.loads((Path(run) / "pick_loop.json").read_text())
        if info.get("mode") != "real" or info.get("plan_only"):
            continue
        yaw = info["claw_yaw"]["deg"]
        for plan in sorted(glob.glob(str(Path(run) / "plans" / "c*.npz"))):
            sources[plan] = hashlib.sha256(Path(plan).read_bytes()).hexdigest()
            a = np.load(plan)
            for i in range(len(a["t"])):
                q = (float(a["j1"][i]), float(a["tree"][i, 0]), float(a["tree"][i, 2]), *map(float, a["w"][i]),
                     float(a["theta_claw"][i]))
                at = tcp(q, yaw)
                if at is None:
                    continue
                gaps.append(1000.0 * float(np.linalg.norm(at - a["tcp"][i])))
                poses.append((q, yaw, plan, i))
    step = 1e-5
    worst = {j: (0.0, None) for j in PICK_JOINTS}
    every = {j: [] for j in PICK_JOINTS}
    for q, yaw, plan, i in poses:
        for k, joint in enumerate(PICK_JOINTS):
            up, down = list(q), list(q)
            up[k] += step
            down[k] -= step
            a, b = tcp(up, yaw), tcp(down, yaw)
            if a is None or b is None:
                continue
            value = float(np.linalg.norm(a - b) / (2 * step))
            every[joint].append(value)
            if value > worst[joint][0]:
                worst[joint] = (value, (plan, i, [float(v) for v in q]))
    return {"tool_point": "the pick executor's grasp centre (bam_rack_twin full_arm_pan.fk, bench_real)",
            "runs": list(run_dirs), "plans_sha256": sources, "poses": len(poses),
            "fk_vs_plan_tcp_mm": {"max": max(gaps), "median": float(np.median(gaps)), "p95": float(np.percentile(gaps, 95))},
            "lever_worst_m_per_rad": {j: v for j, (v, _) in worst.items()},
            "lever_worst_pose": {j: w for j, (_, w) in worst.items()},
            "lever_median_m_per_rad": {j: float(np.median(v)) for j, v in every.items() if v}}


def home(condition: str, repeat: int, allocation_mrad: dict) -> dict:
    """One cold home from START with this repeat's hidden draw; the frame error (reading - truth) of every define."""
    from bam_cad_descriptions.homing.bam_fb_v2 import ARM, STOPS
    import cold_home
    import deployment
    import sim

    hidden = draw(condition, repeat, allocation_mrad)
    world = sim.cold_world(START, articulated_claw=True)
    world = replace(world, camera_error={j: v * DEG for j, v in hidden["camera_deg"].items()},
                    encoder_offset={j: n * 36.0 * DEG for j, n in hidden["relatch_turns"].items()})
    # the plant's true stops move; the recipe's description (bam_cad_descriptions) does not
    shift = {j: hidden["stop_shift_deg"].get(j, 0.0) * DEG for j in STOPS}
    # WHY: a joint that rests on a stop (the claw on its closed one) rests on it where it moved to, the same start otherwise
    start = dict(world.start_q)
    for j, d in shift.items():
        if j in start and d:
            low, high = STOPS[j][-1] + d, STOPS[j][1] + d
            start[j] = min(max(start[j], low + 1e-6), high - 1e-6)
    world = replace(world, start_q=start)
    sim.STOPS = {j: ({s: v + shift[j] for s, v in sides.items()}) for j, sides in STOPS.items()}
    # WHY the model's own range moves too (2026-12-12, first run): ServoPlant._stopped_model intersects a scene stop with
    # the joint's own MJCF range, which sits at the CAD stops, so a stop moved outward was clipped back to the CAD one and
    # only inward moves showed. The hard stop IS that range in the twin: move it with the stop.
    from robot_controllers.bench.plant import ServoPlant

    stopped_model = ServoPlant._stopped_model

    def moved_range(self, model, scene, joint_ids, start_q):
        import copy

        model = copy.deepcopy(model)
        for index, jid in enumerate(joint_ids):
            joint = self.joint_names[index]
            if shift.get(joint) and model.jnt_limited[jid]:
                model.jnt_range[jid] = (model.jnt_range[jid][0] + shift[joint], model.jnt_range[jid][1] + shift[joint])
        return stopped_model(self, model, scene, joint_ids, start_q)

    ServoPlant._stopped_model = moved_range
    zero = {j: v * DEG for j, v in hidden["zero_noise_deg"].items()}

    class Plant(sim.PilotSim):
        def write(self, command, defines=None):
            if defines and zero:
                defines = {j: v + zero.get(j, 0.0) for j, v in defines.items()}
            super().write(command, defines)

    began = time.time()
    plant = Plant(world, articulated_claw=True)
    row = {"condition": condition, "repeat": repeat, "start": START, "hidden": hidden}
    try:
        run = sim.run_recipe(plant, deployment.home(gravity=sim.twin_gravity()))
    except cold_home.Refused as refused:
        return {**row, "refused": str(refused), "wall_s": round(time.time() - began, 1)}
    rows = sim.checks(run, defines=(*ARM, "claw"))
    return {**row, "status": run.result.status if run.result else None,
            "frame_error_deg": run.frame_error_deg, "ready_error_deg": run.ready_error_deg,
            "checks": [{"name": r["name"], "passed": r["passed"], "detail": r["detail"]} for r in rows],
            "end_s": run.end_s, "wall_s": round(time.time() - began, 1)}


if __name__ == "__main__":
    verb, *rest = sys.argv[1:]
    if verb == "lever":
        print(json.dumps(lever(rest[0] if rest else None)))
    elif verb == "pick-levers":
        print(json.dumps(pick_levers(rest)))
    elif verb == "home":
        print(json.dumps(home(rest[0], int(rest[1]), json.loads(rest[2])), default=str))
    else:
        raise SystemExit(f"unknown verb {verb!r}")
