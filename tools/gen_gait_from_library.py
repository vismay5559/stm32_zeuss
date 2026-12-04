#!/usr/bin/env python3
"""
Write Appli/App/gait/rl/gait_ref.c/.h from a policy's gait library.

The board builds this table only with NEXUS_GAIT=rl; the default is the
hard-coded gait (tools/gen_gait_hardcoded.py). See tools/gait_emit.py.

    python3 tools/gen_gait_from_library.py --speed 0.30 --run z1_softland_tol05

The library is VENDORED at tools/model/gait_library.npz, for the same reason
the URDF is: this repo is private, the generator then needs nothing external,
and a regeneration here and one in CI read the same bytes.

WHY THIS EXISTS, rather than the workspace's own exporter.

`zeus_control_interface/scripts/export_policy.py` writes these files on the
TRAINING machine, as one step of freezing a run into a bundle. It is the right
place for it and this script is not trying to replace it. But its C template
has SLOTS fixed at five joints a leg including ankle roll, so for the 8-DOF
robot it emits a table this board cannot play - which is exactly why the
z1_softland_tol05 bundle shipped with no gait_ref.c at all, and said so.

Everything the C tables need is in the library npz. Nothing here needs SB3,
MuJoCo or a trained checkpoint, so it runs anywhere. The emitted code is
deliberately identical in shape to what export_policy.py produces, so that
when its SLOTS is fixed for four joints the two agree and this file can go.

ONE DELIBERATE DIFFERENCE. The exporter's header hardcodes

    #define GAIT_COL_ANKLE_ROLL  4

whatever SLOTS contains. With four columns that names an index past the end of
every row, and a define that lies is worse than one that is missing. It is
emitted only when there is a column for it.

Checks, all of them refusing to write rather than warning:

  - the library's joint_order is the firmware's joint order, name for name.
    The tables are indexed by position, so a library that lists its joints
    differently would silently transpose the robot's legs.
  - the requested speed is a library ROW, not between two. A row is a solved
    periodic orbit; an interpolation between two is not a gait.
  - the library is half-stride mirror symmetric to 1e-9, negating the roll
    joints. The board plays ONE leg's columns for both legs, the left half a
    stride behind with roll flipped, so if this did not hold the left leg
    would walk a gait nothing ever trained on. This is the same assertion
    export_policy.py makes, for the same reason.
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gait_emit  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_REL = "Appli/App/gait/rl"
OUT = os.path.join(ROOT, *OUT_REL.split("/"))

# The firmware's joint order, NEXUS_J_* in link_proto.h. Checked against the
# library rather than assumed.
JOINT_ORDER = [f"{s}_{j}" for s in ("left", "right")
               for j in ("hip_pitch", "hip_roll", "knee_pitch", "ankle_pitch")]

SLOTS = gait_emit.SLOTS


def mirror_matrix(names) -> np.ndarray:
    """Left<->right, negating anything that rolls. zeus_model.mirror_matrix."""
    n = len(names)
    S = np.zeros((n, n))
    for i, nm in enumerate(names):
        side, joint = nm.split("_", 1)
        j = names.index(("right_" if side == "left" else "left_") + joint)
        S[i, j] = -1.0 if joint.endswith("roll") else 1.0
    return S


def build(lib_path: str, speed: float, run: str):
    L = np.load(lib_path, allow_pickle=True)
    names = [str(x) for x in L["joint_order"]]

    if names != JOINT_ORDER:
        raise SystemExit(
            "the library's joint order is not the firmware's:\n"
            f"  library  {names}\n  firmware {JOINT_ORDER}\n"
            "The tables are indexed by position, so writing them anyway would "
            "transpose the robot's joints without a word.")

    vel = np.asarray(L["velocities"], dtype=float)
    hits = np.flatnonzero(np.abs(vel - speed) < 1e-9)
    if hits.size != 1:
        raise SystemExit(
            f"{speed} is not a library row. Rows: {np.round(vel, 3).tolist()}\n"
            "A row is a solved periodic orbit; a blend of two is not a gait.")
    row = int(hits[0])

    q = np.asarray(L["q_joints"][row], dtype=float)
    dq = np.asarray(L["dq_joints"][row], dtype=float)
    tau = np.asarray(L["tau_joints"][row], dtype=float)
    T = float(np.asarray(L["T"], dtype=float)[row])

    # The board plays one leg's columns for both legs. If this did not hold,
    # the left leg would get a gait nothing trained on.
    S, half = mirror_matrix(names), q.shape[0] // 2
    for nm, arr in (("q", q), ("dq", dq), ("tau", tau)):
        err = float(np.abs(np.roll(arr, -half, axis=0) @ S.T - arr).max())
        if err >= 1e-9:
            raise SystemExit(
                f"the library is not half-stride mirror symmetric in {nm}: "
                f"worst {err:.3e}, needs < 1e-9. The firmware cannot play one "
                f"leg's columns for both.")

    idx = [names.index("right_" + s) for s in SLOTS]
    tp = 2.0 * np.pi
    h, c = gait_emit.emit(
        generator="tools/gen_gait_from_library.py",
        gait_name=f"rl {run} v{speed:.2f}",
        source=os.path.basename(lib_path),
        source_sha=gait_emit.sha256(lib_path),
        detail=f"row v = {speed:.2f} m/s",
        about=f"""This is the stride policy {run} was TRAINED on. Replacing it with
any other table invalidates the policy, and rl_policy_node refuses to enable
if ref_angle differs from the copy it carries.

Built only with NEXUS_GAIT=rl (Appli/CMakeLists.txt).""",
        T=T, turns=q[:, idx] / tp, vel=dq[:, idx] / tp, tau=tau[:, idx], for_policy=True)
    return h, c, dict(row=row, T=T, n=q.shape[0], speed=speed)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lib", default=os.path.join(ROOT, "tools", "model",
                                                   "gait_library.npz"),
                    help="gait_library.npz (default: the vendored copy)")
    ap.add_argument("--speed", type=float, default=0.30)
    ap.add_argument("--run", default="unknown", help="for the provenance comment")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if the committed files differ, write nothing")
    a = ap.parse_args(argv)

    h, c, info = build(a.lib, a.speed, a.run)
    rc = gait_emit.write_or_check(OUT, OUT_REL, h, c, a.check)
    if a.check:
        if rc == 0:
            print(f"up to date with {a.lib} row v={a.speed}")
        return rc
    print(f"  row {info['row']}, v = {info['speed']:.2f} m/s, "
          f"stride {info['T']:.6f} s, {info['n']} samples, {len(SLOTS)} columns")
    return rc


if __name__ == "__main__":
    sys.exit(main())
