#!/usr/bin/env python3
"""
Write Appli/App/gait/hardcoded/gait_ref.c/.h from the mechanical lead's
hard-coded gait workbook.

    python3 tools/gen_gait_hardcoded.py            # write
    python3 tools/gen_gait_hardcoded.py --check    # CI: exit 1 if stale

The workbook is VENDORED at tools/model/hardcoded_gait.xlsx, for the same
reason the URDF is: a regeneration here and one in CI read the same bytes, and
the header carries its sha256 so a changed workbook makes --check fail until
the table is regenerated from it.

WHAT THE GAIT IS (from the workbook's Instructions sheet; the figures below
are the first workbook's, 2026-12-04 - the header states the current one's). A gait
designed, not learned - joint angles by inverse kinematics on the URDF,
torques by inverse dynamics with the URDF masses - so the robot can be walked
with GAIT HOLD / GAIT WALK (zero residual, no policy). A "controlled fall":
Zeus has no ankle roll and no pose inside the 20 deg tilt stop puts the CoM
over one foot, so each step lifts the swing foot 6.8 mm, tips about the
stance foot's inner edge and puts it down 0.16 s later. Stride 0.539 s,
duty 0.70. 31% of the measured gearbox friction is inside the torque column,
which is why the firmware's own friction feed-forward (g_friction_ff_nm)
must stay zero with this table.

The firmware's only stored gait since 2026-12-10. The RL policy
(lower_ankle_v1) does not play it: it arms into policy mode (NEXUS_CMD_POLICY,
protocol v13), whose reference is the policy's standing pose. The old policy's
stride (NEXUS_GAIT=rl) went with that policy.

ONLY the "Right leg (firmware)" sheet is read: 200 rows of turns, turns/s and
Nm, in the firmware's own column order, output side, URDF signs - the same
units gait_ref.c has always held - plus T from "Parameters". Everything else
in the workbook is formulas over those numbers and is not trusted here (its
cached values are not even stored).

Checks, all of them refusing to write rather than warning:
  - the header row names exactly the twelve columns expected, in order. The
    table is indexed by position; a sheet with roll and pitch swapped would
    otherwise be flashed without a word.
  - 200 rows, numbered 0..199, every value finite.
  - the velocity column is the slope of the position column (centred
    difference over T/200) to within 2% of each joint's peak speed. Catches
    a column in degrees or radians, or a velocity column from another T.
  - the stride closes: row 199 -> row 0 steps less than 0.5 deg on every
    joint. A table that jumps at the seam kicks the robot once a stride.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gait_emit  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "tools", "model", "hardcoded_gait.xlsx")
OUT_REL = "Appli/App/gait/hardcoded"
OUT = os.path.join(ROOT, *OUT_REL.split("/"))

TABLE_SHEET = "Right leg (firmware)"
PARAM_SHEET = "Parameters"
N = 200
KINDS = (("turns", "turns"), ("turns/s", "vel"), ("Nm", "tau"))
SHEET_JOINT = {"hip_roll": "hip_roll", "hip_pitch": "hip_pitch",
               "knee_pitch": "knee", "ankle_pitch": "ankle"}
EXPECTED = [f"{SHEET_JOINT[s]} {unit}" for unit, _ in KINDS for s in gait_emit.SLOTS]

SEAM_MAX_TURNS = 0.5 / 360.0
VEL_TOL_FRAC = 0.02

_NS = {"m": "http://schemas.openxmlformats.org/spreadsheetml/2006/main",
       "r": "http://schemas.openxmlformats.org/officeDocument/2006/relationships",
       "pr": "http://schemas.openxmlformats.org/package/2006/relationships"}


def _col(ref: str) -> str:
    return "".join(ch for ch in ref if ch.isalpha())


def read_sheet(z: zipfile.ZipFile, name: str):
    """[{column letter: text}] per row, shared strings resolved."""
    wb = ET.fromstring(z.read("xl/workbook.xml"))
    rels = {r.get("Id"): r.get("Target")
            for r in ET.fromstring(z.read("xl/_rels/workbook.xml.rels"))
            .findall("pr:Relationship", _NS)}
    target = None
    for s in wb.find("m:sheets", _NS):
        if s.get("name") == name:
            target = rels[s.get(f"{{{_NS['r']}}}id")].lstrip("/")
    if target is None:
        raise SystemExit(f"no sheet named {name!r} in the workbook")
    if not target.startswith("xl/"):
        target = "xl/" + target
    shared = []
    if "xl/sharedStrings.xml" in z.namelist():
        sst = ET.fromstring(z.read("xl/sharedStrings.xml"))
        shared = ["".join(t.text or "" for t in si.iter(f"{{{_NS['m']}}}t"))
                  for si in sst.findall("m:si", _NS)]
    rows = []
    for r in ET.fromstring(z.read(target)).findall(".//m:sheetData/m:row", _NS):
        cells = {}
        for c in r.findall("m:c", _NS):
            v = c.find("m:v", _NS)
            if c.get("t") == "s" and v is not None:
                text = shared[int(v.text)]
            elif c.get("t") == "inlineStr":
                text = "".join(c.itertext())
            else:
                text = v.text if v is not None else None
            if text is not None:
                cells[_col(c.get("r"))] = text
        rows.append(cells)
    return rows


def load(path: str):
    with zipfile.ZipFile(path) as z:
        rows = read_sheet(z, TABLE_SHEET)
        params = {r.get("A"): r.get("B") for r in read_sheet(z, PARAM_SHEET)}

    try:
        T = float(params["T"])
    except (KeyError, TypeError, ValueError):
        raise SystemExit(f"{PARAM_SHEET}: no numeric T (stride period)")
    if not (0.1 < T < 5.0):
        raise SystemExit(f"T = {T} s is not a stride period")

    hdr_i = next((i for i, r in enumerate(rows) if r.get("A") == "row"), None)
    if hdr_i is None:
        raise SystemExit(f"{TABLE_SHEET}: no header row starting 'row'")
    hdr = rows[hdr_i]
    col_of = {text: c for c, text in hdr.items()}
    missing = [e for e in EXPECTED if e not in col_of]
    if missing:
        raise SystemExit(f"{TABLE_SHEET}: missing columns {missing}")
    letters = [col_of[e] for e in EXPECTED]
    if any((len(a), a) >= (len(b), b) for a, b in zip(letters, letters[1:])):
        raise SystemExit(f"{TABLE_SHEET}: the twelve columns are not in the "
                         f"expected order {EXPECTED}")

    data = [r for r in rows[hdr_i + 1:] if r.get("A") is not None]
    if len(data) != N:
        raise SystemExit(f"{TABLE_SHEET}: {len(data)} data rows, need {N}")
    out = {k: [] for _, k in KINDS}
    for i, r in enumerate(data):
        if int(float(r["A"])) != i:
            raise SystemExit(f"{TABLE_SHEET}: row {i} is numbered {r['A']}")
        for unit, k in KINDS:
            vals = []
            for s in gait_emit.SLOTS:
                txt = r.get(col_of[f"{SHEET_JOINT[s]} {unit}"])
                v = float(txt) if txt is not None else math.nan
                if not math.isfinite(v):
                    raise SystemExit(f"row {i} {s} {unit}: {txt!r} is not a number")
                vals.append(v)
            out[k].append(vals)
    return T, out["turns"], out["vel"], out["tau"]


def params(path: str) -> dict:
    """The Parameters sheet as {name: float}, for the header's description.
    Read again rather than threaded through load(): only the comment uses it."""
    with zipfile.ZipFile(path) as z:
        out = {}
        for r in read_sheet(z, PARAM_SHEET):
            try:
                out[r.get("A")] = float(r.get("B"))
            except (TypeError, ValueError):
                pass
        return out


def check(T, turns, vel):
    dt = T / N
    for k, s in enumerate(gait_emit.SLOTS):
        peak = max(abs(r[k]) for r in vel)
        worst = max(abs(vel[i][k] - (turns[(i + 1) % N][k] - turns[i - 1][k]) / (2 * dt))
                    for i in range(N))
        if worst > VEL_TOL_FRAC * peak + 1e-9:
            raise SystemExit(
                f"{s}: velocity differs from the position's slope by {worst:.4f} "
                f"turns/s, peak {peak:.4f} - a column in other units, or from "
                f"another stride period than T = {T}")
        seam = abs(turns[0][k] - turns[N - 1][k])
        if seam > SEAM_MAX_TURNS:
            raise SystemExit(f"{s}: the stride does not close - row {N - 1} -> 0 "
                             f"steps {seam * 360:.2f} deg")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default=SRC, help="the workbook (default: the vendored copy)")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if the committed files differ, write nothing")
    a = ap.parse_args(argv)

    T, turns, vel, tau = load(a.src)
    check(T, turns, vel)
    P = params(a.src)
    missing = [k for k in ("lift", "lean", "fc") if k not in P]
    if missing:
        raise SystemExit(f"{PARAM_SHEET}: no {missing}")

    h, c = gait_emit.emit(
        generator="tools/gen_gait_hardcoded.py",
        # The workbook's sha256 prefix is in the name so the boot banner says
        # WHICH hard-coded gait is flashed - there has been more than one.
        gait_name=f"hardcoded controlled fall {gait_emit.sha256(a.src)[:8]}",
        source=os.path.basename(a.src),
        source_sha=gait_emit.sha256(a.src),
        detail=f"sheet '{TABLE_SHEET}', stride T = {T} s",
        about=f"""The mechanical lead's DESIGNED gait - inverse kinematics and inverse
dynamics on the URDF, no learning - for GAIT HOLD / GAIT WALK with zero
residual. A controlled fall: {P['lift'] * 1000:.1f} mm foot lift, torso lean {math.degrees(P['lean']):+.1f} deg,
phase 0.95 is mid double support (the board's soft-start hold).

The torque column carries {P['fc'] * 100:.0f}% of the measured gearbox friction, so the
firmware's own friction feed-forward (g_friction_ff_nm) must stay zero.

The RL policy does not use it: it arms into policy mode (NEXUS_CMD_POLICY,
protocol v13), whose reference is its own standing pose. This is the
board's only stored gait.""",
        T=T, turns=turns, vel=vel, tau=tau, for_policy=False)

    rc = gait_emit.write_or_check(OUT, OUT_REL, h, c, a.check)
    if a.check:
        if rc == 0:
            print(f"up to date with {os.path.relpath(a.src, ROOT)}")
        return rc
    print(f"  stride {T} s, {N} samples, {len(gait_emit.SLOTS)} columns")
    return rc


if __name__ == "__main__":
    sys.exit(main())
