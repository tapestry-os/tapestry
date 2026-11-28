#!/usr/bin/env python3
"""
choreoc — Tapestry Choreo script compiler: <name>.choreo.toml → C header.

Turns a declarative Choreo script (TOML, see sdk/python/tapestry/
script_toml.py for the schema) into a committed C header containing the
choreo_step_t array an embedded target submits via choreo_submit_script().

Standard library only (Python >= 3.11 for tomllib) — no venv, nothing to
install.  The generated header is committed next to the consuming source
(same pattern as examples/lighthouse-test/lighthouse_cal.h), so firmware builds and CI
never need Python.

Naming convention: a script file is named <name>.choreo.toml, where
<name> matches its own "choreo = " key (e.g. change-partners.choreo.toml
for choreo = "change-partners") — see sdk/CHOREO_API.md.

Usage:
    python3 sdk/tools/choreoc.py <name.choreo.toml> [-o <out.h>]
    python3 sdk/tools/choreoc.py --check [<name.choreo.toml> [-o <out.h>]]

With no -o, the header is written next to the script as
src/choreo_script.h if src/ exists, else choreo_script.h alongside it.

--check writes nothing and exits 1 if a committed header does not match
what its script would generate today.  With no script argument it checks
EVERY generated header in the repository, recovering each one's source
from the regenerate command line embedded in its own banner.  Discovery
rather than a hardcoded list is deliberate: a script compiled into two
consumers drifted once already (examples/webots-formation's copy sat a
release behind examples/cf21bl-formation's), and a list that has to be
edited by hand when a consumer is added would have missed it the same way.

The Python SDK reads the SAME file directly — no generation step:
    from tapestry.script_toml import load_steps
    choreo.submit_script(load_steps("change-partners.choreo.toml"))
"""

import argparse
import re
import sys
from pathlib import Path

# choreoc.py lives at <workspace>/tapestry/sdk/tools/.  Generated banners
# spell paths relative to the WORKSPACE root (west's checkout root, the
# directory holding tapestry/), while discovery scans the repository.
WORKSPACE_ROOT = Path(__file__).resolve().parent.parent.parent.parent
REPO_ROOT      = Path(__file__).resolve().parent.parent.parent

# "python3 tapestry/sdk/tools/choreoc.py <script> -o <header>"
REGEN_RE = re.compile(r"choreoc\.py\s+(\S+)\s+-o\s+(\S+)")

# Import the tapestry package from the sibling sdk/python directory without
# requiring installation.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from tapestry.script_toml import (ChoreoScript, NormalizedStep,
                                  NormalizedTrack, ScriptError, parse_file)

GOAL_ENUM = {
    "hold":     "CHOREO_GOAL_HOLD",
    "exchange": "CHOREO_GOAL_EXCHANGE",
    "form":     "CHOREO_GOAL_FORM",
    "move":     "CHOREO_GOAL_MOVE",
    "converge": "CHOREO_GOAL_CONVERGE",
    "disperse": "CHOREO_GOAL_DISPERSE",
}

SHAPE_ENUM = {
    "circle": "TAPESTRY_BSE_SHAPE_CIRCLE",
    "line":   "TAPESTRY_BSE_SHAPE_LINE",
    "grid":   "TAPESTRY_BSE_SHAPE_GRID",
    "tiles":  "TAPESTRY_BSE_SHAPE_TILES",
}

FRAME_ENUM = {
    "absolute":   "TAPESTRY_BSE_FRAME_ABSOLUTE",
    "collective": "TAPESTRY_BSE_FRAME_COLLECTIVE",
    "element":    "TAPESTRY_BSE_FRAME_ELEMENT",
}

ANCHOR_ENUM = {
    "leader":        "TAPESTRY_BSE_ANCHOR_LEADER",
    "id":            "TAPESTRY_BSE_ANCHOR_ID",
    "self":          "TAPESTRY_BSE_ANCHOR_SELF",
    "lowest-energy": "TAPESTRY_BSE_ANCHOR_LOWEST_ENERGY",
    "landmark":      "TAPESTRY_BSE_ANCHOR_LANDMARK",
}

# csm.h FACT_TYPE_* by value; an application type (0x80..0xFF) is emitted
# as a literal.
FACT_TYPE_ENUM = {
    1: "FACT_TYPE_TARGET",
    2: "FACT_TYPE_ZONE",
    3: "FACT_TYPE_HAZARD",
    4: "FACT_TYPE_WAYPOINT",
}


def fact_type_expr(t: int) -> str:
    return FACT_TYPE_ENUM.get(t, f"0x{t:02X}u")

MOTION_ENUM = {
    "static": "TAPESTRY_BSE_MOTION_STATIC",
    "spin":   "TAPESTRY_BSE_MOTION_SPIN",
    "patrol": "TAPESTRY_BSE_MOTION_PATROL",
}

PATROL_ENUM = {
    "ccw":    "TAPESTRY_BSE_PATROL_CCW",
    "cw":     "TAPESTRY_BSE_PATROL_CW",
    "random": "TAPESTRY_BSE_PATROL_RANDOM",
}

EVENT_ENUM = {
    "achieved":       "CHOREO_EVENT_ACHIEVED",
    "element_joined": "CHOREO_EVENT_ELEMENT_JOINED",
    "element_lost":   "CHOREO_EVENT_ELEMENT_LOST",
    "count_gte":      "CHOREO_EVENT_COUNT_GTE",
    "count_eq":       "CHOREO_EVENT_COUNT_EQ",
    "anchor_lost":    "CHOREO_EVENT_ANCHOR_LOST",
    "quorum_lost":    "CHOREO_EVENT_QUORUM_LOST",
    "discovery":          "CHOREO_EVENT_DISCOVERY",
    "landmark_added":     "CHOREO_EVENT_LANDMARK_ADDED",
    "landmark_retracted": "CHOREO_EVENT_LANDMARK_RETRACTED",
}

INDICATOR_ENUM = {
    "idle":     "SUBSTRATE_SIGNAL_IDLE",
    "active":   "SUBSTRATE_SIGNAL_ACTIVE",
    "degraded": "SUBSTRATE_SIGNAL_DEGRADED",
    "failed":   "SUBSTRATE_SIGNAL_FAILED",
}

DEPARTURE_POLICY_ENUM = {
    "continue":      "CHOREO_DEPARTURE_CONTINUE",
    "hold":          "CHOREO_DEPARTURE_HOLD",
    "land_in_place": "CHOREO_DEPARTURE_LAND_IN_PLACE",
    "recall":        "CHOREO_DEPARTURE_RECALL",
}

# Bit position within choreo_departure_reasons_t — mirrors csm.h's
# tapestry_departure_reason_t (0-3) plus choreo.h's LOST bit (4, never on
# the wire). Emitted as CHOREO_DEPARTURE_REASON_BIT(ELEMENT_DEPARTED_*) /
# CHOREO_DEPARTURE_REASON_LOST_BIT so the generated header stays
# self-documenting rather than a bare hex literal.
DEPARTURE_REASON_BIT_EXPR = {
    0: "CHOREO_DEPARTURE_REASON_BIT(ELEMENT_DEPARTED_COMPLETE)",
    1: "CHOREO_DEPARTURE_REASON_BIT(ELEMENT_DEPARTED_BACKSTOP)",
    2: "CHOREO_DEPARTURE_REASON_BIT(ELEMENT_DEPARTED_FIXLOSS)",
    3: "CHOREO_DEPARTURE_REASON_BIT(ELEMENT_DEPARTED_GEOFENCE)",
    4: "CHOREO_DEPARTURE_REASON_LOST_BIT",
}


def departure_reasons_expr(mask: int) -> str:
    if mask == 0x1F:
        return "CHOREO_DEPARTURE_REASONS_ALL"
    bits = [expr for bit, expr in DEPARTURE_REASON_BIT_EXPR.items()
           if mask & (1 << bit)]
    return " | ".join(bits) if bits else "0u"

CAP_FLAGS = [
    (0x01, "CHOREO_CAP_LOCOMOTION"),
    (0x02, "CHOREO_CAP_BONDING"),
    (0x04, "CHOREO_CAP_SENSING"),
    (0x08, "CHOREO_CAP_SIGNALING"),
    (0x10, "CHOREO_CAP_ABS_POSITION"),
]


def c_float(v: float) -> str:
    s = f"{v:.6g}"
    if "." not in s and "e" not in s and "inf" not in s and "nan" not in s:
        s += ".0"
    return s + "f"


def caps_expr(mask: int) -> str:
    names = [name for bit, name in CAP_FLAGS if mask & bit]
    return " | ".join(names) if names else "CHOREO_CAP_NONE"


def c_string(s: str) -> str:
    """A TOML telemetry_tag as a C string literal — escape backslash and
    double-quote, the two characters that would otherwise break out of the
    literal (TOML itself already forbids raw control characters in a
    basic string, so there is nothing else to guard against here)."""
    escaped = s.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def _all_steps(script: ChoreoScript):
    tracks = script.tracks or []
    return list(script.steps) + [st for t in tracks for st in t.steps]


def uses_landmarks(script: ChoreoScript) -> bool:
    """True if any step anchors on a landmark or transitions on a
    landmark_* event — the script reads L4 shared facts, so the
    application must publish what its sensor finds as a fact."""
    for st in _all_steps(script):
        if st.anchor_select == "landmark":
            return True
        if any(t.event.startswith("landmark_") for t in (st.on or [])):
            return True
    return False


def uses_discovery(script: ChoreoScript) -> bool:
    """True if the script reacts to a find at all — its own `discovery`
    event, or landmarks.  The application uses this to keep its own
    detection machinery (sensor latch, stop-on-discovery reflex) inert in
    scripts that never look for anything."""
    if uses_landmarks(script):
        return True
    return any(t.event == "discovery"
               for st in _all_steps(script) for t in (st.on or []))


def uses_discovery_define(script: ChoreoScript) -> str:
    """The header line(s) (with trailing newline) or empty — empty keeps
    every pre-existing script's header byte-identical."""
    if not uses_discovery(script):
        return ""
    line = ("#define CHOREO_USES_DISCOVERY           1u   "
            "/* arms the application's find detection */\n")
    if uses_landmarks(script):
        # The find becomes a shared fact (L4, wire v7) the script reads;
        # the finder rejoins the collective afterwards instead of staying
        # put, so the application releases its stop-on-discovery reflex
        # once the script moves on.
        line += ("#define CHOREO_USES_LANDMARKS           1u   "
                 "/* reads finds as shared facts */\n")
    return line


def emit_step(s: NormalizedStep) -> str:
    goal_fields = [f".type = {GOAL_ENUM[s.goal]}"]
    if s.target is not None:
        goal_fields.append(f".target = {{ {c_float(s.target[0])}, "
                           f"{c_float(s.target[1])}, "
                           f"{c_float(s.target[2])} }}")
    if s.radius is not None:
        goal_fields.append(f".radius = {c_float(s.radius)}")
    if s.shape is not None:
        goal_fields.append(f".shape = {SHAPE_ENUM[s.shape]}")
    if s.frame != "absolute":
        goal_fields.append(f".frame = {FRAME_ENUM[s.frame]}")
    if s.anchor_select is not None:
        goal_fields.append(f".anchor = {ANCHOR_ENUM[s.anchor_select]}")
    if s.anchor_id is not None:
        goal_fields.append(f".anchor_id = {s.anchor_id}u")
    if s.landmark_type is not None:
        goal_fields.append(f".landmark_type = {fact_type_expr(s.landmark_type)}")
        goal_fields.append(f".landmark_rank = {s.landmark_rank or 0}u")
    if s.motion != "static":
        goal_fields.append(f".motion = {MOTION_ENUM[s.motion]}")
    if s.spin_rate_radps is not None:
        goal_fields.append(f".spin_rate_radps = {c_float(s.spin_rate_radps)}")
    if s.rotation_rad is not None:
        goal_fields.append(f".rotation_rad = {c_float(s.rotation_rad)}")
    if s.patrol is not None:
        goal_fields.append(f".patrol = {PATROL_ENUM[s.patrol]}")
    if s.patrol_inset is not None:
        goal_fields.append(f".patrol_inset = {c_float(s.patrol_inset)}")
    if s.extent is not None:
        goal_fields.append(f".extent_x = {c_float(s.extent[0])}")
        goal_fields.append(f".extent_y = {c_float(s.extent[1])}")
    if s.required_caps:
        goal_fields.append(f".required_caps = {caps_expr(s.required_caps)}")
    if s.slot_shift is not None:
        goal_fields.append(f".slot_shift = {s.slot_shift}u")
    if s.direct_path:
        goal_fields.append(".direct_path = true")
    if s.achieve_eps is not None:
        goal_fields.append(f".achieve_eps = {c_float(s.achieve_eps)}")
    if s.achieve_hold_ms is not None:
        goal_fields.append(f".achieve_hold_ms = {s.achieve_hold_ms}u")

    lines = ["    { .goal = { " + goal_fields[0] + ","]
    for gf in goal_fields[1:-1]:
        lines.append("                " + gf + ",")
    if len(goal_fields) > 1:
        lines.append("                " + goal_fields[-1] + " },")
    else:
        lines[0] = "    { .goal = { " + goal_fields[0] + " },"

    lines.append(f"      .max_duration_ms = {s.max_duration_ms}u,")
    step_fields = [f".advance_on_achieved = "
                  f"{'true' if s.advance_on_achieved else 'false'}"]
    if s.scope:
        step_fields.append(".scope = CHOREO_SCOPE_ALL")
    if s.on:
        entries = []
        for t in s.on:
            fields = [f".event = {EVENT_ENUM[t.event]}",
                     f".goto_step_idx = {t.goto_step_idx}u"]
            if t.threshold:
                fields.append(f".threshold = {t.threshold}u")
            if t.fact_type:
                fields.append(f".fact_type = {fact_type_expr(t.fact_type)}")
            entries.append("{ " + ", ".join(fields) + " }")
        step_fields.append(f".on = {{ {', '.join(entries)} }}")
        step_fields.append(f".n_transitions = {len(s.on)}u")
    if s.indicator is not None:
        step_fields.append(f".indicator = {INDICATOR_ENUM[s.indicator]}")
    if s.telemetry_tag is not None:
        step_fields.append(f".telemetry_tag = {c_string(s.telemetry_tag)}")
    if s.on_departure is not None:
        step_fields.append(
            f".on_departure = {DEPARTURE_POLICY_ENUM[s.on_departure]}")
        step_fields.append(".on_departure_set = true")
    lines.append("      " + ", ".join(step_fields) + " },")
    return "\n".join(lines)


def emit_track_filter(t: NormalizedTrack) -> str:
    fields = []
    if t.required_caps:
        fields.append(f".required_caps = {caps_expr(t.required_caps)}")
    if t.requires_energy_low:
        fields.append(".requires_energy_low = true")
    return "{ " + ", ".join(fields) + " }" if fields else "{ 0 }"


def _emit_steps_header(script: ChoreoScript, src_name: str, regen_cmd: str) -> str:
    steps = "\n\n".join(emit_step(s) for s in script.steps)
    return f"""\
/*
 * choreo_script.h — GENERATED from {src_name} — DO NOT EDIT.
 *
 * Choreo: "{script.name}"
 * Regenerate after editing the script file:
 *   {regen_cmd}
 *
 * Every step is time-bounded by construction (choreoc requires it): the
 * script cannot stall in flight, and CHOREO_SCRIPT_TOTAL_TIMEOUT_MS is a
 * hard upper bound on script runtime for mission-backstop math.
 */

#ifndef TAPESTRY_CHOREO_SCRIPT_H
#define TAPESTRY_CHOREO_SCRIPT_H

#include <tapestry/choreo.h>

#define CHOREO_NAME                    "{script.name}"
#define CHOREO_SCRIPT_LEN              {len(script.steps)}u
#define CHOREO_SCRIPT_TOTAL_TIMEOUT_MS {script.total_timeout_ms}u
{uses_discovery_define(script)}
/* Element departure policy — call choreo_set_departure_policy() (and,
 * for CHOREO_DEPARTURE_RECALL, choreo_set_departure_recall_point_fn())
 * before choreo_submit_script(). */
#define CHOREO_DEPARTURE_POLICY           {DEPARTURE_POLICY_ENUM[script.departure_policy]}
#define CHOREO_DEPARTURE_REASONS          {departure_reasons_expr(script.departure_reasons_mask)}
#define CHOREO_DEPARTURE_MIN_PARTICIPANTS {script.departure_min_participants}u

static const choreo_step_t k_choreo_script[CHOREO_SCRIPT_LEN] = {{
{steps}
}};

#endif /* TAPESTRY_CHOREO_SCRIPT_H */
"""


def _emit_tracks_header(script: ChoreoScript, src_name: str, regen_cmd: str) -> str:
    tracks = script.tracks
    assert tracks is not None

    step_arrays = []
    track_entries = []
    for i, t in enumerate(tracks):
        arr_name = f"k_choreo_track{i}_steps"
        steps = "\n\n".join(emit_step(s) for s in t.steps)
        step_arrays.append(
            f"static const choreo_step_t {arr_name}[{len(t.steps)}] = {{\n"
            f"{steps}\n}};")
        track_entries.append(
            f"    {{ .filter = {emit_track_filter(t)},\n"
            f"      .steps = {arr_name}, .n_steps = {len(t.steps)}u }},")

    step_arrays_text  = "\n\n".join(step_arrays)
    track_table_text  = "\n".join(track_entries)
    # An element runs exactly one track at a time (choreo.h §7), so this is
    # a hard upper bound on ANY single element's runtime, same guarantee
    # CHOREO_SCRIPT_TOTAL_TIMEOUT_MS gives a single-track script.
    total_timeout_ms = max(t.total_timeout_ms for t in tracks)

    return f"""\
/*
 * choreo_script.h — GENERATED from {src_name} — DO NOT EDIT.
 *
 * Choreo: "{script.name}" ({len(tracks)} tracks, §7)
 * Regenerate after editing the script file:
 *   {regen_cmd}
 *
 * Every step is time-bounded by construction (choreoc requires it).  An
 * element runs exactly one track at a time, chosen by the first filter it
 * matches (choreo_submit_tracks()); CHOREO_SCRIPT_TOTAL_TIMEOUT_MS is the
 * worst case across every track — a hard upper bound on any single
 * element's runtime for mission-backstop math.
 */

#ifndef TAPESTRY_CHOREO_SCRIPT_H
#define TAPESTRY_CHOREO_SCRIPT_H

#include <tapestry/choreo.h>

#define CHOREO_NAME                    "{script.name}"
#define CHOREO_N_TRACKS                {len(tracks)}u
#define CHOREO_SCRIPT_TOTAL_TIMEOUT_MS {total_timeout_ms}u
{uses_discovery_define(script)}
/* Element departure policy — call choreo_set_departure_policy() (and,
 * for CHOREO_DEPARTURE_RECALL, choreo_set_departure_recall_point_fn())
 * before choreo_submit_tracks(). */
#define CHOREO_DEPARTURE_POLICY           {DEPARTURE_POLICY_ENUM[script.departure_policy]}
#define CHOREO_DEPARTURE_REASONS          {departure_reasons_expr(script.departure_reasons_mask)}
#define CHOREO_DEPARTURE_MIN_PARTICIPANTS {script.departure_min_participants}u

{step_arrays_text}

static const choreo_track_t k_choreo_tracks[CHOREO_N_TRACKS] = {{
{track_table_text}
}};

#endif /* TAPESTRY_CHOREO_SCRIPT_H */
"""


def emit_header(script: ChoreoScript, src_name: str, regen_cmd: str) -> str:
    if script.tracks is not None:
        return _emit_tracks_header(script, src_name, regen_cmd)
    return _emit_steps_header(script, src_name, regen_cmd)


def default_output(script_path: Path) -> Path:
    """Where the header lands when -o is omitted."""
    src_dir = script_path.parent / "src"
    return (src_dir if src_dir.is_dir() else script_path.parent) \
        / "choreo_script.h"


def render(script_path: Path, out_path: Path) -> tuple[ChoreoScript, str]:
    """Parse a script and render the header text it should produce at
    out_path.  The output embeds out_path (in the regenerate banner), so
    the same script rendered for two consumers differs by that line — which
    is why check compares against a render targeting the SAME path."""
    script = parse_file(script_path)
    try:
        rel_script = script_path.resolve().relative_to(WORKSPACE_ROOT)
        rel_out    = out_path.resolve().relative_to(WORKSPACE_ROOT)
        regen = f"python3 tapestry/sdk/tools/choreoc.py {rel_script} -o {rel_out}"
    except ValueError:
        regen = f"python3 choreoc.py {script_path} -o {out_path}"
    return script, emit_header(script, script_path.name, regen)


def discover_pairs() -> list[tuple[Path, Path]]:
    """Find every committed generated header and recover its source script
    from the regenerate command line in its own banner.  Returns
    (script, header) pairs.  Build trees are skipped — they hold copies."""
    pairs: list[tuple[Path, Path]] = []
    for header in sorted(REPO_ROOT.rglob("choreo_script.h")):
        if "build" in header.parts:
            continue
        m = REGEN_RE.search(header.read_text())
        if m is None:
            print(f"choreoc: {header.relative_to(REPO_ROOT)} — no regenerate "
                  f"command in banner; cannot determine its source script",
                  file=sys.stderr)
            continue
        script = (WORKSPACE_ROOT / m.group(1)).resolve()
        if not script.is_file():
            print(f"choreoc: {header.relative_to(REPO_ROOT)} — banner names "
                  f"{m.group(1)}, which does not exist", file=sys.stderr)
            continue
        pairs.append((script, header))
    return pairs


def check_pair(script_path: Path, out_path: Path) -> bool:
    """True if out_path already matches what script_path generates."""
    rel = out_path.resolve()
    try:
        rel = rel.relative_to(REPO_ROOT)
    except ValueError:
        pass
    try:
        _, expected = render(script_path, out_path)
    except (ScriptError, OSError) as e:
        print(f"choreoc: {e}", file=sys.stderr)
        return False
    if not out_path.is_file():
        print(f"choreoc: {rel} — MISSING (never generated)", file=sys.stderr)
        return False
    if out_path.read_text() != expected:
        print(f"choreoc: {rel} — STALE (regeneration needed)", file=sys.stderr)
        return False
    print(f"choreoc: {rel} — already up to date")
    return True


def main() -> int:
    ap = argparse.ArgumentParser(
        prog="choreoc", description="Compile a Choreo script (TOML) into a "
        "C header of choreo_step_t.")
    ap.add_argument("script", type=Path, nargs="?",
                    help="path to the .toml script (omit with --check to "
                         "check every generated header in the repository)")
    ap.add_argument("-o", "--output", type=Path, default=None,
                    help="output header path (default: src/choreo_script.h "
                         "next to the script if src/ exists, else "
                         "choreo_script.h)")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if a committed header does not match what "
                         "its script generates; write nothing")
    args = ap.parse_args()

    if args.script is None:
        if not args.check:
            ap.error("a script is required unless --check is given")
        pairs = discover_pairs()
        if not pairs:
            print("choreoc: no generated headers found", file=sys.stderr)
            return 1
        return 0 if all([check_pair(s, h) for s, h in pairs]) else 1

    out = args.output if args.output is not None \
        else default_output(args.script)

    if args.check:
        return 0 if check_pair(args.script, out) else 1

    try:
        script, text = render(args.script, out)
    except (ScriptError, OSError) as e:
        print(f"choreoc: {e}", file=sys.stderr)
        return 1

    out.write_text(text)
    for w in script.warnings:
        print(f"choreoc: warning: {w}", file=sys.stderr)
    if script.tracks is not None:
        total_s = max(t.total_timeout_ms for t in script.tracks) / 1000.0
        n_steps = sum(len(t.steps) for t in script.tracks)
        print(f"choreoc: \"{script.name}\" — {len(script.tracks)} track(s), "
              f"{n_steps} step(s) total, worst-case time bound "
              f"{total_s:g} s → {out}")
    else:
        total_s = script.total_timeout_ms / 1000.0
        print(f"choreoc: \"{script.name}\" — {len(script.steps)} step(s), "
              f"total time bound {total_s:g} s → {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
