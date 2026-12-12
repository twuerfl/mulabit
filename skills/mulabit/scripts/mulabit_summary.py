#!/usr/bin/env python3
"""Summarise (or compare) MULABIT JSON results.

Usage:
  mulabit_summary.py RESULT.json                 # result document of `mulabit run --format json`
  mulabit_summary.py DECK.dat|DECK.json          # deck: runs mulabit first (JSON input = "format": "mulabit-input")
  mulabit_summary.py A B                         # compare two results/decks (B - A)
  options: --config F.toml  --mulabit PATH  --stations  --cases  --json  --strict

The executable is taken from --mulabit, $MULABIT, `mulabit` on PATH, or
target/release/mulabit(.exe) in a parent directory of this script.
--strict: exit code 3 if a result has diagnostics of severity "error"
(the same code `mulabit` itself returns for such a deck).
Standard library only (Python >= 3.8).
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path


def find_executable(explicit):
    for cand in (explicit, os.environ.get("MULABIT"), shutil.which("mulabit")):
        if cand and Path(cand).exists():
            return cand
    for parent in Path(__file__).resolve().parents:
        for name in ("mulabit", "mulabit.exe"):
            p = parent / "target" / "release" / name
            if p.exists():
                return str(p)
    sys.exit("mulabit executable not found: build it (cargo build --release -p mulabit-cli) or pass --mulabit")


def load(path, args):
    """Result document for a result JSON, a JSON input deck or a .dat deck."""
    if path.lower().endswith(".json"):
        with open(path, encoding="utf-8") as fh:
            doc = json.load(fh)
        if "load_basis" in doc:  # already a result document
            return doc
    cmd = [find_executable(args.mulabit), "run", "--format", "json"]
    if args.config:
        cmd += ["--config", args.config]
    proc = subprocess.run(cmd + [path], capture_output=True)
    # 3 = error diagnostics: the document is complete; they are summarised
    if proc.returncode not in (0, 3):
        sys.exit(f"mulabit failed (exit {proc.returncode}) on {path}:\n"
                 + proc.stderr.decode("utf-8", "replace"))
    return json.loads(proc.stdout)


def summarise(doc):
    p = doc["input"]["parameters"]
    st = doc["strength"]
    kind = st["margin_kind"]
    diags = doc["diagnostics"]
    s = {
        "file": doc["input"]["file"],
        "air_density_kg_per_m3": p["air_density_kg_per_m3"],
        "safety_factor": st["safety_factor"],
        "margin_kind": kind,
        "diagnostics": {sev: sum(d["severity"] == sev for d in diags) for sev in ("error", "warning", "info")},
        "diagnostic_lines": [f'{d["severity"]} line {d["line"]}: {d["message"]}' for d in diags if d["severity"] != "info"],
        "load_case_count": len(doc["load_cases"]),
        "fuselage_load_cards": len(doc["fuselage"]["load_cases"]) if doc["fuselage"] else 0,
    }
    # root (first station) of every wing load case
    cases = []
    for c in doc["load_cases"]:
        r = c["stations"][0] if c["stations"] else None
        cases.append({
            "number": c["number"], "kind": c["kind"], "title": c["title"].strip(),
            "load_factor": c["load_factor"], "speed_kmh": c["speed_kmh"], "mass_kg": c["mass_kg"],
            "root_y_m": r and r["y_m"],
            "root_shear_force_n": r and r["shear_force_n"],
            "root_bending_moment_n_m": r and r["bending_moment_n_m"],
            "root_torsion_moment_n_m": r and r["torsion_moment_n_m"],
        })
    s["load_cases"] = cases
    if cases:
        for key in ("root_shear_force_n", "root_bending_moment_n_m", "root_torsion_moment_n_m"):
            best = max(cases, key=lambda c: abs(c[key] or 0.0))
            s["max_abs_" + key] = {"value": best[key], "load_case": best["number"]}
    fus = doc["fuselage"]
    if fus and fus["section_loads"]["stations"]:
        s["fuselage_section_loads"] = fus["section_loads"]["stations"]
    g = st["governing"]
    s["governing"] = g and {
        "axis": g["axis"], "position_m": g["position_m"], "utilization_J": g["utilization"],
        "load_case": g["governing_load_case"], kind: g[kind], "sufficient": g["sufficient"],
        "card_line": g["card_line"]}
    s["stations_not_computed"] = st["stations_not_computed"]
    s["segments_without_allowables"] = st["segments_without_allowables"]
    s["strength_stations"] = [
        {"axis": x["axis"], "position_m": x["position_m"], "J": x["utilization"],
         "load_case": x["governing_load_case"], kind: x[kind]} for x in st["stations"]]
    s["structure_mass_kg"] = [m["total_mass_kg"] for m in doc["summaries"]]
    tips = []
    for d in doc["deflections"]:
        for lc in d["load_cases"]:
            if lc["stations"]:
                t = lc["stations"][-1]
                tips.append({"load_case": lc["load_case"], "y_m": t["y_m"],
                             "deflection_cm": t["deflection_cm"], "twist_deg": t["twist_deg"]})
    if tips:
        s["max_tip_deflection"] = max(tips, key=lambda t: abs(t["deflection_cm"]))
        s["max_tip_twist"] = max(tips, key=lambda t: abs(t["twist_deg"]))
    return s


def fmt(v, w=12):
    if v is None:
        return f"{'-':>{w}}"
    if isinstance(v, float):
        return f"{v:>{w}.1f}" if 100 <= abs(v) < 1e8 else f"{v:>{w}.4g}"
    return f"{v!s:>{w}}"


def print_summary(s, args):
    k = s["margin_kind"]
    print(f"file {s['file']}  rho={s['air_density_kg_per_m3']:.5g} kg/m3  j={s['safety_factor']}  margin={k}")
    print(f"diagnostics {s['diagnostics']}")
    for line in s["diagnostic_lines"][:20]:
        print("  " + line)
    print(f"load cases {s['load_case_count']}" + (f", fuselage load cards (RULA) {s['fuselage_load_cards']}" if s["fuselage_load_cards"] else ""))
    for key in ("root_shear_force_n", "root_bending_moment_n_m", "root_torsion_moment_n_m"):
        m = s.get("max_abs_" + key)
        if m:
            print(f"  max |{key}| = {m['value']:.1f} (load case {m['load_case']})")
    if args.cases:
        print(f"  {'LC':>3} {'kind':<13} {'title':<28}{'n':>8}{'V km/h':>8}{'m kg':>8}{'Q0 N':>10}{'MB0 N m':>10}{'MD0 N m':>10}")
        for c in s["load_cases"]:
            print(f"  {c['number']:>3} {c['kind']:<13} {c['title'][:27]:<28}{c['load_factor']:>8.3f}"
                  f"{c['speed_kmh'] or 0:>8.1f}{c['mass_kg']:>8.1f}{c['root_shear_force_n'] or 0:>10.0f}"
                  f"{c['root_bending_moment_n_m'] or 0:>10.0f}{c['root_torsion_moment_n_m'] or 0:>10.0f}")
    g = s["governing"]
    if g:
        print(f"governing {k.upper()} = {g[k]:.4f} (J = {g['utilization_J']:.4f}) at {g['axis']} "
              f"{g['position_m']:.3f} m, load case {g['load_case']}, card line {g['card_line']}, sufficient={g['sufficient']}")
    else:
        print("governing: none (no computed, loaded section)")
    print(f"stations_not_computed {s['stations_not_computed']}  segments_without_allowables {s['segments_without_allowables']}")
    if s["structure_mass_kg"]:
        print("structure mass (summaries) kg: " + ", ".join(f"{m:.3f}" for m in s["structure_mass_kg"]))
    if "max_tip_deflection" in s:
        t = s["max_tip_deflection"]
        print(f"max tip deflection {t['deflection_cm']:.2f} cm (LC {t['load_case']}), "
              f"max tip twist {s['max_tip_twist']['twist_deg']:.2f} deg (LC {s['max_tip_twist']['load_case']})")
    if args.stations:
        print(f"  {'axis':<9}{'pos m':>8}{'J':>8}{'LC':>5}{k.upper():>9}")
        for x in s["strength_stations"]:
            print(f"  {x['axis']:<9}{x['position_m']:>8.3f}{x['J']:>8.3f}{x['load_case']:>5}{fmt(x[k], 9)}")


def compare(a, b, args):
    k = a["margin_kind"]
    rows = []
    for key in ("root_shear_force_n", "root_bending_moment_n_m", "root_torsion_moment_n_m"):
        ma, mb = a.get("max_abs_" + key), b.get("max_abs_" + key)
        if ma and mb:
            rows.append((f"max |{key}| (LC {ma['load_case']} -> {mb['load_case']})", ma["value"], mb["value"]))
    ga, gb = a["governing"], b["governing"]
    if ga and gb:
        rows.append((f"governing {k.upper()} (LC {ga['load_case']} -> {gb['load_case']})", ga[k], gb[k]))
        rows.append(("governing J", ga["utilization_J"], gb["utilization_J"]))
    for i, (ma, mb) in enumerate(zip(a["structure_mass_kg"], b["structure_mass_kg"])):
        rows.append((f"structure mass {i + 1} kg", ma, mb))
    if "max_tip_deflection" in a and "max_tip_deflection" in b:
        rows.append(("max tip deflection cm", a["max_tip_deflection"]["deflection_cm"], b["max_tip_deflection"]["deflection_cm"]))
    print(f"A = {a['file']}\nB = {b['file']}")
    print(f"diagnostics A {a['diagnostics']}  B {b['diagnostics']}")
    print(f"{'quantity':<52}{'A':>12}{'B':>12}{'B-A':>12}{'%':>8}")
    for name, va, vb in rows:
        pct = (vb - va) / va * 100 if va else None
        print(f"{name:<52}{fmt(va)}{fmt(vb)}{fmt(vb - va)}{fmt(pct, 8) if pct is None else f'{pct:>8.2f}'}")
    if args.cases:
        print(f"root MB per load case (A -> B):")
        for ca, cb in zip(a["load_cases"], b["load_cases"]):
            va, vb = ca["root_bending_moment_n_m"] or 0.0, cb["root_bending_moment_n_m"] or 0.0
            print(f"  LC {ca['number']:>3} {ca['title'][:26]:<27}{va:>10.1f}{vb:>10.1f}"
                  f"{(vb - va) / va * 100 if va else 0:>8.2f} %")
    if args.stations:
        print(f"{k.upper()} per station (A -> B):")
        for xa, xb in zip(a["strength_stations"], b["strength_stations"]):
            print(f"  {xa['axis']:<9}{xa['position_m']:>8.3f}{fmt(xa[k], 9)}{fmt(xb[k], 9)}  LC {xa['load_case']} -> {xb['load_case']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", help="one or two result documents or decks")
    ap.add_argument("--config", help="TOML configuration for decks that are run")
    ap.add_argument("--mulabit", help="path of the mulabit executable")
    ap.add_argument("--stations", action="store_true", help="print the margin per strength station")
    ap.add_argument("--cases", action="store_true", help="print root loads per load case")
    ap.add_argument("--json", action="store_true", help="print the summary (or both summaries) as JSON")
    ap.add_argument("--strict", action="store_true", help="exit 3 if a result has error diagnostics")
    args = ap.parse_args()
    if len(args.files) > 2:
        ap.error("at most two files")
    sums = [summarise(load(f, args)) for f in args.files]
    if args.json:
        print(json.dumps(sums[0] if len(sums) == 1 else {"a": sums[0], "b": sums[1]}, indent=1))
    elif len(sums) == 1:
        print_summary(sums[0], args)
    else:
        compare(sums[0], sums[1], args)
    if args.strict and any(s["diagnostics"]["error"] for s in sums):
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
