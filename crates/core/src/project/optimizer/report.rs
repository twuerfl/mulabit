//! Text listing of an optimization document.

use super::{Governing, OptimizationReport, StopReason};
use std::fmt::Write as _;

fn fmt_opt(value: Option<f64>, decimals: usize) -> String {
    value.map_or("-".into(), |v| format!("{v:.decimals$}"))
}

fn stop_text(stop: StopReason) -> &'static str {
    match stop {
        StopReason::Converged => "converged",
        StopReason::Stalled => "stalled",
        StopReason::IterationLimit => "iteration limit",
        StopReason::EvaluationLimit => "evaluation limit",
        StopReason::NoVariables => "no variables",
    }
}

fn yes_no(value: bool) -> &'static str {
    if value {
        "yes"
    } else {
        "NO"
    }
}

/// Text listing (English headings like the project run listing, German
/// remarks).
pub fn to_listing(report: &OptimizationReport) -> String {
    let mut s = String::new();
    let margin = crate::project::critical::margin_label(&report.margin_kind);
    let _ = writeln!(
        s,
        " MULABIT lay-up optimization: {}  ({})",
        report.project, report.file
    );
    let _ = writeln!(
        s,
        " LIMIT loads; {margin} with j = {}; strength RF = 1/(j J), buckling: sandwich lambda/j, solid lambda",
        report.safety_factor
    );
    let _ = writeln!(
        s,
        " Objective: mass of the lay-up zones (modelled sections)"
    );
    let change = if report.mass_initial_kg > 0.0 {
        100.0 * (report.mass_optimized_kg / report.mass_initial_kg - 1.0)
    } else {
        0.0
    };
    let _ = writeln!(
        s,
        " Mass, whole aircraft (both halves of wing and tail): {:.3} kg -> {:.3} kg ({change:+.1} %)   feasible: initial {}, optimized {}",
        report.mass_initial_kg,
        report.mass_optimized_kg,
        yes_no(report.feasible_initial),
        yes_no(report.feasible)
    );
    let _ = writeln!(s, " Converged: {}", yes_no(report.converged));
    let _ = writeln!(
        s,
        " Evaluations: {}   runtime: {:.1} s",
        report.evaluations, report.runtime_s
    );
    let rules = &report.settings.rules;
    let mut active = Vec::new();
    if rules.symmetric {
        active.push("symmetric".to_string());
    }
    if rules.balanced {
        active.push("balanced".to_string());
    }
    if let Some(m) = rules.max_consecutive_plies {
        active.push(format!("max {m} consecutive plies"));
    }
    if let Some(d) = rules.max_ply_drop {
        active.push(format!("ply drop <= {d}"));
    }
    if let Some(t) = rules.min_thickness_mm {
        active.push(format!("thickness >= {t} mm"));
    }
    let _ = writeln!(
        s,
        " Manufacturing rules: {}",
        if active.is_empty() {
            "none".into()
        } else {
            active.join(", ")
        }
    );
    if !report.settings.inactive_variables.is_empty() {
        let _ = writeln!(
            s,
            " Inactive design variables: {}",
            report.settings.inactive_variables.join(", ")
        );
    }
    let _ = writeln!(s);
    let _ = writeln!(
        s,
        " Components (masses of one part; count: parts in the aircraft):"
    );
    let _ = writeln!(
        s,
        "   {:<24} {:>5} {:>7} {:>4} {:>5} {:>6} {:>7}  {:>10} {:>10} {:>10}  {:<16} {:<16} strength {margin}",
        "component",
        "count",
        "active",
        "vars",
        "iter",
        "evals",
        "time s",
        "mass0 kg",
        "cont. kg",
        "mass kg",
        "continuous",
        "discrete"
    );
    for c in &report.components {
        let _ = writeln!(
            s,
            "   {:<24} {:>5} {:>7} {:>4} {:>5} {:>6} {:>7.1}  {:>10.3} {:>10} {:>10.3}  {:<16} {:<16} {} -> {}",
            c.component,
            c.count,
            format!("{}/{}", c.selection_active, c.selection_total),
            c.variables,
            format!("{}+{}", c.iterations, c.search_iterations),
            c.evaluations,
            c.runtime_s,
            c.mass_initial_kg,
            fmt_opt(c.mass_continuous_kg, 3),
            c.mass_optimized_kg,
            stop_text(c.continuous_stop),
            stop_text(c.discrete_stop),
            fmt_opt(c.strength_margin_initial, 3),
            fmt_opt(c.strength_margin_optimized, 3),
        );
    }
    if !report.excluded_checks.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(
            s,
            " Checks left out of the optimization (smallest {margin}, no constraint):"
        );
        for e in &report.excluded_checks {
            let _ = writeln!(
                s,
                "   {:<18} {:<24} {} -> {}  {}{}",
                e.check.name(),
                match &e.zone {
                    Some(zone) => format!("{}/{zone}", e.component),
                    None => e.component.clone(),
                },
                fmt_opt(e.margin_initial, 3),
                fmt_opt(e.margin_optimized, 3),
                e.load_case.as_deref().unwrap_or(""),
                if e.sufficient {
                    ""
                } else {
                    "  ** NOT SUFFICIENT **"
                }
            );
        }
    }
    let _ = writeln!(s);
    let _ = writeln!(s, " Zones:");
    for z in &report.zones {
        let _ =
            writeln!(
            s,
            "   {}/{}  ({})  mass {:.3} -> {:.3} kg, thickness {:.2} -> {:.2} mm, governing: {}{}",
            z.component,
            z.zone,
            if z.optimized { "optimized" } else { "fixed" },
            z.mass_initial_kg,
            z.mass_optimized_kg,
            z.thickness_initial_mm,
            z.thickness_optimized_mm,
            z.governing.label(),
            if z.feasible { "" } else { "  ** NOT FEASIBLE **" }
        );
        let _ = writeln!(s, "     before: {}  [{}]", z.layup_initial, z.stack_initial);
        let _ = writeln!(
            s,
            "     after:  {}  [{}]",
            z.layup_optimized, z.stack_optimized
        );
        let _ = writeln!(
            s,
            "     strength {margin} {} -> {}{}   buckling {margin} {} -> {}{}",
            fmt_opt(z.strength_margin_initial, 3),
            fmt_opt(z.strength_margin_optimized, 3),
            z.strength_load_case
                .as_ref()
                .map_or(String::new(), |c| format!(
                    " ({c}, {} m)",
                    fmt_opt(z.strength_station_m, 3)
                )),
            fmt_opt(z.buckling_margin_initial, 3),
            fmt_opt(z.buckling_margin_optimized, 3),
            z.buckling_load_case
                .as_ref()
                .map_or(String::new(), |c| format!(
                    " ({c}, {} m)",
                    fmt_opt(z.buckling_station_m, 3)
                )),
        );
        if z.governing != Governing::Fixed {
            for detail in &z.governing_detail {
                let _ = writeln!(s, "       {detail}");
            }
        }
        for note in &z.notes {
            let _ = writeln!(s, "     Hinweis: {note}");
        }
    }
    if !report.stiffness_targets.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(s, " Stiffness targets (ratio >= 1 fulfilled):");
        for t in &report.stiffness_targets {
            let _ = writeln!(
                s,
                "   {:<24} {:<16} {} -> {}",
                t.name,
                t.component,
                fmt_opt(t.ratio_initial, 3),
                fmt_opt(t.ratio_optimized, 3)
            );
        }
    }
    if !report.frequency_limits.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(s, " Frequency limits (stick model, value >= limit):");
        for f in &report.frequency_limits {
            let _ = writeln!(
                s,
                "   {:<28} limit {:>8.3}   {} -> {}",
                f.name,
                f.limit,
                fmt_opt(f.value_initial, 3),
                fmt_opt(f.value_optimized, 3)
            );
        }
    }
    if !report.webs.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(
            s,
            " Web positions [% chord] (upper end; lower end and attached boundaries move along):"
        );
        for w in &report.webs {
            let _ = writeln!(
                s,
                "   {:<18} web {} ({}, {})   {:.1} -> {:.1}   range {:.1} .. {:.1}",
                w.component,
                w.number,
                if w.main_spar {
                    "main spar"
                } else {
                    "auxiliary"
                },
                w.zone.as_deref().unwrap_or("-"),
                w.position_initial_pct,
                w.position_optimized_pct,
                w.lower_pct,
                w.upper_pct
            );
            for detail in &w.governing_detail {
                let _ = writeln!(s, "       {detail}");
            }
            for note in &w.notes {
                let _ = writeln!(s, "     Hinweis: {note}");
            }
        }
    }
    if !report.tapers.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(
            s,
            " Tapered ply groups (plies per station; drops end at the station):"
        );
        for t in &report.tapers {
            let _ = writeln!(
                s,
                "   {}/{}  LIVT {}  {} ({} mm per ply)",
                t.component, t.zone, t.distribution, t.ply, t.ply_thickness_mm
            );
            let stations: Vec<String> = t.stations_m.iter().map(|y| format!("{y:6.3}")).collect();
            let before: Vec<String> = t.plies_initial.iter().map(|n| format!("{n:6.1}")).collect();
            let after: Vec<String> = t.plies_optimized.iter().map(|n| format!("{n:6}")).collect();
            let _ = writeln!(s, "     y [m]   {}", stations.join(""));
            let _ = writeln!(s, "     before  {}", before.join(""));
            let _ = writeln!(s, "     after   {}", after.join(""));
            for detail in &t.governing_detail {
                let _ = writeln!(s, "       {detail}");
            }
        }
    }
    let added: Vec<String> = report
        .components
        .iter()
        .flat_map(|c| {
            c.added_groups
                .iter()
                .map(move |g| format!("{}/{g}", c.component))
        })
        .collect();
    if !added.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(s, " Added ply groups (sensitivity screening):");
        for g in added {
            let _ = writeln!(s, "   {g}");
        }
    }
    if !report.added_cores.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(s, " Solid zones with a new core (core_allowed_zones):");
        for c in &report.added_cores {
            let _ = writeln!(
                s,
                "   {}/{}: {} {} mm",
                c.component, c.zone, c.core, c.thickness_mm
            );
        }
    }
    if !report.stacks.is_empty() {
        let _ = writeln!(s);
        let _ = writeln!(s, " Proposed stacks (written by --apply):");
        for stack in &report.stacks {
            let _ = writeln!(s, "   {:<28} {}", stack.name, super::layup_text(stack));
        }
    }
    if !report.notes.is_empty() {
        let _ = writeln!(s);
        for note in &report.notes {
            let _ = writeln!(s, " Hinweis: {note}");
        }
    }
    s
}
