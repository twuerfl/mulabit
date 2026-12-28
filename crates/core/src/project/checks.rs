//! Consistency checks of a project: places where entered data still
//! overlap or must fit together (placement of the components, centre of
//! gravity, masses, load points, units).

use super::build::ballast_mass_kg;
use super::control::supports::Supports;
use super::derive::Derived;
use super::loads::ResolvedLoads;
use super::model::*;
use super::window_row::{asymmetric, post_wall, window_row};
use crate::consts::PERCENT_PER_UNIT;
use crate::input::json::HalfWidthPoint;
use crate::tolerance::ROUNDING_NOISE;
use schemars::JsonSchema;
use serde::Serialize;

/// Relative tolerance of the fuel mass of the generated BALL distribution
/// against the fuel mass of the mass case [-] (1 %). Chosen by the port:
/// the deviation comes from rounding the mass per length to
/// [`super::build::FUEL_MASS_PER_LENGTH_DECIMALS`] and from the ramps at
/// the tank ends ([`super::build::FUEL_RAMP_WIDTH_M`]); it stays well
/// below 1 % for real tanks. Smaller values warn about this unavoidable
/// rounding, larger ones hide a wrongly placed tank.
pub const FUEL_MASS_TOLERANCE: f64 = 0.01;

/// Distance a placed point (tail root height, inner end of a control
/// surface or tank) may lie beyond the fuselage outline before a warning
/// [m]. Chosen by the
/// port: 2 cm absorbs the polygonal fuselage outline and rounded placement
/// values; larger values hide real placement errors, smaller ones warn
/// about drawing tolerances.
pub const OUTLINE_TOLERANCE_M: f64 = 0.02;

/// Litres per cubic metre, for the messages about the tanks.
const LITRES_PER_M3: f64 = 1000.0;

/// Samples along the wing root chord for the largest fuselage half width
/// [-]: 21 points (every 5 % chord) resolve the fuselage outline polygon
/// well enough for an informational value; more only cost time.
const FUSELAGE_WIDTH_SAMPLES: usize = 20;

/// Severity of a project diagnostic.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CheckSeverity {
    Info,
    Warning,
    Error,
}

impl CheckSeverity {
    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            CheckSeverity::Info => "Hinweis",
            CheckSeverity::Warning => "Warnung",
            CheckSeverity::Error => "Fehler",
        }
    }
}

/// A consistency diagnostic.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CheckDiagnostic {
    pub severity: CheckSeverity,
    /// Component concerned ("wing", "horizontal_tail", "vertical_tail",
    /// "fuselage", "mass_cases", "load_cases").
    pub component: String,
    /// Identifier of the check.
    pub check: String,
    pub message: String,
}

struct Collector(Vec<CheckDiagnostic>);

impl Collector {
    fn add(&mut self, severity: CheckSeverity, component: &str, check: &str, message: String) {
        self.0.push(CheckDiagnostic {
            severity,
            component: component.to_string(),
            check: check.to_string(),
            message,
        });
    }
}

/// Is z within the fuselage height at x (with tolerance)? Returns the
/// (bottom, top) z at x.
fn fuselage_z_range(fuselage: &Fuselage, x: f64) -> Option<(f64, f64)> {
    let h = fuselage.height_at(x)?;
    Some((h.axis_z_m - h.lower_m, h.axis_z_m + h.upper_m))
}

/// Largest deviation of an entered half width from the line between two
/// stations with the same cross section that is not reported [m] (1 mm, the
/// card resolution).
const BULGE_TOLERANCE_M: f64 = 1e-3;

/// Entered half widths that make the fuselage wider or narrower between two
/// neighbouring stations with the same cross section.
fn bulge_notes(fuselage: &Fuselage, out: &mut Collector) {
    for pair in fuselage.height.windows(2) {
        let section = |k: usize| {
            let name = pair[k].cross_section.as_deref()?;
            fuselage.cross_section(name)
        };
        let (Some(section), Some(next)) = (section(0), section(1)) else {
            continue;
        };
        if section.name != next.name {
            continue;
        }
        let (start, end) = (pair[0].x_m, pair[1].x_m);
        let width = |x: f64| fuselage.half_width_at(x);
        let (Some(from), Some(to)) = (width(start), width(end)) else {
            continue;
        };
        let deviation = |p: &HalfWidthPoint| {
            let line = from + (to - from) * (p.x_m - start) / (end - start);
            (p.x_m, p.half_width_m - line)
        };
        let points = fuselage.half_width.iter();
        let worst = points
            .filter(|p| p.x_m > start && p.x_m < end)
            .map(deviation)
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
        if let Some((x, difference)) = worst.filter(|w| w.1.abs() > BULGE_TOLERANCE_M) {
            let label = section.label.as_ref().unwrap_or(&section.name);
            out.add(
                CheckSeverity::Info,
                "fuselage",
                "cross_section_between",
                format!(
                    "Zwischen x = {start:.3} und {end:.3} m („{label}“ an beiden Stationen) \
                     weicht die Halbbreite bei x = {x:.3} m um {:+.0} mm ab",
                    difference * 1e3
                ),
            );
        }
    }
}

/// What the sweep does to the lift of each surface (docs/PROJECT.md "Sweep
/// in the lift distribution"), and an entered `sweep_deg`, which is not used.
fn sweep_notes(project: &Project, derived: &Derived, out: &mut Collector) {
    use super::sweep::{fin_model, tail_model, WingSweep};
    use crate::aero::nonplanar::Symmetry;
    let mut surfaces = vec![(
        "wing",
        WingSweep::new(project, derived).map(|w| {
            let effect = w.effect();
            (
                effect.lift_slope_ratio,
                Some(effect.aerodynamic_center_shift_m),
            )
        }),
    )];
    for (key, model) in [
        ("horizontal_tail", tail_model(project, derived)),
        ("vertical_tail", fin_model(project)),
    ] {
        surfaces.push((
            key,
            model.map(|m| (m.slope_ratio(Symmetry::Symmetric), None)),
        ));
    }
    for (key, effect) in surfaces {
        if let Some((ratio, shift)) = effect {
            out.add(
                CheckSeverity::Info,
                key,
                "sweep",
                format!(
                    "Pfeilung in der Auftriebsverteilung (Punktlasten im Bauteil-Deck): \
                     Auftriebsanstieg × {ratio:.3}{}; ohne Kompressibilität, ohne Rumpf",
                    shift.map_or(String::new(), |s| format!(
                        ", Neutralpunkt {:+.0} mm",
                        s * 1e3
                    ))
                ),
            );
        }
    }
    let entered = [
        ("wing", Some(&project.components.wing)),
        (
            "horizontal_tail",
            project.components.horizontal_tail.as_ref(),
        ),
    ];
    for (key, surface) in entered {
        if surface.is_some_and(|s| s.sweep_deg.is_some_and(|d| d != 0.0)) {
            out.add(
                CheckSeverity::Info,
                key,
                "sweep_angle_unused",
                "sweep_deg wird nicht verwendet: die Pfeilung folgt aus dem Grundriss".into(),
            );
        }
    }
}

/// Speed checks against the stall speeds of the V-n envelopes
/// (regulation source): VA >= VS sqrt(n_max) (CS 23.335(c)(1)),
/// VF >= max(1.4 VS, 1.8 VSF) at the design weight (CS 23.345(b)) and VB
/// (if given) not below its minimum (CS 23.335(d)).
fn stall_checks(loads: &ResolvedLoads, out: &mut Collector) {
    use super::regulation::cs23::{FLAP_SPEED_MIN_FACTOR_CLEAN, FLAP_SPEED_MIN_FACTOR_FLAPS};
    use super::regulation::envelope::{StallBasis, SPEED_TOLERANCE_KMH};
    use CheckSeverity::*;
    let Some(report) = &loads.report else {
        return;
    };
    if report
        .envelopes
        .iter()
        .any(|e| e.stall_basis == StallBasis::AssumedFromVa)
    {
        out.add(
            Info,
            "aerodynamics",
            "stall_speed",
            "kein aerodynamics.cl_max_clean: Überziehgeschwindigkeit angenommen VS = VA/√n_max (V-n-Diagramm)".into(),
        );
        return;
    }
    for e in &report.envelopes {
        let va_min = e.maneuver_stall_corner_kmh();
        if e.va_kmh < va_min - SPEED_TOLERANCE_KMH {
            out.add(
                Warning,
                "mass_cases",
                "va_stall",
                format!(
                    "Massenfall {}: VA = {:.1} km/h < VS·√n_max = {:.1} · √{:.2} = {:.1} km/h (CS 23.335(c)(1))",
                    e.mass_case, e.va_kmh, e.stall_speed_kmh, e.n_positive, va_min
                ),
            );
        } else {
            out.add(
                Info,
                "mass_cases",
                "va_stall",
                format!(
                    "Massenfall {}: VS = {:.1} km/h, VS_neg = {:.1} km/h, VSF = {:.1} km/h; VA = {:.1} km/h ≥ VS·√n_max = {:.1} km/h (CS 23.335(c)(1))",
                    e.mass_case,
                    e.stall_speed_kmh,
                    e.negative_stall_speed_kmh,
                    e.stall_speed_flaps_kmh,
                    e.va_kmh,
                    va_min
                ),
            );
        }
        if let Some(vb_min) = e.minimum_vb_kmh() {
            let vb = e
                .gusts
                .iter()
                .find(|g| g.speed_name == "VB")
                .map_or(0.0, |g| g.speed_kmh);
            if vb < vb_min - SPEED_TOLERANCE_KMH {
                out.add(
                    Warning,
                    "mass_cases",
                    "vb_minimum",
                    format!(
                        "Massenfall {}: VB = {vb:.1} km/h unter dem Mindestwert {vb_min:.1} km/h (CS 23.335(d))",
                        e.mass_case
                    ),
                );
            }
        }
    }
    // VF at the design (largest) weight
    let design = report
        .envelopes
        .iter()
        .max_by(|a, b| a.mass_kg.total_cmp(&b.mass_kg));
    if let Some((e, vf)) = design.and_then(|e| e.vf_kmh.map(|vf| (e, vf))) {
        let vf_min = (FLAP_SPEED_MIN_FACTOR_CLEAN * e.stall_speed_kmh)
            .max(FLAP_SPEED_MIN_FACTOR_FLAPS * e.stall_speed_flaps_kmh);
        let (severity, relation) = if vf < vf_min - SPEED_TOLERANCE_KMH {
            (Warning, "<")
        } else {
            (Info, "≥")
        };
        out.add(
            severity,
            "wing",
            "vf_stall",
            format!(
                "VF = {vf:.1} km/h {relation} max(1.4·VS, 1.8·VSF) = max({:.1}, {:.1}) km/h bei {:.1} kg (CS 23.345(b))",
                FLAP_SPEED_MIN_FACTOR_CLEAN * e.stall_speed_kmh,
                FLAP_SPEED_MIN_FACTOR_FLAPS * e.stall_speed_flaps_kmh,
                e.mass_kg
            ),
        );
    }
}

/// Geometry checks of the control surfaces (hinges, actuator, hinge line
/// behind the parent's rear web, overlaps, mass balance).
fn control_surface_checks(
    project: &Project,
    derived: &Derived,
    loads: Option<&ResolvedLoads>,
    out: &mut Collector,
) {
    use super::control::{self as control, HINGE_NEAR_END_FRACTION, OPTIMUM_OVERHANG_FRACTION};
    use crate::tolerance::SAME_POSITION_M;
    use CheckSeverity::*;
    for (parent, surfaces) in project.components.control_surface_lists() {
        let component = parent.key();
        let frame = control::parent_frame(project, derived, parent);
        for (i, surface) in surfaces.iter().enumerate() {
            let name = &surface.name;
            let (y0, y1) = (surface.y_start_m, surface.y_end_m);
            let length = y1 - y0;
            if parent != ParentComponent::Wing {
                if let Some(span) = frame.map(|f| f.span_m()) {
                    if !(0.0 <= y0 && y0 < y1 && y1 <= span + SAME_POSITION_M) {
                        out.add(
                            Error,
                            component,
                            "control_surface",
                            format!(
                                "Ruder {name}: y = {y0} … {y1} m nicht innerhalb 0 … {span:.3} m"
                            ),
                        );
                    }
                }
            }
            // overlaps with the following surfaces of the same parent
            for other in &surfaces[i + 1..] {
                if y0 < other.y_end_m - SAME_POSITION_M && other.y_start_m < y1 - SAME_POSITION_M {
                    out.add(
                        Error,
                        component,
                        "surface_overlap",
                        format!(
                            "Ruder {name} (y = {y0} … {y1} m) und {} (y = {} … {} m) überlappen",
                            other.name, other.y_start_m, other.y_end_m
                        ),
                    );
                }
            }
            let has_data = surface.actuator.is_some()
                || surface.mass.is_some()
                || surface.mass_balance.is_some()
                || surface.has_section();
            if surface.hinges.is_empty() {
                if has_data {
                    out.add(Warning, component, "hinges", format!(
                        "Ruder {name}: Antrieb/Masse/Struktur angegeben, aber keine Scharniere – keine Ruderlasten"
                    ));
                }
                continue;
            }
            let Some(supports) = Supports::of(surface) else {
                out.add(
                    Error,
                    component,
                    "hinges",
                    format!("Ruder {name}: nur ein Lager – mindestens zwei verlangt"),
                );
                continue;
            };
            let hinges = supports.stations();
            for (k, pair) in hinges.windows(2).enumerate() {
                if pair[1] - pair[0] < SAME_POSITION_M {
                    out.add(
                        Error,
                        component,
                        "hinges",
                        format!(
                            "Ruder {name}: {} und {} beide bei y = {} m",
                            supports.label(k),
                            supports.label(k + 1),
                            pair[0]
                        ),
                    );
                }
            }
            support_input_checks(out, component, name, surface);
            for &h in &hinges {
                if h < y0 - SAME_POSITION_M || h > y1 + SAME_POSITION_M {
                    out.add(
                        Error,
                        component,
                        "hinge_range",
                        format!(
                            "Ruder {name}: Lager bei y = {h} m außerhalb des Ruders {y0} … {y1} m"
                        ),
                    );
                } else if (h - y0).min(y1 - h) < HINGE_NEAR_END_FRACTION * length {
                    out.add(Info, component, "hinge_overhang", format!(
                        "Ruder {name}: Lager am Ruderende (y = {h} m): Biegemoment höher als bei Überstand ~{OPTIMUM_OVERHANG_FRACTION:.2}·L"
                    ));
                }
            }
            if let Some(y) = surface.actuator.and_then(|a| a.y_m) {
                if y < y0 - SAME_POSITION_M || y > y1 + SAME_POSITION_M {
                    out.add(
                        Error,
                        component,
                        "actuator_range",
                        format!(
                        "Ruder {name}: Antrieb bei y = {y} m außerhalb des Ruders {y0} … {y1} m"
                    ),
                    );
                }
            }
            if surface
                .actuator
                .and_then(|a| a.horn_arm_m)
                .is_some_and(|arm| arm <= 0.0)
            {
                out.add(
                    Error,
                    component,
                    "actuator_range",
                    format!("Ruder {name}: Hebelarm des Ruderhorns muss > 0 sein"),
                );
            }
            if let Some(b) = surface.mass_balance {
                if b.y_m < y0 - SAME_POSITION_M || b.y_m > y1 + SAME_POSITION_M {
                    out.add(
                        Warning,
                        component,
                        "mass_balance",
                        format!(
                            "Ruder {name}: Massenausgleich bei y = {} m außerhalb des Ruders",
                            b.y_m
                        ),
                    );
                }
            }
            let fowler = control::fowler_leading_edge(project, parent, surface);
            if let Some(extended) = fowler {
                out.add(
                    Info,
                    component,
                    "fowler_travel",
                    format!("Klappe {name}: Fowler-Klappe nach dem geteilten Profil in Spannweitenmitte; Lasten der Fälle mit ausgefahrener Klappe (Ausschlag nach unten) an der Vorderkante in ausgefahrener Lage x/c = {extended:.3}, der Flächenzuwachs steckt in den Profilwerten der Klappenverteilung; Absenkung und Weg im Stabmodell nicht berücksichtigt"),
                );
            }
            if surface.nested && fowler.is_none() {
                out.add(
                    Info,
                    component,
                    "nested_flap",
                    format!("Klappe {name}: liegt eingefahren unter dem Flügel (nested); Ausfahrweg nach hinten und Flächenzuwachs nicht berücksichtigt, Scharnierlinie = Klappenvorderkante"),
                );
            }
            // hinge line behind the rear web of the parent
            if let Some(frame) = frame {
                let structure = control::parent_structure(project, parent);
                for y in std::iter::once(y0).chain(hinges).chain([y1]) {
                    if surface.nested {
                        break;
                    }
                    let chord = frame.chord_at(y);
                    let hinge_fraction = surface.hinge_fraction(y, chord);
                    if let Some(web) = control::rear_web_fraction(&structure, y, chord) {
                        if hinge_fraction <= web + SAME_POSITION_M {
                            out.add(Error, component, "hinge_behind_web", format!(
                                "Ruder {name}: Scharnierlinie bei {:.1} % Tiefe liegt bei y = {y} m nicht hinter dem hinteren Steg ({:.1} %)",
                                hinge_fraction * PERCENT_PER_UNIT, web * PERCENT_PER_UNIT
                            ));
                            break;
                        }
                    }
                }
            }
            let kind = control::kind(parent, surface);
            if surface.deflection_limits_deg.is_none()
                && kind != super::regulation::cs23_controls::SurfaceKindCode::Elevator
            {
                out.add(Warning, component, "deflection_limits", format!(
                    "Ruder {name}: keine Ausschläge (deflection_limits_deg) – Ausschlagfälle entfallen"
                ));
            }
            if loads.is_some_and(|l| l.report.is_none()) {
                out.add(
                    Info,
                    component,
                    "control_surface_loads",
                    format!("Ruder {name}: Ruderlasten nur mit load_cases.source = \"regulation\""),
                );
            }
        }
    }
}

/// Difference between the entered and the computed upwash slope
/// d eps_u/d alpha above which the canard check warns [-]: 0.05 change the
/// canard gust load by 5 %.
const CANARD_UPWASH_TOLERANCE: f64 = 0.05;

/// Canard and wing (23.301(b), 23.331(c)): what the lattice gives, the
/// entered upwash factor against it, and the flight test the regulation
/// asks for.
fn canard_checks(project: &Project, derived: &Derived, out: &mut Collector) {
    use CheckSeverity::*;
    let Some(wash) = super::canard::CanardWash::new(project, derived) else {
        return;
    };
    let c = wash.coefficients;
    out.add(Info, "wing", "canard_wash", format!(
        "Canard und Flügel: der Flügel trägt n·W minus Canard-Auftrieb; der Abwind nimmt ihm bei gleichem Anstellwinkel {:.0} % des Canard-Auftriebs und verschiebt den Rest (Moment {:.3} m × Canard-Auftrieb). Starre gerade Wirbelschleppe, ohne Rumpf und Propeller",
        c.lift_loss * PERCENT_PER_UNIT, c.moment_arm_m
    ));
    out.add(Info, "wing", "canard_flight_test", "23.301(b): Die Lastverteilung einer Enten- oder Tandemkonfiguration ist im Flugversuch zu bestätigen, wenn das Rechenverfahren für diese Konfiguration nicht nachweislich zuverlässig oder konservativ ist".into());
    let computed = super::airplane_lattice::AirplaneCoefficients::new(project, derived, 0.0)
        .and_then(|c| Some(c.horizontal?.wash_factor));
    if let (Some(factor), Some(computed)) = (project.aerodynamics.canard_upwash_factor, computed) {
        out.add(
            if (factor - computed).abs() > CANARD_UPWASH_TOLERANCE {
                Warning
            } else {
                Info
            },
            "horizontal_tail",
            "canard_upwash",
            format!(
                "Aufwind am Canard: eingegeben {factor:.3}, Wirbelgitter des Flugzeugs {computed:.3}"
            ),
        );
    }
}

/// Altitude of the generated gust cases (23.321(b)(1), 23.333(c)(1)).
fn gust_altitude_check(project: &Project, out: &mut Collector) {
    let Some(input) = &project.load_cases.regulation else {
        return;
    };
    let message = match input.max_operating_altitude_m {
        Some(h) => format!(
            "Böen mit eingefahrenen Klappen in {:.0} m Höhe, mit Kompressibilität im Auftriebsanstieg (23.333(c), 23.321)",
            h.min(super::regulation::cs23::GUST_FULL_VELOCITY_ALTITUDE_M)
        ),
        None => "Böenlasten gelten nur für Meereshöhe: ohne load_cases.regulation.max_operating_altitude_m fehlt der Einfluss der Flughöhe (23.333(c): volle Böe bis 20 000 ft), das ist nicht konservativ".into(),
    };
    out.add(CheckSeverity::Info, "load_cases", "gust_altitude", message);
}

/// The support input of one surface: one kind of support, positive
/// stiffnesses, tracks only for a flap.
fn support_input_checks(
    out: &mut Collector,
    component: &str,
    name: &str,
    surface: &ControlSurface,
) {
    let mut error = |message: String| {
        out.add(
            CheckSeverity::Error,
            component,
            "hinges",
            format!("Ruder {name}: {message}"),
        );
    };
    let hinges = &surface.hinges;
    if hinges.iter().any(|h| h.support != hinges[0].support) {
        error("Scharniere und Schienen gemischt, nur eine Lagerart je Ruder möglich".into());
    }
    for h in hinges {
        let stiffnesses = [h.stiffness_n_per_m, h.rotation_stiffness_n_m_per_rad];
        if stiffnesses.iter().flatten().any(|&k| k <= 0.0) {
            error(format!(
                "Beschlagsteifigkeit bei y = {} m muss > 0 sein",
                h.y_m
            ));
        }
        if h.support == SupportKind::Hinge && h.rotation_stiffness_n_m_per_rad.is_some() {
            error(format!(
                "Drehsteifigkeit bei y = {} m nur an einer Schiene möglich",
                h.y_m
            ));
        }
    }
}

/// Diagnostics of the control-surface results: strength, section errors,
/// static balance.
pub fn surface_result_checks(surfaces: &[super::control::SurfaceResult]) -> Vec<CheckDiagnostic> {
    use CheckSeverity::*;
    let mut out = Collector(Vec::new());
    for s in surfaces {
        let component = s.parent.key();
        for station in &s.stations {
            if let Some(error) = &station.error {
                out.add(
                    Error,
                    component,
                    "surface_section",
                    format!(
                        "Ruder {}: Querschnitt bei y = {:.3} m nicht berechenbar: {error}",
                        s.name, station.y_m
                    ),
                );
            }
        }
        if let Some(system) = &s.indeterminate {
            let parent = match &system.parent_at_rest_reason {
                None => {
                    "Biegung und Nachgiebigkeit des Mutterbauteils aus dem Stabmodell".to_string()
                }
                Some(reason) => format!("Mutterbauteil als starr angenommen ({reason})"),
            };
            let fittings = if system.rigid_fittings {
                "; Beschläge ohne Steifigkeitsangabe starr, Lagerkräfte dadurch eher zu hoch"
            } else {
                ""
            };
            out.add(
                if system.parent_deformation {
                    Info
                } else {
                    Warning
                },
                component,
                "indeterminate_supports",
                format!(
                    "Ruder {}: {} Lager, statisch unbestimmt; {parent}{fittings}",
                    s.name,
                    s.hinge_y_m.len()
                ),
            );
        }
        if let Some(rf) = s.min_reserve_factor() {
            let (severity, verdict) = if rf < 1.0 {
                (Warning, "nicht ausreichend")
            } else {
                (Info, "ausreichend")
            };
            out.add(
                severity,
                component,
                "surface_strength",
                format!("Ruder {}: kleinste RF = {rf:.3} ({verdict})", s.name),
            );
        } else if s.stations.is_empty() {
            out.add(
                Info,
                component,
                "surface_strength",
                format!(
                    "Ruder {}: keine Struktur – nur Lasten und Lagerkräfte",
                    s.name
                ),
            );
        }
        if s.kind == super::regulation::cs23_controls::SurfaceKindCode::Flap
            && s.cases
                .iter()
                .any(|c| c.case.paragraph.starts_with("23.345"))
        {
            out.add(Info, component, "flap_slipstream", slipstream_note(s));
        }
        if let Some(pct) = s.static_balance_pct {
            out.add(Info, component, "mass_balance", format!(
                "Ruder {}: statischer Massenausgleich {pct:.0} % des Rudermoments um die Scharnierachse",
                s.name
            ));
        }
    }
    out.0
}

/// Info on the propeller slipstream of a flap (CS 23.345(d)): the
/// slipstream of the take-off power case with the largest overlap, or
/// that no propeller is entered.
fn slipstream_note(s: &super::control::SurfaceResult) -> String {
    let take_off = s
        .cases
        .iter()
        .filter(|c| c.case.paragraph.starts_with("23.345(d)(2)"))
        .filter_map(|c| c.case.slipstream.as_ref())
        .max_by(|a, b| a.overlap_length_m().total_cmp(&b.overlap_length_m()));
    match take_off {
        None => format!(
            "Klappe {}: kein Propeller (load_cases.regulation.engine.propeller) – \
             Schraubenstrahl 23.345(d) nicht berücksichtigt",
            s.name
        ),
        Some(r) => format!(
            "Klappe {}: Schraubenstrahl Startleistung (23.345(d)(2)) T = {:.0} N, η = {:.3}, \
             V_s/V = {:.3}, q_s/q = {:.3}, Strahlradius {:.3} m in {:.2} m hinter der Scheibe, \
             Überdeckung {}",
            s.name,
            r.thrust_n,
            r.efficiency,
            r.velocity_ratio,
            r.dynamic_pressure_ratio,
            r.radius_m,
            r.axial_distance_m,
            r.overlap_m.map_or("keine (n. a.)".into(), |[a, b]| format!(
                "y = {a:.3} … {b:.3} m ({:.3} m)",
                b - a
            ))
        ),
    }
}

/// Diagnostics of the mass breakdown: derived fuselage structure, sum of
/// every mass case, loading above an item's maximum, unknown positions,
/// derived against entered centre of gravity.
/// A fuselage item beyond the local fuselage half width (plus
/// [`OUTLINE_TOLERANCE_M`]): warning `item_outside_fuselage` — its mass
/// is carried by the fuselage line mass, but it lies outside the shell
/// (e.g. fuel in a wing-root glove or a pod).
fn item_width_check(project: &Project, item: &MassItem, position: [f64; 3], out: &mut Collector) {
    if item.attached_to != MassAttachment::Fuselage {
        return;
    }
    let Some(half_width) = project
        .components
        .fuselage
        .as_ref()
        .and_then(|f| f.half_width_at(position[0]))
    else {
        return;
    };
    if position[1].abs() > half_width + OUTLINE_TOLERANCE_M {
        out.add(
            CheckSeverity::Warning,
            "mass_breakdown",
            "item_outside_fuselage",
            format!(
                "Massenposten {} (am Rumpf) bei x = {:.3} m, |y| = {:.3} m liegt außerhalb der Rumpfhalbbreite {half_width:.3} m (Toleranz {OUTLINE_TOLERANCE_M} m)",
                item.name,
                position[0],
                position[1].abs()
            ),
        );
    }
}

fn mass_breakdown_checks(project: &Project, derived: &Derived, out: &mut Collector) {
    use super::masses::*;
    use CheckSeverity::*;
    let (Some(input), Some(report)) = (&project.mass_breakdown, &derived.mass_breakdown) else {
        return;
    };
    let structure = report.fuselage_structure_kg;
    if structure < 0.0 {
        out.add(
            Error,
            "mass_breakdown",
            "fuselage_structure",
            format!(
                "Rumpfstruktur negativ: Leermasse {:.1} kg − modellierte Posten {:.1} kg = {structure:.1} kg",
                report.empty_mass_kg, report.modelled_empty_kg
            ),
        );
    } else if structure < FUSELAGE_STRUCTURE_MIN_FRACTION * report.empty_mass_kg {
        out.add(
            Warning,
            "mass_breakdown",
            "fuselage_structure",
            format!(
                "Rumpfstruktur {structure:.1} kg unplausibel klein (< {:.0} % der Leermasse {:.1} kg): modellierte Posten zu schwer?",
                FUSELAGE_STRUCTURE_MIN_FRACTION * crate::consts::PERCENT_PER_UNIT,
                report.empty_mass_kg
            ),
        );
    } else {
        out.add(
            Info,
            "mass_breakdown",
            "fuselage_structure",
            format!(
                "Rumpfstruktur (abgeleitet) {structure:.1} kg = Leermasse {:.1} kg − modellierte Posten {:.1} kg; Leermassenschwerpunkt {}",
                report.empty_mass_kg,
                report.modelled_empty_kg,
                report
                    .empty_cg_m
                    .zip(report.empty_cg_mac_pct)
                    .map_or("n.a.".into(), |(p, pct)| format!("x = {:.3} m = {pct:.1} % MAC", p[0]))
            ),
        );
    }
    if let (Some(target), Some(cg)) = (
        report.fuselage_structure_target_x_m,
        report.fuselage_structure_cg_m,
    ) {
        if report.empty_cg_reached {
            out.add(
                Info,
                "mass_breakdown",
                "empty_cg",
                format!(
                    "eingegebener Leermassenschwerpunkt: Rumpfstruktur mit Schwerpunkt x = {:.3} m verteilt (∝ Umfang, linear gewichtet)",
                    cg[0]
                ),
            );
        } else {
            out.add(
                Warning,
                "mass_breakdown",
                "empty_cg",
                format!(
                    "eingegebener Leermassenschwerpunkt nicht erreichbar: die Rumpfstruktur bräuchte x = {target:.3} m, erreichbar ist {:.3} m",
                    cg[0]
                ),
            );
        }
    }
    if let Some(finish) = &report.finish {
        for part in &finish.components {
            // wing and tails: the finish is part of the entered component
            // mass and must fit into it
            let component_kg = match part.component.as_str() {
                "wing" => Some(project.components.wing.mass_kg),
                "horizontal_tail" => project
                    .components
                    .horizontal_tail
                    .as_ref()
                    .map(|t| t.mass_kg),
                "vertical_tail" => project
                    .components
                    .vertical_tail
                    .as_ref()
                    .and_then(|t| t.mass_kg),
                _ => None,
            };
            let (severity, text) = match component_kg {
                Some(kg) if part.mass_kg >= kg => (
                    Error,
                    format!(
                        "Lackierung {}: {:.2} kg ({:.2} m²) nicht kleiner als die Bauteilmasse {kg:.1} kg, in der sie enthalten ist",
                        part.component, part.mass_kg, part.area_m2
                    ),
                ),
                Some(kg) => (
                    Info,
                    format!(
                        "Lackierung {}: {:.2} kg ({:.2} m² × {:.3} kg/m²), in der Bauteilmasse {kg:.1} kg enthalten (nur die Massenverteilung ändert sich)",
                        part.component, part.mass_kg, part.area_m2, finish.areal_mass_kg_per_m2
                    ),
                ),
                None if part.in_component_mass => (
                    Info,
                    format!(
                        "Lackierung {}: {:.2} kg ({:.2} m²); das Bauteil hat keine Bauteilmasse, die Lackierung wird nicht verteilt",
                        part.component, part.mass_kg, part.area_m2
                    ),
                ),
                None => (
                    Info,
                    format!(
                        "Lackierung {}: {:.2} kg ({:.2} m² {}), modellierter Posten: die abgeleitete Rumpfstruktur wird um sie kleiner",
                        part.component,
                        part.mass_kg,
                        part.area_m2,
                        fuselage_structure_range(project)
                            .map_or("über die ganze Länge", |r| r.bound.extent())
                    ),
                ),
            };
            out.add(severity, "mass_breakdown", "finish", text);
        }
    }
    for item in &input.items {
        let Some(position) = item_position(item, derived) else {
            out.add(
                Error,
                "mass_breakdown",
                "item_position",
                format!("Massenposten {}: Lage unbekannt (Punkt fehlt)", item.name),
            );
            continue;
        };
        item_width_check(project, item, position, out);
        if item.attached_to == MassAttachment::HorizontalTail
            && item.category != MassCategory::Empty
        {
            out.add(
                Warning,
                "mass_breakdown",
                "item_on_horizontal_tail",
                format!(
                    "Massenposten {} (Zuladung oder Kraftstoff am Höhen-/V-Leitwerk): seine \
                     Trägheit fehlt in den Lasten von Leitwerk und Rumpf (nur Leermassenposten \
                     zählen dort)",
                    item.name
                ),
            );
        }
    }
    for (case, table) in project.mass_cases.iter().zip(&report.cases) {
        if !table.sum_ok {
            out.add(
                Error,
                "mass_breakdown",
                "mass_sum",
                format!(
                    "Massenfall {}: Leermasse {:.1} + Zuladung {:.1} + Kraftstoff {:.1} = {:.1} kg ≠ Masse {:.1} kg (Differenz {:+.2} kg, Toleranz {MASS_SUM_TOLERANCE_KG} kg)",
                    case.name, table.empty_kg, table.payload_kg, table.fuel_kg, table.total_kg,
                    table.case_mass_kg, table.difference_kg
                ),
            );
        }
        for (name, &loaded) in &case.loading_kg {
            if let Some(item) = input.items.iter().find(|i| &i.name == name) {
                if loaded > item.mass_kg + ROUNDING_NOISE {
                    out.add(
                        Warning,
                        "mass_breakdown",
                        "loading",
                        format!(
                            "Massenfall {}: {name} mit {loaded} kg über der Höchstmasse {} kg",
                            case.name, item.mass_kg
                        ),
                    );
                }
            }
        }
        if let (Some(entered), Some(deviation)) =
            (table.entered_cg_mac_pct, table.cg_deviation_mac_pct)
        {
            let severity = if deviation.abs() > CG_CHECK_TOLERANCE_MAC_PCT {
                Warning
            } else {
                Info
            };
            out.add(
                severity,
                "mass_breakdown",
                "cg_check",
                format!(
                    "Massenfall {}: Schwerpunkt aus den Massenposten {:.1} % MAC, eingegeben {entered:.1} % MAC (Abweichung {deviation:+.1} % MAC, Toleranz {CG_CHECK_TOLERANCE_MAC_PCT} % MAC); verwendet wird der abgeleitete",
                    case.name,
                    table.cg_mac_pct.unwrap_or(f64::NAN)
                ),
            );
        }
    }
}

/// What the engine loads (docs/PROJECT.md "Engine loads") leave out for
/// lack of input.
fn engine_checks(project: &Project, out: &mut Collector) {
    use CheckSeverity::*;
    let Some(engine) = project
        .load_cases
        .regulation
        .as_ref()
        .and_then(|r| r.engine.as_ref())
    else {
        return;
    };
    let on_wing = super::regulation::engine_on_wing(project);
    let component = if on_wing { "wing" } else { "fuselage" };
    let mut add = |severity, message: String| out.add(severity, component, "engine_loads", message);
    let propeller = engine.propeller.as_ref();
    if propeller.is_none_or(|p| p.mass.is_none()) {
        add(
            Warning,
            "Triebwerk: kein Massenposten des Propellers (engine.propeller.mass) – Kreiselmomente \
             23.371 nicht gerechnet"
                .into(),
        );
    }
    if engine.cylinders == 0 && engine.stoppage_torque_n_m.is_none() {
        add(
            Info,
            "Turbine: kein Drehmoment beim Blockieren (engine.stoppage_torque_n_m) – 23.361(b) \
             nicht gerechnet"
                .into(),
        );
    }
    if !on_wing {
        return;
    }
    if propeller.is_none_or(|p| p.windmilling_drag_thrust_ratio.is_none()) {
        add(
            Warning,
            "Triebwerksausfall 23.367: Widerstand des stehenden Propellers nicht angegeben \
             (engine.propeller.windmilling_drag_thrust_ratio), mit 0 gerechnet"
                .into(),
        );
    }
    let vmc = super::regulation::speed_names::VMC;
    if !project.speeds_kmh.contains_key(vmc) {
        add(
            Warning,
            format!(
                "Triebwerksausfall 23.367: Geschwindigkeit \"{vmc}\" fehlt, nur bei VC und VD \
                 gerechnet (der Schub ist bei {vmc} größer)"
            ),
        );
    }
    let v_tail = project
        .components
        .horizontal_tail
        .as_ref()
        .is_some_and(|t| t.role.is_v_tail());
    if v_tail || project.components.vertical_tail.is_none() {
        add(
            Warning,
            "Triebwerksausfall 23.367: nur mit Seitenleitwerk gerechnet, nicht mit V-Leitwerk"
                .into(),
        );
    }
}

/// Design landing mass as a part of the largest mass below which the program
/// reminds of the conditions of 23.473(b), (c) [-]: 95 %. From memory, not
/// checked against the text; it only triggers an info.
const LANDING_MASS_NOTE_FRACTION: f64 = 0.95;

/// What the landing cases of the regulation generator (docs/PROJECT.md
/// "Wing landing cases", "Fuselage segments") leave out for lack of input.
fn landing_gear_checks(project: &Project, derived: &Derived, out: &mut Collector) {
    use CheckSeverity::*;
    let Some(regulation) = &project.load_cases.regulation else {
        return;
    };
    let mut add = |severity, component: &str, message: String| {
        out.add(severity, component, "landing_gear_loads", message)
    };
    let gear = regulation.nose_gear.as_ref();
    let items = project
        .mass_breakdown
        .as_ref()
        .map_or(&[][..], |b| b.items.as_slice());
    // as the generator: a gear item without mass gives no landing case
    let on_wing = (0..project.mass_cases.len()).any(|m| {
        !super::masses::wing_items_on_ground(project, derived, m)
            .1
            .is_empty()
    });
    let on_fuselage = gear
        .and_then(|g| g.main_gear_mass.as_ref())
        .and_then(|name| items.iter().find(|i| i.name == *name))
        .filter(|i| i.attached_to == MassAttachment::Fuselage);
    if let Some(item) = on_fuselage {
        let x = item
            .extended_position
            .map(|p| p.x_m)
            .or_else(|| super::masses::item_position(item, derived).map(|p| p[0]));
        let root_x = project.components.wing.placement.root_leading_edge_x_m;
        let carried = project.components.fuselage.as_ref().is_some_and(|f| {
            f.segments.iter().any(|s| {
                let between_frames = s
                    .derived
                    .as_ref()
                    .is_some_and(|d| d.end == CantileverEnd::CarryThrough);
                let forward = s.is_forward(root_x);
                let clamp = s.clamp_x_m(forward);
                !between_frames && x.is_some_and(|x| if forward { x <= clamp } else { x >= clamp })
            })
        });
        if !carried {
            add(
                Warning,
                "fuselage",
                format!(
                    "Hauptfahrwerk \"{}\" am Rumpf zwischen den Holmspanten: die Landestöße \
                     23.479-23.493 sind nicht gerechnet",
                    item.name
                ),
            );
        }
        add(
            Info,
            "wing",
            "Hauptfahrwerk am Rumpf: die Massenkräfte des Flügels bei der Landung sind nicht \
             gerechnet (kein Landefall im Flügeldeck)"
                .into(),
        );
    } else if !on_wing {
        add(
            Warning,
            "wing",
            "kein Hauptfahrwerk erkannt: weder ein Flügelposten mit Masse und extended_position noch \
             load_cases.regulation.nose_gear.main_gear_mass mit einem Rumpfposten – die \
             Landestöße 23.479-23.493 des Hauptfahrwerks sind nicht gerechnet"
                .into(),
        );
    }
    let largest = project.mass_cases.iter().map(|c| c.mass_kg);
    let largest = largest.fold(0.0, f64::max);
    if let Some(mass) = regulation
        .landing_mass_kg
        .filter(|m| *m < LANDING_MASS_NOTE_FRACTION * largest)
    {
        add(
            Info,
            "wing",
            format!(
                "Landemasse {mass} kg = {:.0} % der größten Masse {largest} kg: unter 95 % nur \
                 unter den Bedingungen von 23.473(b), (c) zulässig (vom Anwender zu prüfen)",
                100.0 * mass / largest
            ),
        );
    }
    let limits = &project.aerodynamics;
    if on_wing && limits.cl_max_flaps.or(limits.cl_max_clean).is_none() {
        add(
            Info,
            "wing",
            "weder aerodynamics.cl_max_flaps noch cl_max_clean: die Landefälle des Flügels \
             rechnen mit der Geschwindigkeit VS = VA/√n_max (nur für die Profilmomente)"
                .into(),
        );
    }
    let cg_known = derived
        .mass_breakdown
        .as_ref()
        .is_some_and(|b| b.cases.iter().all(|c| c.cg_m.is_some()));
    if gear.is_some() && !cg_known {
        add(
            Info,
            "fuselage",
            "Schwerpunkthöhe unbekannt (keine vollständige Massenaufstellung): der Bugradanteil \
             23.479(a)(2)(i) rechnet mit der Höhe der Flügelwurzel"
                .into(),
        );
    }
}

/// Role of the horizontal surface and its aerodynamic inputs: only the
/// horizontal tail has a role; a canard needs the upwash factor at the
/// canard (`aerodynamics.canard_upwash_factor` >= 1), an aft tail must not
/// enter it.
fn pitch_surface_checks(project: &Project, out: &mut Collector) {
    use CheckSeverity::*;
    let components = &project.components;
    if !components.wing.role.is_tail() {
        out.add(
            Error,
            "wing",
            "role",
            "role gilt nur für das Höhenleitwerk (horizontal_tail.role), nicht für den Flügel"
                .into(),
        );
    }
    let canard = components
        .horizontal_tail
        .as_ref()
        .is_some_and(|t| t.role.is_canard());
    let upwash = project.aerodynamics.canard_upwash_factor;
    match (canard, upwash) {
        (true, Some(f)) if !(f.is_finite() && f >= 1.0) => out.add(
            Error,
            "aerodynamics",
            "canard_upwash_factor",
            format!("canard_upwash_factor = {f} ist kein Aufwindfaktor 1 + dε_u/dα ≥ 1"),
        ),
        (true, Some(f)) => out.add(
            Info,
            "aerodynamics",
            "canard_upwash_factor",
            format!(
                "Canard: Aufwindfaktor 1 + dε_u/dα = {f} (Eingabe{}) statt des Wirbelgitters",
                project
                    .aerodynamics
                    .canard_upwash_note
                    .as_deref()
                    .map(|n| format!(": {n}"))
                    .unwrap_or_default()
            ),
        ),
        (false, Some(_)) => out.add(
            Warning,
            "aerodynamics",
            "canard_upwash_factor",
            "canard_upwash_factor ohne Canard (horizontal_tail.role = \"tail\"): nicht verwendet"
                .into(),
        ),
        (_, None) => {}
    }
}

/// Notes on the V-tail loads: source and limits of the method.
fn v_tail_checks(project: &Project, loads: Option<&ResolvedLoads>, out: &mut Collector) {
    use super::regulation::v_tail::VERIFIED_DIHEDRAL_MAX_DEG;
    use CheckSeverity::*;
    let Some(tail) = project
        .components
        .horizontal_tail
        .as_ref()
        .filter(|t| t.role.is_v_tail())
    else {
        return;
    };
    let dihedral = tail.placement.dihedral_deg;
    if dihedral > VERIFIED_DIHEDRAL_MAX_DEG {
        out.add(
            Warning,
            "horizontal_tail",
            "v_tail_dihedral",
            format!("V-Leitwerk: V-Stellung {dihedral}° über {VERIFIED_DIHEDRAL_MAX_DEG:.0}°, dem Bereich, für den die vereinfachte Theorie (NACA Report 823) durch Versuche bestätigt ist"),
        );
    }
    out.add(
        Info,
        "horizontal_tail",
        "v_tail_validation",
        "V-Leitwerk: Lasten nach FAA AC 23-9 und NACA Report 823; AC 23-9 (Abs. 5a) empfiehlt, die Lasten eines V-Leitwerks durch Windkanal- oder Flugversuche zu bestätigen".into(),
    );
    if let Some(v) = loads
        .and_then(|l| l.report.as_ref())
        .and_then(|r| r.v_tail.as_ref())
    {
        out.add(
            Info,
            "horizontal_tail",
            "v_tail_aerodynamics",
            format!(
                "V-Leitwerk: V-Stellung {dihedral}°, Auftriebsanstieg der Flächen a_N = {:.3}/rad, K = {:.3} (Traglinie, gegensinnige Anstellwinkel), Seitenkraftanstieg {:.3}/rad",
                v.panel_lift_slope_per_rad,
                v.antisymmetric_lift_ratio,
                v.side_force_slope_per_rad()
            ),
        );
    }
    for surface in &tail.control_surfaces {
        let rudder_control = surface.ruddervator.and_then(|r| r.rudder_pilot_control);
        if [surface.pilot_control, rudder_control]
            .iter()
            .flatten()
            .any(|p| p.dual)
        {
            out.add(
                Warning,
                "horizontal_tail",
                "v_tail_dual_controls",
                "V-Leitwerk: Doppelsteuer (23.399) ist für das V-Leitwerksruder nicht ausgewertet, die Steuerungslasten gelten für einen Piloten".into(),
            );
        }
        if surface.pilot_control.is_some() != rudder_control.is_some() {
            out.add(
                Warning,
                "horizontal_tail",
                "v_tail_pilot_controls",
                "V-Leitwerk: Pilotensteuerung nur für eine Achse angegeben (pilot_control und ruddervator.rudder_pilot_control): Steuerungslast ohne Grenzen der Pilotenkraft".into(),
            );
        }
    }
}

/// Largest relative difference between a prescribed mass (corner of the CG
/// limits, design landing mass) and the nearest mass case at which it counts
/// as covered [-]. Generic: 1 % of the mass moves the balancing loads by the same
/// order, below the other simplifications of the generator.
pub(super) const MASS_CASE_TOLERANCE: f64 = 0.01;

/// Checks of CG limits entered by mass: the points themselves and whether
/// the mass cases cover the corners (the limits are evaluated at the mass
/// cases only).
fn cg_limit_point_checks(project: &Project, points: &[(f64, f64, f64)], out: &mut Collector) {
    let mut add = |severity, message| out.add(severity, "mass_cases", "cg_limits", message);
    for &(mass, forward, aft) in points {
        if !(mass.is_finite() && mass > 0.0) {
            add(
                CheckSeverity::Error,
                format!("Schwerpunktgrenzen: Masse {mass} kg muss größer als 0 sein"),
            );
        }
        if forward >= aft {
            add(
                CheckSeverity::Error,
                format!(
                    "Schwerpunktgrenzen bei {mass} kg: die vordere x = {forward:.3} m liegt nicht vor der hinteren x = {aft:.3} m"
                ),
            );
        }
    }
    for pair in points.windows(2) {
        if pair[0].0 == pair[1].0 {
            add(
                CheckSeverity::Error,
                format!(
                    "Schwerpunktgrenzen: die Masse {} kg ist mehrfach angegeben",
                    pair[0].0
                ),
            );
        }
    }
    let open: Vec<String> = points
        .iter()
        .filter(|p| {
            !project
                .mass_cases
                .iter()
                .any(|c| (c.mass_kg - p.0).abs() <= MASS_CASE_TOLERANCE * p.0.abs())
        })
        .map(|p| format!("{} kg", p.0))
        .collect();
    if !open.is_empty() {
        add(
            CheckSeverity::Info,
            format!(
                "Eckpunkte der Schwerpunktgrenzen ohne Massenfall: {} – die Grenzen gehen nur bei den Massen der Massenfälle in die Lasten ein",
                open.join(", ")
            ),
        );
    }
}

/// The fuselage in the vortex lattice: entered numbers and stations that give
/// no body are an error; an outline that gives none leaves it out.
fn slender_body_checks(project: &Project, derived: &Derived, out: &mut Collector) {
    let entered = project.aerodynamics.slender_body.as_ref();
    let active = entered.is_none_or(|b| b.active);
    let has_outline = project.components.fuselage.is_some();
    if !active || (entered.is_none() && !has_outline) {
        return;
    }
    if entered.is_some() && !has_outline {
        out.add(
            CheckSeverity::Warning,
            "aerodynamics",
            "slender_body",
            "aerodynamics.slender_body wirkt nicht: components.fuselage fehlt".into(),
        );
        return;
    }
    if super::slender_body::slender_body(project, derived).is_some() {
        return;
    }
    if entered.is_none() {
        out.add(
            CheckSeverity::Warning,
            "aerodynamics",
            "slender_body",
            "Rumpf nicht im Wirbelgitter: aus components.fuselage ergibt sich kein Schlankkörper"
                .into(),
        );
        return;
    }
    let (slender, tube, skin) = (
        SlenderBodyInput::SLENDER_ELEMENTS,
        SlenderBodyInput::TUBE_ELEMENTS,
        SlenderBodyInput::SKIN_POINTS,
    );
    out.add(
        CheckSeverity::Error,
        "aerodynamics",
        "slender_body",
        format!(
            "aerodynamics.slender_body: Rumpfelemente {} bis {}, Interferenzelemente {} bis {}, \
             Punkte am Umfang {} bis {}; Stationen und Winkel steigend, mindestens 3 Stationen \
             des Rumpfes, 2 des Interferenzrohrs und 4 Winkel innerhalb einer Umdrehung, \
             Breiten und Höhe/Breite größer als 0",
            slender.start(),
            slender.end(),
            tube.start(),
            tube.end(),
            skin.start(),
            skin.end()
        ),
    );
}

/// All consistency checks.
pub fn check(
    project: &Project,
    derived: &Derived,
    loads: Option<&ResolvedLoads>,
) -> Vec<CheckDiagnostic> {
    use CheckSeverity::*;
    let mut out = Collector(Vec::new());
    let components = &project.components;
    let wing = &components.wing;
    let role = project.horizontal_surface_role();
    let canard = role.is_canard();
    pitch_surface_checks(project, &mut out);
    if project.aerodynamics.lattice.is_some_and(|l| !l.valid()) {
        let (strips, rows) = (LatticePanels::STRIPS, LatticePanels::ROWS);
        out.add(
            CheckSeverity::Error,
            "aerodynamics",
            "lattice_panels",
            format!(
                "aerodynamics.lattice: Streifen {} bis {}, Reihen {} bis {}",
                strips.start(),
                strips.end(),
                rows.start(),
                rows.end()
            ),
        );
    }
    slender_body_checks(project, derived, &mut out);
    engine_checks(project, &mut out);
    landing_gear_checks(project, derived, &mut out);
    v_tail_checks(project, loads, &mut out);
    // ---- centre of gravity
    if let Some(envelope) = &derived.cg_limits {
        let [forward, aft] = envelope.outer_range();
        match envelope.points_by_mass() {
            None if forward >= aft => out.add(
                Error,
                "mass_cases",
                "cg_limits",
                format!(
                "vordere Schwerpunktgrenze x = {forward:.3} m liegt nicht vor der hinteren x = {aft:.3} m"
            ),
            ),
            None => {}
            Some(points) => cg_limit_point_checks(project, points, &mut out),
        }
        for (pct, which) in [
            (derived.mac_pct(forward), "vordere"),
            (derived.mac_pct(aft), "hintere"),
        ] {
            if !(0.0..=PERCENT_PER_UNIT).contains(&pct) {
                // a canard aircraft balances ahead of the wing: limits
                // outside the wing MAC are expected there, a note only
                if canard {
                    out.add(
                        Info,
                        "mass_cases",
                        "cg_limits",
                        format!("{which} Schwerpunktgrenze bei {pct:.1} % MAC außerhalb der Flügel-MAC (Canard-Flugzeug: Schwerpunkt vor dem Flügel üblich)"),
                    );
                } else {
                    out.add(
                        Warning,
                        "mass_cases",
                        "cg_limits",
                        format!("{which} Schwerpunktgrenze bei {pct:.1} % MAC liegt außerhalb der Flügel-MAC"),
                    );
                }
            }
        }
        for (case, md) in project.mass_cases.iter().zip(&derived.mass_cases) {
            let [forward, aft] = envelope.at(case.mass_kg);
            if !md.cg_x_m.is_finite() {
                out.add(
                    Error,
                    "mass_cases",
                    "cg_in_limits",
                    format!(
                        "Massenfall {}: Schwerpunkt n.a. (Lage eines Massenpostens unbekannt)",
                        case.name
                    ),
                );
            } else if md.cg_x_m < forward - ROUNDING_NOISE || md.cg_x_m > aft + ROUNDING_NOISE {
                // an entered case CG outside the limits is an input error;
                // a CG derived from the mass breakdown is a result of the
                // (estimated) mass items: reported as a note (user
                // decision), the loads use it as it is
                if project.mass_breakdown.is_some() {
                    out.add(Info, "mass_cases", "cg_in_limits", format!(
                        "Massenfall {}: Schwerpunkt aus der Massenaufstellung x = {:.3} m ({:.1} % MAC) außerhalb der Grenzen {:.1} … {:.1} % MAC – Massenposten und Schätzwerte prüfen",
                        case.name, md.cg_x_m, md.cg_mac_pct, derived.mac_pct(forward), derived.mac_pct(aft)
                    ));
                } else {
                    out.add(Error, "mass_cases", "cg_in_limits", format!(
                        "Massenfall {}: Schwerpunkt x = {:.3} m ({:.1} % MAC) außerhalb der Grenzen {:.3} … {:.3} m",
                        case.name, md.cg_x_m, md.cg_mac_pct, forward, aft
                    ));
                }
            } else {
                out.add(
                    Info,
                    "mass_cases",
                    "cg_in_limits",
                    format!(
                        "Massenfall {}: Schwerpunkt x = {:.3} m = {:.1} % MAC (Grenzen {:.1} … {:.1} % MAC)",
                        case.name,
                        md.cg_x_m,
                        md.cg_mac_pct,
                        derived.mac_pct(forward),
                        derived.mac_pct(aft)
                    ),
                );
            }
        }
    } else {
        match &project.cg_limits {
            Some(_) => out.add(
                Error,
                "mass_cases",
                "cg_limits",
                "die Liste der Schwerpunktgrenzen (cg_limits) ist leer".into(),
            ),
            None => out.add(
                Warning,
                "mass_cases",
                "cg_limits",
                "keine Schwerpunktgrenzen angegeben (cg_limits)".into(),
            ),
        }
    }
    // ---- masses
    mass_breakdown_checks(project, derived, &mut out);
    for (m, (case, md)) in project
        .mass_cases
        .iter()
        .zip(&derived.mass_cases)
        .enumerate()
    {
        if case.fuel_kg < 0.0 || case.fuel_kg >= case.mass_kg {
            out.add(
                Error,
                "mass_cases",
                "fuel",
                format!(
                    "Massenfall {}: Kraftstoff {} kg liegt nicht in 0 … Masse {} kg",
                    case.name, case.fuel_kg, case.mass_kg
                ),
            );
        }
        if md.non_lifting_mass_kg <= 0.0 {
            out.add(
                Error,
                "mass_cases",
                "wing_mass",
                format!(
                    "Massenfall {}: Flügelmasse {} kg lässt keine nichttragende Masse übrig ({:.1} kg)",
                    case.name, wing.mass_kg, md.non_lifting_mass_kg
                ),
            );
        }
        let parts = wing.mass_kg
            + components
                .horizontal_tail
                .as_ref()
                .map_or(0.0, |t| t.mass_kg);
        if parts >= md.mass_without_fuel_kg {
            out.add(Error, "mass_cases", "component_masses", format!(
                "Massenfall {}: Flügel- + Leitwerksmasse {parts} kg nicht kleiner als die Masse ohne Kraftstoff {:.1} kg",
                case.name, md.mass_without_fuel_kg
            ));
        }
        if !wing.fuel_tanks.is_empty() && case.fuel_kg > 0.0 {
            // the ballast actually written for this case (rounded mass per
            // length, ramps), without the wing items it also carries
            let items_kg: f64 = super::masses::wing_items_per_side(project, derived, m)
                .iter()
                .map(|i| 2.0 * i.0)
                .sum();
            let ballast = super::build::wing_ballast(project, derived, m, false)
                .map(|b| ballast_mass_kg(&b.mass_per_length_kg_per_m) - items_kg);
            if let Some(ballast) = ballast {
                let deviation = (ballast - case.fuel_kg) / case.fuel_kg;
                let severity = if deviation.abs() > FUEL_MASS_TOLERANCE {
                    Warning
                } else {
                    Info
                };
                out.add(severity, "wing", "fuel_mass", format!(
                    "Massenfall {}: Kraftstoff {} kg, BALL-Verteilung auf {} Tank(s) je Seite ergibt {:.2} kg ({:+.2} %)",
                    case.name, case.fuel_kg, wing.fuel_tanks.len(), ballast, deviation * PERCENT_PER_UNIT
                ));
            }
        }
    }
    canard_checks(project, derived, &mut out);
    gust_altitude_check(project, &mut out);
    control_surface_checks(project, derived, loads, &mut out);
    // ---- wing
    let b2 = derived.wing.half_span_m;
    for surface in &wing.control_surfaces {
        if !(0.0 <= surface.y_start_m
            && surface.y_start_m < surface.y_end_m
            && surface.y_end_m <= b2)
        {
            out.add(
                Error,
                "wing",
                "control_surface",
                format!(
                    "Ruder/Klappe {}: y = {} … {} m nicht innerhalb 0 … b/2 = {b2:.3} m",
                    surface.name, surface.y_start_m, surface.y_end_m
                ),
            );
        }
    }
    for tank in &wing.fuel_tanks {
        if !(0.0 < tank.y_start_m && tank.y_start_m < tank.y_end_m && tank.y_end_m < b2) {
            out.add(
                Error,
                "wing",
                "fuel_tank",
                format!(
                    "Tank y = {} … {} m muss innerhalb 0 … b/2 = {b2:.3} m liegen (Rampen)",
                    tank.y_start_m, tank.y_end_m
                ),
            );
        }
        let volume = super::fuel::volume_m3(project, tank);
        let share = super::fuel::volume_use(project, tank);
        if let (Some(volume), Some(share)) = (volume, share) {
            let name = tank.label.as_deref().unwrap_or("Tank");
            out.add(
                if share > 1.0 { Warning } else { Info },
                "wing",
                "fuel_tank_volume",
                format!(
                    "{name} je Seite: {:.0} l zwischen den Wänden (Außenkontur), {:.0} l Kraftstoff = {:.1} kg, Ausnutzung {:.0} %",
                    volume * LITRES_PER_M3,
                    volume * share * LITRES_PER_M3,
                    super::fuel::capacity_kg(project, tank).unwrap_or_default(),
                    share * PERCENT_PER_UNIT
                ),
            );
        }
    }
    if let Some(fuselage) = &components.fuselage {
        bulge_notes(fuselage, &mut out);
        // fuselage width at the wing root vs. inner end of the flaps
        let root_x0 = derived.wing.global_x(0.0, 0.0);
        let root_x1 = derived.wing.global_x(0.0, 1.0);
        let width = (0..=FUSELAGE_WIDTH_SAMPLES)
            .filter_map(|i| {
                fuselage.half_width_at(
                    root_x0 + (root_x1 - root_x0) * i as f64 / FUSELAGE_WIDTH_SAMPLES as f64,
                )
            })
            .fold(0.0f64, f64::max);
        out.add(Info, "wing", "fuselage_width_at_root", format!(
            "halbe Rumpfbreite an der Flügelwurzel (x = {root_x0:.3} … {root_x1:.3} m): bis {width:.3} m"
        ));
        for surface in &wing.control_surfaces {
            if surface.y_start_m < width - OUTLINE_TOLERANCE_M {
                out.add(
                    Warning,
                    "wing",
                    "control_surface_in_fuselage",
                    format!(
                        "Ruder/Klappe {} beginnt bei y = {} m im Rumpf (halbe Breite {width:.3} m)",
                        surface.name, surface.y_start_m
                    ),
                );
            }
        }
        for tank in &wing.fuel_tanks {
            if tank.y_start_m < width - OUTLINE_TOLERANCE_M {
                out.add(
                    Warning,
                    "wing",
                    "fuel_tank_in_fuselage",
                    format!(
                        "Tank beginnt bei y = {} m im Rumpf (halbe Breite {width:.3} m)",
                        tank.y_start_m
                    ),
                );
            }
        }
        // wing root inside the fuselage height
        if let Some((bottom, top)) = fuselage_z_range(fuselage, root_x0) {
            let z = derived.wing.placement.root_leading_edge_z_m;
            if z < bottom - OUTLINE_TOLERANCE_M || z > top + OUTLINE_TOLERANCE_M {
                out.add(Error, "wing", "root_in_fuselage", format!(
                    "Flügelwurzel-Vorderkante z = {z:.3} m außerhalb der Rumpfhöhe {bottom:.3} … {top:.3} m bei x = {root_x0:.3} m"
                ));
            }
        }
        // tails at the fuselage
        if let (Some(tail), Some(geometry)) =
            (&components.horizontal_tail, &derived.horizontal_tail)
        {
            let x = tail.placement.root_leading_edge_x_m;
            let z = tail.placement.root_leading_edge_z_m;
            let (nose, end) = fuselage.x_range_m().unwrap_or((x, x));
            let label = role.short_label();
            if x < nose || x > end {
                out.add(Error, "horizontal_tail", "root_on_fuselage", format!(
                    "{label}-Wurzelvorderkante x = {x:.3} m außerhalb des Rumpfes x = {nose:.3} … {end:.3} m"
                ));
            } else if let Some((bottom, top)) = fuselage_z_range(fuselage, x) {
                if z < bottom - OUTLINE_TOLERANCE_M || z > top + OUTLINE_TOLERANCE_M {
                    out.add(Warning, "horizontal_tail", "root_on_fuselage", format!(
                        "{label}-Wurzel z = {z:.3} m außerhalb der Rumpfhöhe {bottom:.3} … {top:.3} m bei x = {x:.3} m"
                    ));
                }
            }
            let a = fuselage
                .half_width_at(geometry.neutral_point_x_m)
                .unwrap_or(0.0);
            for surface in &tail.control_surfaces {
                // the panels of a V-tail leave the fuselage through its top
                let y = geometry.global_y(surface.y_start_m);
                let above = role.is_v_tail()
                    && fuselage_z_range(fuselage, geometry.neutral_point_x_m)
                        .is_some_and(|(_, top)| geometry.global_z(surface.y_start_m) > top);
                if y < a - OUTLINE_TOLERANCE_M && !above {
                    out.add(
                        Warning,
                        "horizontal_tail",
                        "control_surface_in_fuselage",
                        format!(
                            "{} {} beginnt bei y = {} m im Rumpf (halbe Breite {a:.3} m)",
                            role.control_surface_label(),
                            surface.name,
                            surface.y_start_m
                        ),
                    );
                }
            }
            if let Some(tail_derived) = derived.tail {
                // the sign of the arm follows from the role: an aft tail
                // behind the wing, a canard ahead of it
                let arm = tail_derived.tail_arm_m;
                if canard && arm >= 0.0 {
                    out.add(
                        Error,
                        "horizontal_tail",
                        "tail_arm",
                        format!("Hebelarm L_H = {arm:.3} m ist nicht negativ (role = canard: Canard vor dem Flügel)"),
                    );
                } else if !canard && arm <= 0.0 {
                    out.add(
                        Error,
                        "horizontal_tail",
                        "tail_arm",
                        format!("Hebelarm L_H = {arm:.3} m ist nicht positiv (Höhenleitwerk hinter dem Flügel; Canard: horizontal_tail.role = \"canard\")"),
                    );
                }
                out.add(Info, "horizontal_tail", "tail_arm", format!(
                    "{label}-Neutralpunkt x = {:.3} m, Hebelarm L_H = {:.3} m (ab Flügel-Schubmittelpunkt x = {:.3} m), z_L = {:.3} m",
                    tail_derived.neutral_point_x_m, arm, derived.shear_center_root_x_m, tail_derived.tail_height_m
                ));
            }
        }
        if let Some((fin, geometry)) = components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail)
            .filter(|(fin, _)| fin.wing_tips().is_some())
        {
            let o = geometry.frame.origin_m;
            let tip_chord = derived.wing.table_chord_at(derived.wing.half_span_m).0;
            let offset = fin.wing_tips().map_or(0.0, |t| t.leading_edge_offset_m);
            let outside = offset < -OUTLINE_TOLERANCE_M
                || offset + fin.root_chord_m > tip_chord + OUTLINE_TOLERANCE_M;
            out.add(
                if outside { Warning } else { Info },
                "vertical_tail",
                "root_on_wing_tip",
                format!(
                    "SLW: zwei Flossen an den Flügelspitzen, Wurzelvorderkante x = {:.3} m, y = ±{:.3} m, z = {:.3} m; Wurzeltiefe {:.3} m{}",
                    o[0], o[1], o[2], fin.root_chord_m,
                    if outside {
                        format!(" ragt über die Flügelspitze hinaus (Tiefe {tip_chord:.3} m)")
                    } else {
                        String::new()
                    }
                ),
            );
            if project.load_cases.source == LoadSource::Regulation {
                out.add(Info, "vertical_tail", "tip_fin_loads", "23.445: Flossenlasten und geänderte Auftriebsverteilung in allen Flügelfällen, 23.441/23.443 mit 1 g Flügellast (a, d), Endscheibenwirkung in den Anstiegen (c). (b), Flossen ober- und unterhalb des Flügels mit 80 % Lastanteil, entfällt: die Flosse steht nur auf einer Seite. Querruderfälle mit der Rollgeschwindigkeit ohne Rollmoment (Seitenkraft der Flossen nicht am Rumpf). Nicht erfasst: Längskraft und Moment in der Flügelebene aus der Seitenkraft".into());
                out.add(Info, "vertical_tail", "tip_fin_fuselage", "Seitenkraft der Flossen geht über den Flügel an den Holmspanten in den Rumpf, der hintere Rumpf bekommt daraus keine Last. Nicht erfasst: die seitliche Trägheitslast der Rumpfmassen und die Seitenkraft am Holmspant".into());
            } else {
                out.add(Warning, "vertical_tail", "tip_fin_loads", "Flossen an den Flügelspitzen: bei vorgegebenen Lastfällen (load_cases.source = \"explicit\") enthalten die Flügelfälle keine Luftlast der Flossen, nur ihre Masse; 23.441 bis 23.445 sind nicht erfasst".into());
            }
        }
        if let Some((_, geometry)) = components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail)
            .filter(|(fin, _)| fin.wing_tips().is_none())
        {
            let [x, _, z] = geometry.frame.origin_m;
            let (nose, end) = fuselage.x_range_m().unwrap_or((x, x));
            if x < nose || x > end {
                out.add(Error, "vertical_tail", "root_on_fuselage", format!(
                    "SLW-Wurzelvorderkante x = {x:.3} m außerhalb des Rumpfes x = {nose:.3} … {end:.3} m"
                ));
            } else if let Some((bottom, top)) = fuselage_z_range(fuselage, x) {
                if z < bottom - OUTLINE_TOLERANCE_M || z > top + OUTLINE_TOLERANCE_M {
                    out.add(Warning, "vertical_tail", "root_on_fuselage", format!(
                        "SLW-Wurzel z = {z:.3} m nicht am Rumpf (Höhe {bottom:.3} … {top:.3} m bei x = {x:.3} m)"
                    ));
                }
            }
        }
        // segments: sections inside the segment and the outline
        for segment in &fuselage.segments {
            for station in &segment.sections {
                if station.x_m < segment.x_start_m || station.x_m > segment.x_end_m {
                    out.add(
                        Error,
                        "fuselage",
                        "section_in_segment",
                        format!(
                            "Segment {}: Querschnitt x = {} m außerhalb des Segments {} … {} m",
                            segment.name, station.x_m, segment.x_start_m, segment.x_end_m
                        ),
                    );
                }
            }
            if segment.sections.windows(2).any(|w| w[1].x_m <= w[0].x_m) {
                out.add(
                    Error,
                    "fuselage",
                    "section_order",
                    format!(
                        "Segment {}: Querschnitte müssen von vorn nach hinten geordnet sein",
                        segment.name
                    ),
                );
            }
        }
        derived_segment_notes(project, fuselage, &mut out);
        flange_stack_check(project, fuselage, &mut out);
        frame_ring_note(project, &mut out);
        if let Some(c) = &project.components.wing.carry_through {
            for f in c.bay_torque_inputs().into_iter().flatten() {
                if !(0.0..=1.0).contains(&f) {
                    out.add(
                        CheckSeverity::Error,
                        "wing",
                        "wing_carry_through",
                        format!(
                        "components.wing.carry_through.bay_torque_fraction_main/_rear = {f} muss \
                         zwischen 0 und 1 liegen"
                    ),
                    );
                }
            }
            // the load path of the cases: the side load at the
            // `side_load_frame` (default the main spar frame), both frames
            // take the torque and the bending as z couples
            use super::model::FittingDirection::{Y, Z};
            let [main, rear] = c.fitting_directions();
            let (side, other, side_name) = match c.side_load_frame() {
                super::model::SparFrame::Main => (&main, &rear, "Hauptholm"),
                super::model::SparFrame::Rear => (&rear, &main, "Hilfsholm"),
            };
            let duplicate = |d: &[super::model::FittingDirection]| {
                d.iter().enumerate().any(|(i, a)| d[..i].contains(a))
            };
            if !main.contains(&Z)
                || !rear.contains(&Z)
                || !side.contains(&Y)
                || other.contains(&Y)
                || duplicate(&main)
                || duplicate(&rear)
            {
                out.add(
                    CheckSeverity::Error,
                    "wing",
                    "wing_carry_through",
                    format!(
                        "components.wing.carry_through.main_fitting_directions / \
                         rear_fitting_directions: beide Beschlagpaare müssen z übertragen, nur \
                         die {side_name}beschläge y (Seitenlast am {side_name}spant, \
                         side_load_frame), keine Richtung doppelt"
                    ),
                );
            }
        }
        fuselage_line_mass_notes(project, derived, &mut out);
        if let Some((nose, end)) = fuselage.x_range_m() {
            out.add(
                Info,
                "fuselage",
                "outline",
                format!(
                    "Rumpf x = {nose:.3} … {end:.3} m (Länge {:.3} m)",
                    end - nose
                ),
            );
            if let Some(loads) = loads {
                for case in &loads.fuselage {
                    for x in
                        std::iter::once(case.vertical_force_x_m).chain(case.horizontal_force_x_m)
                    {
                        if x >= nose && x <= end {
                            continue;
                        }
                        // a generated case carries one resultant of ground
                        // or tail load and inertia: its line of action is
                        // no point of load introduction and may lie anywhere
                        if loads.report.is_some() {
                            out.add(Info, "load_cases", "load_point_on_fuselage", format!(
                                "Rumpflastfall „{}“: Wirkungslinie der Resultierenden x = {x:.3} m außerhalb des Rumpfes (rechnerischer Punkt, keine Lasteinleitung)", case.title
                            ));
                        } else {
                            out.add(Warning, "load_cases", "load_point_on_fuselage", format!(
                                "Rumpflastfall „{}“: Lastpunkt x = {x:.3} m außerhalb des Rumpfes", case.title
                            ));
                        }
                    }
                }
            }
        }
    } else {
        out.add(
            Info,
            "fuselage",
            "outline",
            "kein Rumpf: Lageprüfungen entfallen".into(),
        );
    }
    // ---- load cases
    if let Some(loads) = loads {
        for o in loads.report.iter().flat_map(|r| &r.overrides) {
            out.add(
                Info,
                "load_cases",
                "regulation_override",
                format!(
                    "Vorgabe verwendet (load_cases.regulation.{}): {} = {:.3} statt abgeleitet {:.3}",
                    o.key, o.symbol, o.value, o.derived
                ),
            );
        }
        stall_checks(loads, &mut out);
        sweep_notes(project, derived, &mut out);
        let vd = project.speeds_kmh.get("VD").copied();
        let speeds = loads.wing.iter().map(|c| (&c.title, c.speed_kmh)).chain(
            loads
                .horizontal_tail
                .iter()
                .map(|c| (&c.title, c.speed_kmh)),
        );
        for (title, speed) in speeds {
            if let Some(vd) = vd {
                if speed > vd + ROUNDING_NOISE {
                    out.add(
                        Warning,
                        "load_cases",
                        "speed_above_vd",
                        format!("Lastfall „{title}“: V = {speed} km/h über VD = {vd} km/h"),
                    );
                }
            }
        }
    }
    // ---- units
    if project.materials.force_unit == ForceUnit::Kgf {
        out.add(
            Warning,
            "materials",
            "units",
            "Werkstoffbibliothek in kp: Projektlasten sind in N".into(),
        );
    }
    out.0.sort_by_key(|d| std::cmp::Reverse(d.severity));
    out.0
}

/// The fuselage line mass per mass case (docs/PROJECT.md "Fuselage line
/// mass"): its sum against the fuselage and fin rows of the mass breakdown
/// (an error beyond [`super::masses::MASS_SUM_TOLERANCE_KG`]) and the
/// split into the forward cantilever, the wing carry-through between the
/// clamps (carried by the wing deck as non-lifting mass) and the rear
/// cantilever. Needs a mass breakdown and a forward and a rear segment.
fn fuselage_line_mass_notes(project: &Project, derived: &Derived, out: &mut Collector) {
    use super::fuselage_mass::{line_mass, Loading};
    let (Some(report), Some(fuselage)) = (&derived.mass_breakdown, &project.components.fuselage)
    else {
        return;
    };
    let root_x = project.components.wing.placement.root_leading_edge_x_m;
    let clamp = |forward: bool| {
        fuselage
            .segments
            .iter()
            .find(|s| s.is_forward(root_x) == forward)
            .map(|s| s.clamp_x_m(forward))
    };
    let (Some(forward), Some(rear)) = (clamp(true), clamp(false)) else {
        return;
    };
    for (m, case) in report.cases.iter().enumerate() {
        let Some(mass) = line_mass(project, derived, Loading::Case(m), false) else {
            continue;
        };
        let rows: f64 = case
            .rows
            .iter()
            .filter(|r| project.components.carried_by_fuselage(&r.attached_to))
            .map(|r| r.mass_kg)
            .sum();
        let total = mass.total_kg();
        let [ahead, middle, behind] = mass.split_kg(forward, rear);
        let sum_ok = (total - rows).abs() <= super::masses::MASS_SUM_TOLERANCE_KG;
        out.add(
            if sum_ok {
                CheckSeverity::Info
            } else {
                CheckSeverity::Error
            },
            "fuselage",
            "fuselage_line_mass",
            format!(
                "Massenfall {}: Rumpf-Linienmasse {total:.1} kg (Struktur, Posten, \
                 Seitenleitwerk; Massenaufstellung {rows:.1} kg{}); vorderer Kragträger \
                 {ahead:.1} kg (bis x = {forward:.3} m), Flügel-Durchgang {middle:.1} kg \
                 (vom Flügel getragen, in der Nicht-Flügelmasse G_ntr des Flügeldecks), \
                 hinterer Kragträger {behind:.1} kg (ab x = {rear:.3} m)",
                case.mass_case,
                if sum_ok { "" } else { ", Summe falsch" }
            ),
        );
    }
}

/// Checks of a side opening with a carrying roof: edges, side, posts, the
/// computed stations, different openings left and right.
fn side_opening_check(
    project: &Project,
    fuselage: &super::model::Fuselage,
    index: usize,
    cutout: &super::model::FuselageCutout,
    stations: &[f64],
    out: &mut Collector,
) {
    let mut add = |severity, message| out.add(severity, "fuselage", "side_opening", message);
    let name = &cutout.name;
    let top = cutout.z_below_m.unwrap_or(f64::NAN);
    if top.is_nan() || top <= cutout.z_above_m {
        add(
            CheckSeverity::Error,
            format!(
                "Seitenöffnung {name} (cutouts[{index}]): z_below_m = {top} muss über z_above_m = {} liegen",
                cutout.z_above_m
            ),
        );
        return;
    }
    let middle = 0.5 * (cutout.x_start_m + cutout.x_end_m);
    let Some(row) = window_row(fuselage, project.laminates.as_ref(), middle) else {
        add(
            CheckSeverity::Error,
            format!("Seitenöffnung {name} (cutouts[{index}]) liegt in einem nach oben offenen Ausschnitt"),
        );
        return;
    };
    if let Some(posts) = &fuselage.window_posts {
        if post_wall(fuselage, project.laminates.as_ref()).is_none() {
            add(
                CheckSeverity::Error,
                format!(
                    "Fensterpfosten: Lagenaufbau „{}“ (window_posts.stack) fehlt oder hat keine Steifigkeit",
                    posts.stack
                ),
            );
        }
    }
    let end = |closed: bool| {
        if closed {
            "geschlossene Schale"
        } else {
            "freies Dachende"
        }
    };
    let posts: Vec<String> = row
        .posts
        .iter()
        .map(|p| format!("x = {:.3} m ({:.0} mm breit)", p.x_m, p.width_m * 1000.0))
        .collect();
    let mut positions: Vec<String> = stations.iter().map(|x| format!("{x:.3}")).collect();
    positions.sort();
    positions.dedup();
    add(
        CheckSeverity::Info,
        format!(
            "Seitenöffnung {name} x = {:.3} … {:.3} m, z = {:.3} … {top:.3} m: Dach und Unterschale \
             über die Pfosten gekoppelt (Reihe x = {:.3} … {:.3} m, vorn {}, hinten {}; Pfosten {}; \
             {}); Torsion nur durch die Unterschale; gerechnete Schnitte x = {} m",
            cutout.x_start_m,
            cutout.x_end_m,
            cutout.z_above_m,
            row.start_m,
            row.end_m,
            end(row.closed_ends[0]),
            end(row.closed_ends[1]),
            if posts.is_empty() { "keine".into() } else { posts.join(", ") },
            if row.post_stiffness_n_per_m2 > 0.0 {
                format!(
                    "Steifigkeit beider Seiten {:.2} MN/m²",
                    row.post_stiffness_n_per_m2 / crate::section::fuselage::POST_STIFFNESS_CARD_UNIT
                )
            } else {
                "ohne window_posts tragen die Pfosten nichts".into()
            },
            if positions.is_empty() { "–".into() } else { positions.join(", ") }
        ),
    );
    if asymmetric(fuselage, middle) {
        add(
            CheckSeverity::Info,
            format!(
                "Seitenöffnung {name}: linke und rechte Seite verschieden; gerechnet wird beidseitig \
                 mit der größeren Öffnung, dem längeren Pfostenfeld und den weicheren Pfosten \
                 (konservativ; die Verwölbung durch die Unsymmetrie ist nicht erfasst)"
            ),
        );
    }
}

/// A flange stack of a sill longeron profile that does not exist or cannot be
/// computed: the section analysis then leaves the profile out
/// ([`super::layup::sill_profile_factors`]) without another message.
fn flange_stack_check(project: &Project, fuselage: &Fuselage, out: &mut Collector) {
    for (i, cutout) in fuselage.cutouts.iter().enumerate() {
        let sill = cutout.sill_longeron.as_ref();
        let Some((sill, profile)) = sill.and_then(|s| Some((s, project.sill_profile(s)?))) else {
            continue;
        };
        let Some(name) = &profile.flange_stack else {
            continue;
        };
        let stacks = project.laminates.iter().flat_map(|l| &l.stacks);
        let reason = match stacks.into_iter().find(|s| s.name == *name) {
            None => "gibt es nicht",
            Some(s) if s.layers.iter().any(|l| l.thickness_distribution.is_some()) => {
                "hat eine Dickenverteilung über der Spannweite, die es hier nicht gibt"
            }
            Some(_) => continue,
        };
        let effect = if profile.outside_widths_m(sill.width_m).is_empty() {
            ""
        } else {
            "; das Profil zählt im Querschnitt nicht mit"
        };
        let field = match &sill.profile_name {
            Some(name) if sill.profile.is_none() => {
                format!("flange_stack des Gurtprofils „{name}“")
            }
            _ => format!("cutouts[{i}].sill_longeron.profile.flange_stack"),
        };
        out.add(
            CheckSeverity::Error,
            "fuselage",
            "flange_stack",
            format!(
                "Brüstungsgurt von {} ({field}): \
                 Lagenaufbau „{name}“ {reason}{effect}",
                cutout.name
            ),
        );
    }
}

/// The rings of the frames with a profile in the mass breakdown (info).
fn frame_ring_note(project: &Project, out: &mut Collector) {
    let rings = super::frame_rings::rings(project);
    if rings.is_empty() || project.mass_breakdown.is_none() {
        return;
    }
    let total: f64 = rings.iter().map(|r| r.mass_kg).sum();
    out.add(
        CheckSeverity::Info,
        "mass_breakdown",
        "frame_rings",
        format!(
            "{} Spante mit Profil: Ringe {total:.2} kg, aus der abgeleiteten Rumpfstruktur \
             herausgenommen; Spante in Massenposten dort abziehen, sonst zählen sie doppelt",
            rings.len()
        ),
    );
}

/// Notes on segments derived from the fuselage structure: the two
/// cantilevers with their clamps, the carry-through segment between the
/// spar frames on its fittings and the canopy cutouts.
fn derived_segment_notes(project: &Project, fuselage: &Fuselage, out: &mut Collector) {
    use CheckSeverity::{Error, Info};
    let derived: Vec<(&FuselageSegment, &DerivedSegment)> = fuselage
        .segments
        .iter()
        .filter_map(|s| s.derived.as_ref().map(|d| (s, d)))
        .collect();
    if derived.is_empty() {
        return;
    }
    for (segment, d) in &derived {
        let (first, last) = (
            segment.sections.first().map_or(0.0, |s| s.x_m),
            segment.sections.last().map_or(0.0, |s| s.x_m),
        );
        let end = match d.end {
            CantileverEnd::Forward => "vorderer Kragträger, frei am vorderen Ende",
            CantileverEnd::Rear => "hinterer Kragträger, frei am Heck",
            CantileverEnd::CarryThrough => {
                out.add(
                    Info,
                    "fuselage",
                    "wing_carry_through",
                    format!(
                        "Segment {} x = {first:.3} … {last:.3} m zwischen den Holmanschlussspanten: \
                         Rumpfschale auf dem Flügelkasten (Querschnitte an der Kastenoberseite \
                         abgeschnitten, Kastenoberhaut als Boden), Lasten der vorderen und \
                         hinteren Fälle über die Beschläge abgestützt",
                        segment.name
                    ),
                );
                continue;
            }
        };
        out.add(
            Info,
            "fuselage",
            "derived_segment",
            format!(
                "Segment {} ({end}): eingespannt am Spant „{}“ x = {:.3} m; {} Querschnitte \
                 x = {first:.3} … {last:.3} m (aus structure.ranges[{}])",
                segment.name,
                d.clamp_frame,
                d.clamp_x_m,
                segment.sections.len(),
                d.range
            ),
        );
    }
    for (i, cutout) in fuselage.cutouts.iter().enumerate() {
        if cutout.x_end_m <= cutout.x_start_m {
            out.add(
                Error,
                "fuselage",
                "canopy_cutout",
                format!(
                    "Ausschnitt {} (cutouts[{i}]): x_end_m = {} muss hinter x_start_m = {} liegen",
                    cutout.name, cutout.x_end_m, cutout.x_start_m
                ),
            );
            continue;
        }
        let inside = |carry_through: bool| -> Vec<f64> {
            let mut list: Vec<f64> = derived
                .iter()
                .filter(|(_, d)| (d.end == CantileverEnd::CarryThrough) == carry_through)
                .flat_map(|(s, _)| s.sections.iter().map(|st| st.x_m))
                .filter(|&x| x >= cutout.x_start_m && x <= cutout.x_end_m)
                .collect();
            list.sort_by(f64::total_cmp);
            list
        };
        let (carry, cantilever) = (inside(true), inside(false));
        let positions = |list: &[f64]| {
            list.iter()
                .map(|x| format!("{x:.3}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        if cutout.z_below_m.is_some() {
            side_opening_check(
                project,
                fuselage,
                i,
                cutout,
                &[&carry[..], &cantilever[..]].concat(),
                out,
            );
            continue;
        }
        let sill = cutout.sill_longeron.as_ref().map_or_else(
            || "; ohne Brüstungsgurt: der freie Rand ist im Beulnachweis gelenkig angenommen \
                (unkonservativ)"
                .to_string(),
            |s| {
                format!(
                    "; Brüstungsgurte (Zone {}) {:.3} m hoch unter der Brüstung, x = {:.3} … {:.3} m",
                    s.zone, s.width_m, s.x_start_m, s.x_end_m
                )
            },
        );
        out.add(
            Info,
            "fuselage",
            "canopy_cutout",
            format!(
                "Ausschnitt {} x = {:.3} … {:.3} m über z = {:.3} m: Querschnitte oben offen \
                 (Haube trägt nicht; Torsion als Kräftepaar der Seitenwände zwischen den \
                 Feldspanten): Flügel-Durchgang x = {} m \
                 (auf dem Kasten), Kragträger x = {} m (offenes U ohne Kabinenboden){sill}",
                cutout.name,
                cutout.x_start_m,
                cutout.x_end_m,
                cutout.z_above_m,
                if carry.is_empty() {
                    "–".to_string()
                } else {
                    positions(&carry)
                },
                if cantilever.is_empty() {
                    "–".to_string()
                } else {
                    positions(&cantilever)
                },
            ),
        );
        if let Some(s) = &cutout.sill_longeron {
            if s.x_end_m <= s.x_start_m || s.width_m <= 0.0 {
                out.add(
                    Error,
                    "fuselage",
                    "canopy_cutout",
                    format!(
                        "Brüstungsgurt von {} (cutouts[{i}]): x_end_m muss hinter x_start_m liegen \
                         und width_m positiv sein",
                        cutout.name
                    ),
                );
            }
        }
    }
}
