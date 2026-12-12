//! Cross-section / strength ("Schalenbiegung" of the original MULABIT
//! program), ported from the original program.
//!
//! Flow per STRT station (as in the original, within the card run):
//! 1. [`cards`] -- cross-section cards PROF/SCHI/SCHA/STEG/EINT/LIVT/STRT
//!    fill the [`tables::SectionTables`]
//! 2. [`station_input`] -- station k from the loads of the aero part
//!    ([`station_input::SectionLoads`]: envelopes + load cases), chord and
//!    leading edge from the planform, x factor of the reference axis
//! 3. [`contour_walk`] -- contour walk: integrator [`contour_integral`] per
//!    contour piece, homogenization of the LIVT shells, segment stream
//! 4. [`stress`] -- neutral axis, shear flow (Bredt multi-cell), stresses,
//!    utilization per load case, design load case, safety factor
//! 5. [`listing`] -- printout in the style of the reference listing
//!
//! Further: [`profile`] (normal angles of PROF format 2), [`fuselage`]
//! (RULA/RUMP), [`summary`] (summaries after the last STRT station),
//! [`deflection`] (BIEG card).
//!
//! Defects of the original are corrected (docs/DEFECTS.md, D1-D5 and
//! K1-K10); there is no compatibility mode.

pub mod cards;
pub mod contour_integral;
pub mod contour_walk;
pub mod deflection;
pub mod fuselage;
pub mod listing;
pub mod profile;
pub mod station_input;
pub mod stress;
pub mod summary;
pub mod tables;
pub mod window_bay;

use crate::params::Params;
use station_input::{Planform, SectionLoads, StationInput};
use stress::StressReport;
use tables::{HomogenizationReport, SectionTables};

/// Section properties of a station (origin = profile nose, x aft, y up).
#[derive(Clone, Debug, PartialEq)]
pub struct SectionProps {
    /// Axial stiffness EA [N]
    pub axial_stiffness_n: f64,
    /// E-weighted centroid [cm]
    pub centroid_x_cm: f64,
    pub centroid_y_cm: f64,
    /// Bending stiffnesses about the centroid [N cm^2]:
    /// xx = SUM EA (x-xs)^2, yy = SUM EA (y-ys)^2 (bending about the chord),
    /// xy mixed
    pub bending_stiffness_xx_n_cm2: f64,
    pub bending_stiffness_yy_n_cm2: f64,
    pub bending_stiffness_xy_n_cm2: f64,
    /// Principal axes (derived, not computed in the original): angle of the
    /// 1st (near-chord, |angle| <= 45 deg) principal axis against the x axis
    /// [rad], principal bending stiffnesses about the 1st/2nd axis [N cm^2]
    pub principal_angle_rad: f64,
    pub principal_stiffness_1_n_cm2: f64,
    pub principal_stiffness_2_n_cm2: f64,
    /// Mass per length [kg/m], mass centre [cm], radius of gyration [cm];
    /// mass centre and radius None for a massless section (not evaluable)
    pub mass_kg_per_m: f64,
    pub mass_centre_x_cm: Option<f64>,
    pub mass_centre_y_cm: Option<f64>,
    pub radius_of_gyration_cm: Option<f64>,
}

impl SectionProps {
    fn from_walk(walk: &contour_walk::WalkResult) -> Self {
        let (exx, eyy, exy) = (
            walk.bending_stiffness_xx_n_cm2,
            walk.bending_stiffness_yy_n_cm2,
            walk.bending_stiffness_xy_n_cm2,
        );
        // principal axis of the y distribution: bending stiffness about an
        // axis at angle phi = SUM EA d^2 with d = -(x-xs) sin + (y-ys) cos
        let mut phi = 0.5 * (-2.0 * exy).atan2(eyy - exx);
        // axis 1 = the one near the chord (|phi| <= 45 deg)
        let quarter_turn = std::f64::consts::FRAC_PI_2;
        if phi > 0.5 * quarter_turn {
            phi -= quarter_turn;
        } else if phi <= -0.5 * quarter_turn {
            phi += quarter_turn;
        }
        let ei = |angle: f64| {
            eyy * angle.cos().powi(2) + exx * angle.sin().powi(2)
                - 2.0 * exy * angle.sin() * angle.cos()
        };
        SectionProps {
            axial_stiffness_n: walk.totals.axial_stiffness_n,
            centroid_x_cm: walk.centroid_x_cm,
            centroid_y_cm: walk.centroid_y_cm,
            bending_stiffness_xx_n_cm2: exx,
            bending_stiffness_yy_n_cm2: eyy,
            bending_stiffness_xy_n_cm2: exy,
            principal_angle_rad: phi,
            principal_stiffness_1_n_cm2: ei(phi),
            principal_stiffness_2_n_cm2: ei(phi + std::f64::consts::FRAC_PI_2),
            mass_kg_per_m: walk.mass_kg_per_m,
            mass_centre_x_cm: walk.mass_centre_x_cm,
            mass_centre_y_cm: walk.mass_centre_y_cm,
            radius_of_gyration_cm: walk.radius_of_gyration_cm,
        }
    }
}

/// One layer of a printed shell (moduli and allowables in N/cm^2).
#[derive(Clone, Debug, PartialEq)]
pub struct ShellLayer {
    pub material: i32,
    pub thickness_mm: f64,
    /// Young's modulus along the span
    pub e_span_n_per_cm2: f64,
    pub shear_modulus_n_per_cm2: f64,
    pub sigma_allow_n_per_cm2: f64,
    pub tau_allow_n_per_cm2: f64,
}

/// SCHALE printout of a homogenized shell.
#[derive(Clone, Debug, PartialEq)]
pub struct ShellPrint {
    pub shell: usize,
    /// Layers from the outside
    pub layers: Vec<ShellLayer>,
    /// D, DS, DN, DSS [mm] (thickness and centroid depths of G, E, density),
    /// GAMMA [g/cm^3]
    pub thickness_mm: f64,
    /// DS; None if the shell has no shear stiffness (G = 0 in every layer:
    /// the G-weighted centroid is 0/0, printed as not evaluated)
    pub shear_centroid_depth_mm: Option<f64>,
    /// DN; None if the shell has no spanwise stiffness (E = 0 in every
    /// layer: the E-weighted centroid is 0/0, printed as not evaluated; the
    /// section uses the fallback line of [`SectionTables::homogenize`])
    pub reference_depth_mm: Option<f64>,
    /// DSS; None if the shell is massless (density 0 in every layer)
    pub mass_line_depth_mm: Option<f64>,
    pub density_g_per_cm3: f64,
    pub homogenization: HomogenizationReport,
    /// G, allowable sigma, allowable tau of the shell [N/cm^2]
    pub shear_modulus_n_per_cm2: f64,
    pub sigma_allow_n_per_cm2: f64,
    pub tau_allow_n_per_cm2: f64,
}

impl ShellPrint {
    /// Printout of shell `shell` after its homogenization at span position y.
    pub fn new(
        section_tables: &SectionTables,
        shell: usize,
        y_m: f64,
        homogenization: HomogenizationReport,
    ) -> Self {
        let layers = section_tables
            .shell_layers(shell)
            .into_iter()
            .filter_map(|(material, thickness_mm)| {
                let thickness_mm = if thickness_mm < 0.0 {
                    section_tables.livt_value(tables::nint(-thickness_mm), y_m)
                } else {
                    thickness_mm
                };
                if material < 1 || material as usize > tables::MAX_LAMINATES || thickness_mm == 0.0
                {
                    return None;
                }
                let index = material as usize;
                let mat = &section_tables.materials;
                Some(ShellLayer {
                    material,
                    thickness_mm,
                    e_span_n_per_cm2: mat.e_span_n_per_cm2[index],
                    shear_modulus_n_per_cm2: mat.shear_modulus_n_per_cm2[index],
                    sigma_allow_n_per_cm2: mat.sigma_allow_n_per_cm2[index],
                    tau_allow_n_per_cm2: mat.tau_allow_n_per_cm2[index],
                })
            })
            .collect();
        let laminates = &section_tables.laminates;
        ShellPrint {
            shell,
            layers,
            thickness_mm: laminates.thickness_mm[shell],
            shear_centroid_depth_mm: Some(laminates.shear_centroid_depth_mm[shell])
                .filter(|depth| depth.is_finite()),
            reference_depth_mm: (laminates.modulus_n_per_cm2[shell] != 0.0)
                .then_some(laminates.reference_depth_mm[shell]),
            mass_line_depth_mm: (laminates.density_g_per_cm3[shell] != 0.0)
                .then_some(laminates.mass_line_depth_mm[shell]),
            density_g_per_cm3: laminates.density_g_per_cm3[shell],
            homogenization,
            shear_modulus_n_per_cm2: laminates.shear_modulus_n_per_cm2[shell],
            sigma_allow_n_per_cm2: laminates.sigma_allow_n_per_cm2[shell],
            tau_allow_n_per_cm2: laminates.tau_allow_n_per_cm2[shell],
        }
    }
}

/// Solved cross-section of a station.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionSolution {
    pub props: SectionProps,
    pub stress: StressReport,
    /// Profile contour (outer skin) [cm] in the order of the PROF points
    pub outline_cm: Vec<(f64, f64)>,
    /// Segment stream of the contour walk (format: [`contour_walk`]): cell
    /// headers (-area), records [`contour_walk::StreamRecord`], neighbour
    /// references (k, -2), end -1
    pub segment_stream: Vec<f64>,
    /// Number of integrator calls (diagnostics)
    pub integration_calls: usize,
}

/// Result of a STRT station.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionStation {
    /// Line of the STRT card and the card value [m]
    pub card_line: usize,
    pub card_value_m: f64,
    pub input: StationInput,
    /// Option `*T`: additional printout TORSION / QUERKRAFT-BELASTUNG
    /// ([`listing::torsion_block`])
    pub print_torsion_detail: bool,
    /// Shells homogenized in the contour walk (LIVT thicknesses)
    pub shells: Vec<ShellPrint>,
    /// Cross-section, or the error of the contour walk or of the Bredt cell
    /// system (station not computable)
    pub result: Result<SectionSolution, contour_walk::WalkError>,
}

/// Compute one station (setup -> contour walk -> stresses).
pub fn run_station(
    tables: &SectionTables,
    loads: &SectionLoads,
    plan: &Planform,
    nlc: usize,
    card_line: usize,
    card_value: f64,
    prm: &Params,
) -> Option<SectionStation> {
    let station = station_input::station_index(loads, card_value)?;
    let input = station_input::wing_station(loads, plan, station, nlc);
    Some(solve_station(
        tables,
        input,
        card_line,
        card_value,
        prm,
        &[],
    ))
}

/// Section run for prepared station data: contour walk, stresses.
/// `vertical` = row ratios of the vertical fuselage run (RUMP).
pub fn solve_station(
    tables: &SectionTables,
    input: StationInput,
    card_line: usize,
    card_value: f64,
    prm: &Params,
    vertical: &[Option<stress::RowRatios>],
) -> SectionStation {
    let mut tab = tables.clone();
    let stn = contour_walk::WalkStation {
        y_m: input.y_m,
        chord_m: input.chord_m,
        x_factor: input.x_factor,
    };
    let (homogenized, walked) = contour_walk::walk(&mut tab, &stn, &prm.num);
    let shells = homogenized
        .iter()
        .map(|&(sh, report)| ShellPrint::new(&tab, sh, input.y_m, report))
        .collect();
    let result = walked.and_then(|w| {
        let stress = stress::section_stress(&tab, &w, &input, &prm.num, vertical)?;
        let outline_cm = (1..=tab.profile_points)
            .map(|p| {
                (
                    tab.profile_x_pct[p] * input.x_factor * input.chord_m,
                    tab.profile_y_pct[p] * input.chord_m,
                )
            })
            .collect();
        Ok(SectionSolution {
            props: SectionProps::from_walk(&w),
            stress,
            outline_cm,
            segment_stream: w.segment_stream.clone(),
            integration_calls: w.pieces.len(),
        })
    });
    SectionStation {
        card_line,
        card_value_m: card_value,
        input,
        print_torsion_detail: tables.print_torsion_detail,
        shells,
        result,
    }
}
