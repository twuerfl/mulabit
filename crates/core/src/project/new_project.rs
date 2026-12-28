//! A new project from a template: one of the public examples, scaled to the
//! span and take-off mass of the new airplane.
//!
//! All lengths grow with s = span / span of the template, the loads with
//! m = take-off mass / take-off mass of the template. At the same lift
//! coefficients the speeds then follow with sqrt(m/s^2), the power with
//! m sqrt(m/s^2). People do not grow: the occupants keep their masses, and all
//! other masses (empty mass, baggage, fuel) grow with the one ratio that gives
//! the take-off mass. Every number of the file belongs to one [`Quantity`]
//! ([`QUANTITIES`]); angles, ratios, plies and material data stay. The
//! proportions of the template stay too: they are changed afterwards in the
//! geometry editors, the plies are sized by the optimizer.
//!
//! The sources of the template do not hold for the new airplane: a note
//! beside a scaled value is replaced by [`scaled_note`].

use super::build::{fitted_title, PLANFORM_TITLE_LENGTH};
use super::derive::{derive, round_decimals, LENGTH_DECIMALS};
use super::masses::{breakdown, mass_case_sum_kg};
use super::model::*;
use super::regulation::{cs23, load_factor_names, speed_names};
use crate::input::json::{InputError, InputErrors, Step};
use serde_json::{Map, Value};
use std::sync::OnceLock;

/// The examples offered as templates. Not the Starship: scaled, its sections
/// can leave their fuselage segments, and its load factor is near the minimum.
const TEMPLATE_TEXTS: [&str; 3] = [
    include_str!("../../../../examples/legacy/LEGACY_PROJECT.json"),
    include_str!("../../../../examples/vtail4/VTAIL4_PROJECT.json"),
    include_str!("../../../../examples/varieze/VARIEZE_PROJECT.json"),
];

/// An airplane the new project starts from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Template {
    /// Low wing, conventional tail, tractor propeller.
    Legacy,
    /// Four seats, V-tail, tractor propeller.
    Vtail4,
    /// Canard, fins at the wing tips, pusher propeller.
    Varieze,
}

impl Template {
    pub const ALL: [Self; 3] = [Self::Legacy, Self::Vtail4, Self::Varieze];

    /// Name in the command line and the MCP tool.
    pub fn key(self) -> &'static str {
        match self {
            Self::Legacy => "legacy",
            Self::Vtail4 => "vtail4",
            Self::Varieze => "varieze",
        }
    }

    /// Configuration (German).
    pub fn label(self) -> &'static str {
        match self {
            Self::Legacy => "Tiefdecker, Zugpropeller (Legacy)",
            Self::Vtail4 => "Viersitzer mit V-Leitwerk (VTAIL4)",
            Self::Varieze => "Canard mit Druckpropeller (VariEze)",
        }
    }

    /// The project of the template.
    pub fn project(self) -> &'static Project {
        static PROJECTS: OnceLock<Vec<Project>> = OnceLock::new();
        let projects = PROJECTS.get_or_init(|| {
            (TEMPLATE_TEXTS.iter())
                .map(|text| super::from_json(text).expect("template is valid"))
                .collect()
        });
        &projects[self as usize]
    }

    /// Wing span [m].
    pub fn span_m(self) -> f64 {
        span_m(self.project())
    }

    /// Take-off mass: the largest mass of the mass cases [kg].
    pub fn take_off_mass_kg(self) -> f64 {
        take_off_mass_kg(self.project())
    }

    /// Mass of the people in the loading with the heaviest ones [kg]: the
    /// take-off mass must be above it.
    pub fn occupants_kg(self) -> f64 {
        let project = self.project();
        let heaviest = (project.mass_cases.iter())
            .map(|case| occupants_kg(project, case))
            .fold(0.0, f64::max);
        round_decimals(heaviest, LENGTH_DECIMALS)
    }
}

fn span_m(project: &Project) -> f64 {
    let half_span = project.components.wing.planform.chord.last();
    2.0 * half_span.map_or(0.0, |tip| tip.y_m)
}

fn take_off_mass_kg(project: &Project) -> f64 {
    (project.mass_cases.iter())
        .map(|case| case.mass_kg)
        .fold(0.0, f64::max)
}

fn category(project: &Project) -> AirplaneCategory {
    (project.load_cases.regulation.as_ref()).map_or(AirplaneCategory::Utility, |r| r.category)
}

/// The entries of the start form.
#[derive(Clone, Debug, PartialEq)]
pub struct StartValues {
    pub template: Template,
    /// Name of the airplane.
    pub name: String,
    /// Stem of the project file: the deck names begin with it.
    pub file_stem: String,
    pub span_m: f64,
    pub take_off_mass_kg: f64,
    /// Maximum continuous power [kW].
    pub power_kw: f64,
    /// Design speeds (equivalent air speed [km/h]).
    pub vc_kmh: f64,
    pub vd_kmh: f64,
    /// Flap speed; None: the template has no flaps.
    pub vf_kmh: Option<f64>,
    /// Limit manoeuvring load factors.
    pub n_positive: f64,
    pub n_negative: f64,
}

/// Values entered in place of those of [`StartValues::preset`]; None: the
/// value of the preset.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EnteredValues {
    pub power_kw: Option<f64>,
    pub vc_kmh: Option<f64>,
    pub vd_kmh: Option<f64>,
    pub vf_kmh: Option<f64>,
    pub n_positive: Option<f64>,
    pub n_negative: Option<f64>,
}

impl StartValues {
    /// With the entered values. Without an entered negative load factor that
    /// of the preset grows to the least one for the positive.
    pub fn with_entered(mut self, entered: &EnteredValues) -> Self {
        self.power_kw = entered.power_kw.unwrap_or(self.power_kw);
        self.vc_kmh = entered.vc_kmh.unwrap_or(self.vc_kmh);
        self.vd_kmh = entered.vd_kmh.unwrap_or(self.vd_kmh);
        self.vf_kmh = entered.vf_kmh.or(self.vf_kmh);
        self.n_positive = entered.n_positive.unwrap_or(self.n_positive);
        self.n_negative =
            (entered.n_negative).unwrap_or_else(|| self.n_negative.min(self.least_n_negative()));
        self
    }

    /// The values that follow from template, span and mass; name and file are
    /// still empty. At the span and mass of the template these are its values.
    pub fn preset(template: Template, span_m: f64, take_off_mass_kg: f64) -> Self {
        let project = template.project();
        let scale = Scale::new(template, span_m, take_off_mass_kg);
        let speed = |name: &str| {
            let of_template = project.speeds_kmh.get(name)?;
            Some(scale.apply(*of_template, Quantity::Speed))
        };
        let factor = |name: &str| project.load_factors.get(name).copied().unwrap_or(0.0);
        let mut values = Self {
            template,
            name: String::new(),
            file_stem: String::new(),
            span_m,
            take_off_mass_kg,
            power_kw: scale.apply(power_kw(project), Quantity::Power),
            vc_kmh: speed(speed_names::VC).unwrap_or(0.0),
            vd_kmh: speed(speed_names::VD).unwrap_or(0.0),
            vf_kmh: speed(speed_names::VF),
            n_positive: factor(load_factor_names::MANEUVER_POSITIVE),
            n_negative: factor(load_factor_names::MANEUVER_NEGATIVE),
        };
        values.n_positive = values.n_positive.max(values.least_n_positive());
        values.n_negative = values.n_negative.min(values.least_n_negative());
        values
    }

    /// Empty mass at the entered take-off mass [kg]; not above 0: the
    /// occupants alone are too heavy.
    pub fn empty_mass_kg(&self) -> f64 {
        let breakdown = self.template.project().mass_breakdown.as_ref();
        let scale = Scale::new(self.template, self.span_m, self.take_off_mass_kg);
        breakdown.map_or(0.0, |b| scale.apply(b.empty_mass_kg, Quantity::Mass))
    }

    /// Smallest positive load factor of the category at this mass (CS
    /// 23.337(a)), rounded up.
    pub fn least_n_positive(&self) -> f64 {
        let category = category(self.template.project());
        round_up(
            cs23::minimum_positive_load_factor(category, self.take_off_mass_kg),
            LOAD_FACTOR_DECIMALS,
        )
    }

    /// The negative load factor needed at least with `n_positive` (CS
    /// 23.337(b)), its magnitude rounded up.
    pub fn least_n_negative(&self) -> f64 {
        let category = category(self.template.project());
        let least = cs23::minimum_negative_load_factor_magnitude(category, self.n_positive);
        -round_up(least, LOAD_FACTOR_DECIMALS)
    }

    /// What is wrong with the entries; the path is the name of the field.
    pub fn problems(&self) -> Vec<InputError> {
        let mut problems = Vec::new();
        let mut add = |field: &str, message: String| problems.push(InputError::new(field, message));
        if self.name.trim().is_empty() {
            add("name", "Name fehlt".into());
        } else if let Some(c) = unwritable(&self.name) {
            add("name", format!("Zeichen {c:?} ist nicht möglich"));
        }
        if deck_stem(&self.file_stem).is_empty() {
            add("file_stem", "Dateiname fehlt".into());
        }
        let positive = [
            ("span_m", Some(self.span_m)),
            ("take_off_mass_kg", Some(self.take_off_mass_kg)),
            ("power_kw", Some(self.power_kw)),
            ("vc_kmh", Some(self.vc_kmh)),
            ("vd_kmh", Some(self.vd_kmh)),
            ("vf_kmh", self.vf_kmh),
        ];
        for (field, value) in positive {
            if value.is_some_and(|v| !(v.is_finite() && v > 0.0)) {
                add(field, "muss größer als 0 sein".into());
            }
        }
        let occupants = self.template.occupants_kg();
        if self.take_off_mass_kg > 0.0 && self.take_off_mass_kg <= occupants {
            let message = format!(
                "zu klein: die Insassen wiegen wie in der Vorlage {occupants} kg, für Leermasse, \
                 Gepäck und Kraftstoff bleibt nichts"
            );
            add("take_off_mass_kg", message);
        }
        let template_speeds = &self.template.project().speeds_kmh;
        if self.vf_kmh.is_some() && !template_speeds.contains_key(speed_names::VF) {
            add("vf_kmh", "die Vorlage hat keine Klappen".into());
        }
        if self.vd_kmh <= self.vc_kmh {
            add("vd_kmh", "VD muss größer als VC sein".into());
        }
        // "not at least": a value that is no number is refused too
        let least = self.least_n_positive();
        if !(self.n_positive.is_finite() && self.n_positive >= least) {
            let message = format!("kleiner als der Mindestwert {least} nach 23.337(a)");
            add("n_positive", message);
        } else {
            let least = self.least_n_negative();
            if !(self.n_negative.is_finite() && self.n_negative <= least) {
                let message = format!("muss nach 23.337(b) höchstens {least} sein");
                add("n_negative", message);
            }
        }
        problems
    }
}

/// Decimals of a proposed load factor.
const LOAD_FACTOR_DECIMALS: usize = 2;
/// Decimals of a speed [km/h].
const SPEED_DECIMALS: usize = 1;

/// Rounding noise that must not lift a value to the next step.
const ROUNDING_NOISE: f64 = 1e-9;

fn round_up(value: f64, decimals: usize) -> f64 {
    let step = 10f64.powi(-(decimals as i32));
    round_decimals(((value / step) - ROUNDING_NOISE).ceil() * step, decimals)
}

/// What a number of the project file is, for its scale.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// [m]
    Length,
    /// [cm]
    LengthCm,
    /// [m^2]
    Area,
    /// Fuel a tank holds [kg]: with the volume of the tank.
    TankVolume,
    /// Part of the airplane, baggage or fuel [kg]; not the people
    /// ([`OCCUPANT_ITEMS`]).
    Mass,
    /// Limit of the whole airplane [kg].
    TotalMass,
    /// Of a part [kg m^2]
    Inertia,
    /// [km/h]
    Speed,
    /// [kW]
    Power,
    /// Propeller speed [1/min]: the tip speed follows the air speed.
    RotationalSpeed,
    /// [N], at the same load factor.
    Force,
    /// [N m]
    Moment,
    /// Fitting [N/m]: same deflection in relation to the size.
    LinearStiffness,
    /// Actuator, hinge [N m/rad]: same angle under the load.
    AngularStiffness,
    /// Torsional stiffness GJ [N m^2]: same twist under the load.
    SectionStiffness,
    /// Angles, ratios, counts, load factors, plies, materials, altitudes.
    Unscaled,
}

impl Quantity {
    /// Decimals a scaled value is rounded to: lengths to the resolution of
    /// the cards, the others far below the accuracy of the scale.
    fn decimals(self) -> usize {
        match self {
            Self::Length | Self::Mass | Self::TotalMass | Self::Inertia => LENGTH_DECIMALS,
            Self::LengthCm | Self::TankVolume | Self::Power => 1,
            Self::Speed => SPEED_DECIMALS,
            Self::Area => 4,
            Self::RotationalSpeed
            | Self::Force
            | Self::Moment
            | Self::LinearStiffness
            | Self::AngularStiffness
            | Self::SectionStiffness => 0,
            Self::Unscaled => usize::MAX,
        }
    }
}

/// The quantity of every numeric key of the project file, keys separated by
/// blanks. A new key of the model fails the test `every_number_has_a_quantity`
/// until it is here.
pub const QUANTITIES: &[(Quantity, &str)] = &[
    (
        Quantity::Length,
        "ahead_of_hinge_m at axis_z_m chord_m crown_width_m diameter_m disc_x_m \
         dome_radius_m effective_wall_height_m flange_width_m half_width_m \
         height_m hinge_moment_per_pilot_force_m horizontal_force_at horn_arm_m \
         inner leading_edge_offset_m lower_m max_deflection_m outer \
         output_station_step_m root_chord_m root_leading_edge_x_m \
         root_leading_edge_z_m section_spacing_m station_m stations_m \
         tip_chord_m tip_ellipse_leading_edge_offset_m tip_ellipse_length_m \
         tip_leading_edge_offset_m upper_m vertical_force_at \
         vertical_tail_center_of_pressure_height_m width_m x_end_m x_m \
         x_start_m y_end_m y_m y_start_m z_above_m z_below_m z_m",
    ),
    (
        Quantity::LengthCm,
        "lower_cm lower_offset_cm offset_cm upper_cm upper_offset_cm",
    ),
    (
        Quantity::Area,
        "extended_drag_area_m2 known_area_m2 landing_gear_area_m2 other_area_m2 \
         reference_area_m2",
    ),
    (Quantity::TankVolume, "capacity_kg"),
    (Quantity::Mass, "empty_mass_kg fuel_kg loading_kg mass_kg"),
    (Quantity::TotalMass, "landing_mass_kg"),
    (Quantity::Inertia, "xx xy xz yy yz zz"),
    (
        Quantity::Speed,
        "above_speed_kmh speed speed_kmh speeds_kmh true_speed_kmh",
    ),
    (Quantity::Power, "power_kw shaft_power_kw takeoff_power_kw"),
    (
        Quantity::RotationalSpeed,
        "propeller_rpm takeoff_propeller_rpm",
    ),
    (
        Quantity::Force,
        "horizontal_force_n tail_load_n vertical_force_n",
    ),
    (Quantity::Moment, "stoppage_torque_n_m torsion_moment_n_m"),
    (
        Quantity::LinearStiffness,
        "main_fitting_stiffness_n_per_m rear_fitting_stiffness_n_per_m \
         stiffness_n_per_m",
    ),
    (
        Quantity::AngularStiffness,
        "actuator_stiffness_n_m_per_rad rotation_stiffness_n_m_per_rad",
    ),
    (Quantity::SectionStiffness, "min_torsional_stiffness_n_m2"),
    // altitudes too: the airplane flies in the same air
    (
        Quantity::Unscaled,
        "adhesive_kg_per_m2 alpha alpha_deg altitude_m angle_deg \
         areal_mass_kg_per_m2 axis_toe_deg bay_torque_fraction_main \
         bay_torque_fraction_rear beta blades braking_friction \
         canard_upwash_factor cant_deg cell_size_mm cg_chord_fraction \
         chord_diameter_ratio chord_pct chord_rows cl_max_clean cl_max_flaps \
         cl_min cm_slope_per_deg compression_1_mpa compression_2_mpa \
         compression_microstrain compressive_strength_mpa contour_points \
         core_thickness_max_mm core_thickness_min_mm core_thickness_step_mm \
         count cruise_altitude_m cylinders deflection_deg density_g_per_cm3 \
         density_kg_per_m3 density_power dihedral_deg downwash_factor \
         downwash_parameter drag_coefficient e1_mpa e2_mpa e_chordwise_per_cm2 e_in_plane_mpa \
         e_spanwise_per_cm2 e_through_thickness_mpa effective_angle_deg \
         efficiency elevator_effective_deg elevator_full_effective_deg factor \
         fin_aspect_ratio_factor flap_chord_pct flap_cm_slope_per_deg fraction \
         fuel_consumption_kg_per_kwh fuel_density_kg_per_m3 \
         fuselage_neutral_point_shift_mac_pct g12_mpa g_in_plane_mpa gap_pct \
         height_scale height_to_width hinge_spar_pct \
         honeycomb_wrinkling_coefficient horizontal_strips incidence_deg \
         induced_fraction installation_factor landing_inertia_load_factor largest_deg least_deg \
         lift_coefficient lift_slope_fraction_of_2pi lip_pct load_cases load_factor load_factors \
         lower_chord_pct lower_shape_factor mac_pct mass_cg_chord_fraction \
         material max_added_groups_per_zone max_consecutive_plies \
         max_differential_kpa max_evaluations max_iterations \
         max_operating_altitude_m max_plies_dropped_per_station \
         max_plies_per_group max_ply_drop max_search_iterations \
         min_thickness_mm min_web_spacing_pct min_wing_torsion_bending_ratio \
         min_wing_torsion_frequency_hz neutral_point_chord_fraction \
         normal_angle_rad nu12 number offset_pct oswald_factor overlap_pct \
         pitch_diameter_ratio pitch_gyration_ratio ply_drop_spacing_plies \
         ply_thickness_mm pressure_only_factor profile_cm_half \
         propeller_efficiency radius_ratio reserve_min reynolds_number \
         rolling_friction rudder_chord_pct rudder_limit_deg safety_factor \
         search_mode shear_12_mpa shear_center_chord_fraction \
         shear_modulus_per_cm2 shear_modulus_xz_mpa shear_modulus_yz_mpa \
         shear_strength_xz_mpa shear_strength_yz_mpa shell \
         sigma_allowable_per_cm2 skin_angles_deg skin_points slender_elements \
         spar_position_range_pct sweep_deg tau_allowable_per_cm2 temperature_c \
         tension_1_mpa tension_2_mpa tension_microstrain thickness_distribution \
         thickness_mm thickness_ratio tip_fin_strips toe_in_deg \
         trailing_edge_down_deg trailing_edge_up_deg tube_elements \
         up_to_altitude_m upper_chord_pct upper_shape_factor value volume_use \
         web_control_surface_clearance_pct web_position_step_pct width_scale \
         windmilling_drag_thrust_ratio wing_strips x x_max x_min x_pct y y_pct \
         yaw_gyration_ratio zero_lift",
    ),
];

/// The quantity of a key; None: not in [`QUANTITIES`].
pub fn quantity(key: &str) -> Option<Quantity> {
    (QUANTITIES.iter())
        .find(|(_, keys)| keys.split_whitespace().any(|k| k == key))
        .map(|(quantity, _)| *quantity)
}

/// The mass items of the templates that are people; every other payload item
/// is baggage. A mirrored item is one person per side.
pub const OCCUPANT_ITEMS: [&str; 5] = [
    "occupants",
    "pilot",
    "passenger",
    "front_passenger",
    "rear_occupants",
];

/// Mass of the people in a mass case [kg].
fn occupants_kg(project: &Project, case: &MassCase) -> f64 {
    let items = project.mass_breakdown.iter().flat_map(|b| &b.items);
    items
        .filter(|item| OCCUPANT_ITEMS.contains(&item.name.as_str()))
        .filter_map(|item| {
            let mass = case.loading_kg.get(&item.name)?;
            Some(mass * if item.mirrored { 2.0 } else { 1.0 })
        })
        .sum()
}

/// Tables whose keys are names of the user: the quantity is that of the table.
const NAMED_VALUES: [&str; 3] = ["speeds_kmh", "load_factors", "loading_kg"];

/// Ratios of the new airplane to the template.
#[derive(Clone, Copy, Debug)]
struct Scale {
    length: f64,
    /// Take-off mass.
    mass: f64,
    /// All masses but the occupants. The mass case that reaches the take-off
    /// mass first sets it; the other cases may stay below. Not above 0: the
    /// occupants alone weigh the take-off mass.
    other_mass: f64,
}

impl Scale {
    fn new(template: Template, span_m: f64, take_off_mass_kg: f64) -> Self {
        Self {
            length: span_m / template.span_m(),
            mass: take_off_mass_kg / template.take_off_mass_kg(),
            other_mass: (template.project().mass_cases.iter())
                .map(|case| {
                    let occupants = occupants_kg(template.project(), case);
                    (take_off_mass_kg - occupants) / (case.mass_kg - occupants)
                })
                .fold(f64::INFINITY, f64::min),
        }
    }

    fn factor(&self, quantity: Quantity) -> f64 {
        let (s, m) = (self.length, self.mass);
        let speed = (m / (s * s)).sqrt();
        match quantity {
            Quantity::Length | Quantity::LengthCm => s,
            Quantity::Area => s * s,
            Quantity::TankVolume => s * s * s,
            Quantity::Mass => self.other_mass,
            Quantity::TotalMass | Quantity::Force => m,
            Quantity::Inertia => self.other_mass * s * s,
            Quantity::SectionStiffness => m * s * s,
            Quantity::Speed => speed,
            Quantity::Power => m * speed,
            Quantity::RotationalSpeed => speed / s,
            Quantity::Moment | Quantity::AngularStiffness => m * s,
            Quantity::LinearStiffness => m / s,
            Quantity::Unscaled => 1.0,
        }
    }

    /// The scaled value, rounded; a value that stays is not rounded, one that
    /// is not 0 does not become 0.
    fn apply(&self, value: f64, quantity: Quantity) -> f64 {
        let factor = self.factor(quantity);
        if factor == 1.0 || value == 0.0 {
            return value;
        }
        let decimals = quantity.decimals();
        let rounded = round_decimals(value * factor, decimals);
        if rounded == 0.0 {
            return round_decimals(10f64.powi(-(decimals as i32)), decimals).copysign(value);
        }
        rounded
    }

    /// Scales every number below `value`, which stands at `key`.
    fn apply_below(&self, value: &mut Value, key: &str) -> Result<(), InputError> {
        match value {
            Value::Number(number) => {
                let quantity =
                    quantity(key).ok_or_else(|| InputError::new(key, "Größe nicht zugeordnet"))?;
                if quantity != Quantity::Unscaled {
                    let scaled = self.apply(number.as_f64().unwrap_or_default(), quantity);
                    *value = Value::from(scaled);
                }
            }
            Value::Array(items) => {
                for item in items {
                    self.apply_below(item, key)?;
                }
            }
            Value::Object(fields) => {
                for (name, field) in fields.iter_mut() {
                    let inner = if NAMED_VALUES.contains(&key) {
                        key
                    } else {
                        name
                    };
                    self.apply_below(field, inner)?;
                }
            }
            _ => {}
        }
        Ok(())
    }
}

/// Note of a scaled value.
pub fn scaled_note(template: Template) -> String {
    format!(
        "skaliert aus Vorlage „{}“, Annahme",
        template.project().name
    )
}

/// Note of the people, whose masses stay.
fn occupant_note(template: Template) -> String {
    format!(
        "Masse wie in der Vorlage „{}“, Lage skaliert, Annahme",
        template.project().name
    )
}

/// A note that names positions of the template beside a value that stays.
const NOTE_WITH_POSITIONS: &str = "canard_upwash_note";
/// References of the notes and labels of the examples to their documents.
const TEMPLATE_REFERENCES: [&str; 2] = [" (SOURCES.md)", ", as in examples/legacy"];
/// Remark at the label of a stack that the optimizer sized: for the loads of
/// the template.
const OPTIMIZED_REMARK: &str = " (optimiert)";
/// Fuselage station of the original [in] in the label of a frame.
const STATION_REMARK: &str = " FS ";

fn is_note(key: &str) -> bool {
    key == "source" || key == "note" || key.ends_with("_note")
}

/// A label without what holds only for the template.
fn general_label(label: &str) -> String {
    let mut text = label.replace(OPTIMIZED_REMARK, "");
    if let Some((before, station)) = text.split_once(STATION_REMARK) {
        if station.parse::<f64>().is_ok() {
            text = before.to_string();
        }
    }
    // a remark with a citation: "Haube (... [POH] S. I-7)"
    if let Some((before, remark)) = text.split_once(" (") {
        if remark.contains('[') {
            text = before.to_string();
        }
    }
    text
}

/// Replaces the sources of scaled values and takes the references to the
/// documents of the example out of the other notes.
fn replace_sources(value: &mut Value, note: &str) {
    match value {
        Value::Array(items) => items.iter_mut().for_each(|v| replace_sources(v, note)),
        Value::Object(fields) => {
            if has_scaled_number(fields) && (fields.keys().any(|key| is_note(key))) {
                fields.retain(|key, _| !is_note(key));
                fields.insert("note".into(), note.into());
            }
            for (key, field) in fields.iter_mut() {
                match field {
                    Value::String(text) if key == NOTE_WITH_POSITIONS => {
                        *text = note.to_string();
                    }
                    Value::String(text) if is_note(key) => {
                        for reference in TEMPLATE_REFERENCES {
                            *text = text.replace(reference, "");
                        }
                    }
                    Value::String(text) if key == "label" => *text = general_label(text),
                    _ => replace_sources(field, note),
                }
            }
        }
        _ => {}
    }
}

/// Has the object itself a number that depends on the size?
fn has_scaled_number(fields: &Map<String, Value>) -> bool {
    fields.iter().any(|(key, value)| {
        value.as_f64().is_some_and(|number| number != 0.0)
            && quantity(key).is_some_and(|q| q != Quantity::Unscaled)
    })
}

/// The new project. An error names a field of the start form or, if the
/// scaled project breaks a rule of the file, its path there. The loads are
/// not computed here: that is the build of the project.
pub fn create(values: &StartValues) -> Result<Project, InputErrors> {
    let problems = values.problems();
    if !problems.is_empty() {
        return Err(InputErrors(problems));
    }
    let template = values.template.project();
    let scale = Scale::new(values.template, values.span_m, values.take_off_mass_kg);
    let mut project = template.clone();
    project.polar_cache = PolarCache::default();
    // measured on another airplane; its shares of the drag stay as assumption
    if project.aerodynamics.drag_measurements.take().is_some() {
        if let Some(penalty) = &mut project.aerodynamics.drag_penalty {
            penalty.note = Some(scaled_note(values.template));
        }
    }
    let mut value = serde_json::to_value(&project).expect("project serializes");
    let failed = |error| InputErrors(vec![error]);
    scale.apply_below(&mut value, "").map_err(failed)?;
    replace_sources(&mut value, &scaled_note(values.template));
    let mut project: Project = serde_json::from_value(value)
        .map_err(|e| failed(InputError::new("(document)", e.to_string())))?;

    project.name = values.name.trim().to_string();
    project.description = description(values);
    for case in &mut project.mass_cases {
        // the titles of the examples describe their loading in numbers
        case.title = None;
    }
    set_masses(&mut project, values, &scale);
    set_names(&mut project, values, template);
    set_speeds(&mut project, values, template, &scale);
    set_power(&mut project, values.power_kw);
    align_stations(&mut project, template);
    // schema, rules and the derived fuselage segments
    let project = super::from_json(&super::to_json(&project))?;
    parts_fit_empty_mass(&project).map_err(failed)?;
    Ok(project)
}

/// Aerodynamic centre of a surface without an own value [chord]: thin-airfoil
/// theory. It moves no mass of [`parts_fit_empty_mass`].
const NEUTRAL_POINT_FRACTION: f64 = 0.25;

/// The finish grows with the area and not with the masses: at a small mass on
/// a large span nothing may be left of the empty mass for the fuselage.
fn parts_fit_empty_mass(project: &Project) -> Result<(), InputError> {
    let derived = derive(project, NEUTRAL_POINT_FRACTION);
    let Some(report) = breakdown(project, &derived) else {
        return Ok(());
    };
    if report.fuselage_structure_kg > 0.0 {
        return Ok(());
    }
    let message = format!(
        "zu klein für diese Spannweite: neben den Insassen bleiben {:.1} kg Leermasse, die \
         skalierten Teile und der Lack wiegen {:.1} kg",
        report.empty_mass_kg, report.modelled_empty_kg
    );
    Err(InputError::new("take_off_mass_kg", message))
}

/// The first character of a name that the header of the decks cannot hold.
fn unwritable(name: &str) -> Option<char> {
    let bytes = crate::encoding::encode_cp850_lossy(name);
    (name.chars().zip(bytes))
        .find(|&(c, byte)| c.is_control() || (byte == b'?' && c != '?'))
        .map(|(c, _)| c)
}

/// The description stands in the header of every deck: only characters of its
/// encoding.
fn description(values: &StartValues) -> Vec<String> {
    vec![
        format!(
            "Startwerte skaliert aus der Vorlage \"{}\" auf {} m Spannweite und {} kg Abflugmasse.",
            values.template.project().name,
            values.span_m,
            values.take_off_mass_kg
        ),
        "Alle Maße, Massen, Zuladungen, Geschwindigkeiten und Steifigkeiten sind Annahmen und \
         zu ersetzen; die Insassen wiegen so viel wie in der Vorlage."
            .into(),
        "Die Lagenzahlen sind die der Vorlage und für die neue Größe nicht nachgewiesen.".into(),
    ]
}

/// The start of the deck names: letters, digits, "_" and "-" of the file stem.
fn deck_stem(file_stem: &str) -> String {
    (file_stem.trim().chars())
        .map(|c| match c {
            'a'..='z' | 'A'..='Z' | '0'..='9' | '-' => c.to_ascii_uppercase(),
            _ => '_',
        })
        .collect()
}

/// Deck names and titles from the file name and the name of the airplane; the
/// deck names keep what the template adds to that of the wing.
fn set_names(project: &mut Project, values: &StartValues, template: &Project) {
    let stem = deck_stem(&values.file_stem);
    let old_stem = template.components.wing.deck_name.as_str();
    let deck_name = |old: &str| match old.strip_prefix(old_stem) {
        Some(suffix) => format!("{stem}{suffix}"),
        None => format!("{stem}_{old}"),
    };
    let title = |part: &str| {
        let room = PLANFORM_TITLE_LENGTH - part.len() - 1;
        let name = fitted_title(&values.name, room);
        format!("{name} {part}")
    };
    let components = &mut project.components;
    components.wing.deck_name = stem.clone();
    components.wing.title = fitted_title(&values.name, PLANFORM_TITLE_LENGTH);
    if let Some(tail) = &mut components.horizontal_tail {
        tail.deck_name = deck_name(&tail.deck_name);
        tail.title = title(match tail.role {
            HorizontalSurfaceRole::Canard => "Canard",
            _ => "HLW",
        });
    }
    if let Some(fin) = &mut components.vertical_tail {
        fin.deck_name = fin.deck_name.as_deref().map(deck_name);
        fin.title = fin.title.as_ref().map(|_| title("SLW"));
    }
    let structure = (components.fuselage.as_mut()).and_then(|f| f.structure.as_mut());
    if let Some(structure) = structure {
        structure.deck_name_stem = structure.deck_name_stem.as_deref().map(deck_name);
    }
}

/// Masses of the people from the template; the total of every mass case is
/// again the sum of its parts, the largest one the entered take-off mass.
fn set_masses(project: &mut Project, values: &StartValues, scale: &Scale) {
    let template = values.template.project();
    let old_items = template.mass_breakdown.iter().flat_map(|b| &b.items);
    let new_items = project.mass_breakdown.iter_mut().flat_map(|b| &mut b.items);
    for (new, old) in new_items.zip(old_items) {
        if OCCUPANT_ITEMS.contains(&old.name.as_str()) {
            new.mass_kg = old.mass_kg;
            new.note = Some(occupant_note(values.template));
        }
    }
    for (new, old) in project.mass_cases.iter_mut().zip(&template.mass_cases) {
        for name in OCCUPANT_ITEMS {
            if let Some(&mass) = old.loading_kg.get(name) {
                new.loading_kg.insert(name.into(), mass);
            }
        }
    }
    // the limits belong to the total mass, not to its parts
    if let (Some(CgLimits::ByMass(new)), Some(CgLimits::ByMass(old))) =
        (&mut project.cg_limits, &template.cg_limits)
    {
        for (new, old) in new.iter_mut().zip(old) {
            new.mass_kg = scale.apply(old.mass_kg, Quantity::TotalMass);
        }
    }
    if scale.mass == 1.0 {
        return;
    }
    let sums: Vec<f64> = (project.mass_cases.iter())
        .map(|case| mass_case_sum_kg(project, case).unwrap_or(case.mass_kg))
        .collect();
    // the empty mass takes the rounding of the parts
    let rounding = values.take_off_mass_kg - sums.iter().copied().fold(0.0, f64::max);
    if let Some(breakdown) = &mut project.mass_breakdown {
        let empty_mass = breakdown.empty_mass_kg + rounding;
        breakdown.empty_mass_kg = round_decimals(empty_mass, LENGTH_DECIMALS);
    }
    for (case, sum) in project.mass_cases.iter_mut().zip(sums) {
        case.mass_kg = round_decimals(sum + rounding, LENGTH_DECIMALS);
    }
}

/// Speeds and load factors of the start form. VA >= VS sqrt(n) (CS
/// 23.335(c)(1)): it follows the wing loading and the load factor.
fn set_speeds(project: &mut Project, values: &StartValues, template: &Project, scale: &Scale) {
    let speeds = [
        (speed_names::VC, Some(values.vc_kmh)),
        (speed_names::VD, Some(values.vd_kmh)),
        (speed_names::VF, values.vf_kmh),
    ];
    for (name, speed) in speeds {
        if let (Some(entry), Some(speed)) = (project.speeds_kmh.get_mut(name), speed) {
            *entry = speed;
        }
    }
    let old_n = template
        .load_factors
        .get(load_factor_names::MANEUVER_POSITIVE);
    let load_factor_ratio = old_n.map_or(1.0, |old| values.n_positive / old);
    let mut largest_va: f64 = 0.0;
    for (case, old_case) in project.mass_cases.iter_mut().zip(&template.mass_cases) {
        let entry = case.speeds_kmh.get_mut(speed_names::VA);
        let (Some(va), Some(&old)) = (entry, old_case.speeds_kmh.get(speed_names::VA)) else {
            continue;
        };
        // stalling speed of the case: sqrt(mass / area)
        let mass_ratio = case.mass_kg / old_case.mass_kg;
        let factor = mass_ratio.sqrt() / scale.length * load_factor_ratio.sqrt();
        *va = if factor == 1.0 {
            old
        } else {
            round_up(old * factor, SPEED_DECIMALS)
        };
        largest_va = largest_va.max(*va);
    }
    let regulation = project.load_cases.regulation.as_mut();
    if let Some(flap) = regulation.and_then(|r| r.wing.high_speed_flap.as_mut()) {
        // the generator refuses a limit below VA
        flap.above_speed_kmh = flap.above_speed_kmh.max(largest_va);
    }
    for (name, n) in [
        (load_factor_names::MANEUVER_POSITIVE, values.n_positive),
        (load_factor_names::MANEUVER_NEGATIVE, values.n_negative),
    ] {
        project.load_factors.insert(name.into(), n);
    }
}

fn engine(project: &mut Project) -> Option<&mut EngineInput> {
    project.load_cases.regulation.as_mut()?.engine.as_mut()
}

fn power_kw(project: &Project) -> f64 {
    let engine = (project.load_cases.regulation.as_ref()).and_then(|r| r.engine.as_ref());
    engine.map_or(0.0, |e| e.power_kw)
}

/// The entered continuous power; the take-off power keeps its ratio to it.
fn set_power(project: &mut Project, power_kw: f64) {
    if let Some(engine) = engine(project) {
        let ratio = power_kw / engine.power_kw;
        engine.power_kw = power_kw;
        if let Some(take_off) = &mut engine.takeoff_power_kw {
            let decimals = Quantity::Power.decimals();
            *take_off = round_decimals(*take_off * ratio, decimals).max(power_kw);
        }
    }
}

/// Guard of [`super::sweep`]'s output stations: a station that falls on the
/// tip within this share of a step is not counted.
const STATION_NOISE: f64 = 1e-6;

/// The cross-sections of a surface lie just behind its output stations, one
/// each: the deflection needs them all. Rounding the step moves the outer
/// stations by several millimetres, so the cross-sections follow the new
/// step, and the step keeps the number of stations.
fn align_stations(project: &mut Project, template: &Project) {
    let (new, old) = (&mut project.components, &template.components);
    align_surface(
        &mut new.wing.output_station_step_m,
        &mut new.wing.structure,
        half_span_m(&new.wing.planform),
        (
            old.wing.output_station_step_m,
            half_span_m(&old.wing.planform),
        ),
        &old.wing.structure,
    );
    if let (Some(new), Some(old)) = (&mut new.horizontal_tail, &old.horizontal_tail) {
        align_surface(
            &mut new.output_station_step_m,
            &mut new.structure,
            half_span_m(&new.planform),
            (old.output_station_step_m, half_span_m(&old.planform)),
            &old.structure,
        );
    }
    if let (Some(new), Some(old)) = (&mut new.vertical_tail, &old.vertical_tail) {
        if let (Some(step), Some(old_step)) =
            (&mut new.output_station_step_m, old.output_station_step_m)
        {
            align_surface(
                step,
                &mut new.structure,
                new.height_m,
                (old_step, old.height_m),
                &old.structure,
            );
        }
    }
}

fn half_span_m(planform: &crate::input::json::WingGeometry) -> f64 {
    planform.chord.last().map_or(0.0, |tip| tip.y_m)
}

/// [`align_stations`] of one surface; `(old_step, old_span)` and
/// `old_structure` are those of the template.
fn align_surface(
    step: &mut f64,
    structure: &mut [Step],
    span: f64,
    (old_step, old_span): (f64, f64),
    old_structure: &[Step],
) {
    if span == old_span {
        return;
    }
    // steps between two tips: count * step < span <= (count + 1) * step
    let count = (old_span / old_step - STATION_NOISE).floor();
    if (count + 1.0) * *step < span {
        *step = round_up(span / (count + 1.0), LENGTH_DECIMALS);
    }
    let smallest = 10f64.powi(-(LENGTH_DECIMALS as i32));
    for (new, old) in structure.iter_mut().zip(old_structure) {
        let (Step::WingSections(new), Step::WingSections(old)) = (new, old) else {
            continue;
        };
        for (y, &old_y) in new.stations_m.iter_mut().zip(&old.stations_m) {
            let index = (old_y / old_step + STATION_NOISE).floor();
            let behind = (old_y - index * old_step) * (span / old_span);
            *y = round_decimals(index * *step + behind.max(smallest), LENGTH_DECIMALS);
        }
    }
}
