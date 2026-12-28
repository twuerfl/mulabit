//! Material library and lay-ups: plies, cores, stacks, zones and the
//! crippling curves.

use super::*;
use crate::buckling::sandwich::{FaceSupport, HoneycombDepth};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// The shared material library.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MaterialLibrary {
    /// Force unit of the moduli and allowables (per cm^2).
    #[serde(default)]
    pub force_unit: ForceUnit,
    /// The materials; number k (1-based) in the shells is entry k. The
    /// first one is the reference modulus of the printed bending stresses.
    pub items: Vec<LibraryMaterial>,
}

/// A material of the library (card SCHI).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LibraryMaterial {
    /// Name (at most 35 characters).
    pub name: String,
    /// Spanwise Young's modulus [force unit/cm^2].
    pub e_spanwise_per_cm2: f64,
    /// Chordwise Young's modulus [force unit/cm^2].
    pub e_chordwise_per_cm2: f64,
    /// Shear modulus [force unit/cm^2].
    pub shear_modulus_per_cm2: f64,
    /// Density [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Allowable normal stress (design value without safety factor) [force
    /// unit/cm^2].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigma_allowable_per_cm2: Option<f64>,
    /// Allowable shear stress [force unit/cm^2].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tau_allowable_per_cm2: Option<f64>,
}

/// Empirical crippling curve of a material class in the
/// non-dimensional form of MIL-HDBK-17-3F §5.7.2.3, Eq. 5.7.2.3(a):
/// y = (F_cc/F_cu)(E_xc/Ē) = alpha x^-beta with x = (b/t)(Ē/E_xc)
/// sqrt(F_cu/sqrt(E_xc E_yc)), per plate element by edge condition
/// (docs/BUCKLING.md "Crippling"). Absent coefficients: crippling is
/// not evaluated.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CripplingCurve {
    /// Name (referenced by `CapProfile.crippling_curve`).
    pub name: String,
    /// Source of the coefficients (document, section, figure, how read).
    pub source: String,
    /// Elements with one free edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub one_edge_free: Option<CripplingCoefficients>,
    /// Elements supported on both edges.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub no_edge_free: Option<CripplingCoefficients>,
    /// Free text (material class of the data, scope).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Coefficients of one crippling curve y = alpha x^-beta (non-dimensional,
/// [`CripplingCurve`]) and the x range of its data.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CripplingCoefficients {
    /// Factor alpha [-].
    pub alpha: f64,
    /// Exponent beta [-].
    pub beta: f64,
    /// Smallest x of the data [-] (below: F_cc limited to F_cu).
    pub x_min: f64,
    /// Largest x of the data [-] (above: extrapolated, with a note).
    pub x_max: f64,
}

/// Ply materials, core materials and named stacks (classical lamination
/// theory, [`crate::laminate`]). Moduli and strengths in MPa. The names
/// are the stable ids (stacks and zones refer to them); the same structure
/// can serve as an external library file whose entries are copied into a
/// project (with `source` noting the origin).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Laminates {
    /// Ply materials (unidirectional tape, fabric).
    #[serde(default)]
    pub ply_materials: Vec<PlyMaterial>,
    /// Sandwich core materials (foam, honeycomb).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub core_materials: Vec<CoreMaterial>,
    /// Named stacks, reusable by several zones.
    #[serde(default)]
    pub stacks: Vec<Stack>,
    /// Empirical crippling curves (cap profiles).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub crippling_curves: Vec<CripplingCurve>,
    /// Named cross-sections of caps and frames, each used by any number of
    /// sill longerons (`cutouts[].sill_longeron.profile_name`) and fuselage
    /// frames (`frames[].profile_name`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub profiles: Vec<SectionProfile>,
}

/// A cross-section, defined once and assigned to sill longerons and fuselage
/// frames. At a sill longeron the width on the wall and the lay-up of the wall
/// element belong to the longeron (`width_m`, `zone`); a frame takes both from
/// here.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SectionProfile {
    /// Name (unique; referenced by `profile_name` of a sill longeron or a
    /// frame).
    pub name: String,
    /// Display name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// The cross-section.
    pub profile: CapProfile,
    /// Frames only: width of the element on the skin, along the fuselage [m].
    /// Required once a frame uses the profile.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_m: Option<f64>,
    /// Frames only: stack of the element on the skin, direction 1 around the
    /// fuselage; without `flange_stack` also of the other elements. Required
    /// once a frame uses the profile.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stack: Option<String>,
    /// Source or reasoning.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Form of a ply material.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PlyForm {
    /// Unidirectional tape (1 = fibre direction).
    Unidirectional,
    /// Woven fabric (1 = warp, 2 = weft).
    Fabric,
    /// Solid wood (1 = grain direction, 2 = across the grain); the ply
    /// thickness is a lamina of the board (library: 1 mm, so the count is
    /// the thickness in mm). Values per H. Winter, see library/README.md.
    SolidWood,
    /// Aircraft plywood, homogenized sheet (1 = face grain, 2 = across the
    /// face grain; the ply thickness is the sheet thickness).
    Plywood,
}

impl PlyForm {
    /// All forms in display order.
    pub const ALL: [PlyForm; 4] = [
        PlyForm::Unidirectional,
        PlyForm::Fabric,
        PlyForm::SolidWood,
        PlyForm::Plywood,
    ];

    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            PlyForm::Unidirectional => "UD",
            PlyForm::Fabric => "Gewebe",
            PlyForm::SolidWood => "Vollholz",
            PlyForm::Plywood => "Sperrholz",
        }
    }

    /// Is the form a wood product (solid wood or plywood)?
    pub fn is_wood(self) -> bool {
        matches!(self, PlyForm::SolidWood | PlyForm::Plywood)
    }
}

/// A ply material: cured ply properties in its material axes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlyMaterial {
    /// Name used by stacks (at most 24 characters: the generated SCHI name
    /// appends the orientation).
    pub name: String,
    /// Description (product, source of the values).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Where the entry came from (e.g. "library:<file>#<name>" when it was
    /// imported from a material/stack library); absent: entered here.
    /// Informational; the project stays self-contained.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Unidirectional or fabric.
    pub form: PlyForm,
    /// Young's modulus along 1 [MPa].
    pub e1_mpa: f64,
    /// Young's modulus along 2 [MPa].
    pub e2_mpa: f64,
    /// In-plane shear modulus [MPa].
    pub g12_mpa: f64,
    /// Major Poisson's ratio nu12 [-].
    pub nu12: f64,
    /// Density of the cured ply [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Cured ply thickness [mm].
    pub ply_thickness_mm: f64,
    /// Design strengths (allowables without safety factor) [MPa].
    pub strength: PlyStrengths,
    /// No-growth strain of the damage-tolerance check; absent: no value
    /// known. Holds in every condition.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub no_growth_strain: Option<NoGrowthStrain>,
    /// Values in other conditions; the values above are those of "rt_dry".
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conditions: Vec<PlyCondition>,
}

/// No-growth strain: fibre strain at LIMIT load (magnitudes) [1e-6] below
/// which a damage that may stay undetected does not grow under repeated
/// loads. Used by the damage-tolerance check of the zones marked `pse`
/// only, without safety factor ([`super::damage_tolerance`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoGrowthStrain {
    /// Tension [1e-6].
    pub tension_microstrain: f64,
    /// Compression [1e-6].
    pub compression_microstrain: f64,
}

/// Ply strengths in the material axes (magnitudes) [MPa].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlyStrengths {
    /// Tension along 1 (X_t) [MPa].
    pub tension_1_mpa: f64,
    /// Compression along 1 (X_c) [MPa].
    pub compression_1_mpa: f64,
    /// Tension along 2 (Y_t) [MPa].
    pub tension_2_mpa: f64,
    /// Compression along 2 (Y_c) [MPa].
    pub compression_2_mpa: f64,
    /// In-plane shear (S) [MPa].
    pub shear_12_mpa: f64,
}

/// Kind of a core material.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CoreKind {
    Foam,
    Honeycomb,
}

/// A sandwich core material.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CoreMaterial {
    /// Name used by stacks (at most 35 characters).
    pub name: String,
    /// Description (product, source of the values).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Where the entry came from (e.g. "library:<file>#<name>" when it was
    /// imported from a material/stack library); absent: entered here.
    /// Informational; the project stays self-contained.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Foam or honeycomb.
    pub kind: CoreKind,
    /// Density [kg/m^3].
    pub density_kg_per_m3: f64,
    /// Adhesive between the core and one face [kg/m^2]; counted on both sides
    /// of the core. The film lies inside the surface of the core: it adds
    /// mass, no thickness. Absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub adhesive_kg_per_m2: Option<f64>,
    /// Transverse shear modulus G_xz [MPa], x = ribbon direction of a
    /// honeycomb (L); the angle of the core layer turns it in the stack.
    pub shear_modulus_xz_mpa: f64,
    /// Transverse shear modulus G_yz [MPa], across the ribbon (W).
    pub shear_modulus_yz_mpa: f64,
    /// In-plane Young's modulus [MPa] (foam: its modulus; honeycomb: about
    /// 0); absent: 0.
    #[serde(default)]
    pub e_in_plane_mpa: f64,
    /// In-plane shear modulus [MPa]; absent: 0.
    #[serde(default)]
    pub g_in_plane_mpa: f64,
    /// Transverse shear strength [MPa] along the ribbon of a honeycomb (L,
    /// tau_xz); absent: the value across it (isotropic foam, or only the
    /// weaker value known).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_strength_xz_mpa: Option<f64>,
    /// Transverse shear strength [MPa] across the ribbon (W, tau_yz), the
    /// weaker direction; give it together with `compressive_strength_mpa`.
    /// The single value `shear_strength_mpa` of older files is read as this one
    /// ([`read_former_core_fields`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_strength_yz_mpa: Option<f64>,
    /// Factors on both shear strengths over the thickness of the core layer,
    /// rising thickness (honeycomb: thick cores carry less shear stress than
    /// the tested one); linear between, constant beyond the entries; empty: 1.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub shear_strength_thickness_factors: Vec<CoreThicknessFactor>,
    /// Compressive strength [MPa] (also the normal allowable of the
    /// generated SCHI material).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub compressive_strength_mpa: Option<f64>,
    /// Through-thickness (stabilizing) compression modulus E_z [MPa] for
    /// the face-wrinkling check; absent: foam 2 (1 + 1/3) G (isotropic
    /// foam), honeycomb not evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub e_through_thickness_mpa: Option<f64>,
    /// Honeycomb cell size (inscribed circle) [mm] for the intracell
    /// dimpling check; absent: not evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell_size_mm: Option<f64>,
    /// Values in other conditions; the values above are those of "rt_dry".
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conditions: Vec<CoreCondition>,
}

/// Rename the single core shear strength of older project and library files,
/// `shear_strength_mpa`, to `shear_strength_yz_mpa` (the weaker direction, so
/// the value stays on the safe side) before the schema check. `laminates` is
/// the object that holds `core_materials`. A file that has both names keeps
/// them and is rejected by the schema.
pub(crate) fn read_former_core_fields(laminates: &mut serde_json::Value) {
    fn rename(set: &mut serde_json::Value) {
        let Some(fields) = set.as_object_mut() else {
            return;
        };
        if !fields.contains_key("shear_strength_yz_mpa") {
            if let Some(value) = fields.remove("shear_strength_mpa") {
                fields.insert("shear_strength_yz_mpa".into(), value);
            }
        }
    }
    let cores = laminates
        .get_mut("core_materials")
        .and_then(serde_json::Value::as_array_mut);
    for core in cores.into_iter().flatten() {
        rename(core);
        let sets = core
            .get_mut("conditions")
            .and_then(serde_json::Value::as_array_mut);
        for set in sets.into_iter().flatten() {
            rename(set);
        }
    }
}

/// Transverse shear strength of a core of another thickness than the tested
/// one, as a factor on the entered strengths (both directions, every data set).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CoreThicknessFactor {
    /// Thickness of one core layer [mm].
    pub thickness_mm: f64,
    /// Shear strength relative to the entered value [-].
    pub factor: f64,
}

impl CoreMaterial {
    /// Factor on the shear strengths of a core layer of this thickness [-]:
    /// linear between the entries of `shear_strength_thickness_factors`,
    /// constant beyond them; 1 without entries.
    pub fn shear_strength_factor(&self, thickness_mm: f64) -> f64 {
        let table = &self.shear_strength_thickness_factors;
        let Some(above) = table.iter().position(|e| e.thickness_mm >= thickness_mm) else {
            return table.last().map_or(1.0, |e| e.factor);
        };
        if above == 0 {
            return table[0].factor;
        }
        let (a, b) = (table[above - 1], table[above]);
        let share = (thickness_mm - a.thickness_mm) / (b.thickness_mm - a.thickness_mm);
        a.factor + share * (b.factor - a.factor)
    }

    /// Through-thickness modulus E_c [MPa] of the wrinkling check: the entered
    /// one, for a foam without it 2 (1 + nu) G with
    /// [`crate::buckling::sandwich::FOAM_POISSON`]. None: a honeycomb without
    /// it.
    pub fn through_thickness_modulus_mpa(&self) -> Option<f64> {
        let shear = self.shear_modulus_xz_mpa.min(self.shear_modulus_yz_mpa);
        self.e_through_thickness_mpa.or(match self.kind {
            CoreKind::Foam => Some(2.0 * (1.0 + crate::buckling::sandwich::FOAM_POISSON) * shear),
            CoreKind::Honeycomb => None,
        })
    }

    /// This core as the support of a face in wrinkling: shear moduli `shear_mpa`
    /// in the laminate axes, `thickness_mm` between the two faces it supports,
    /// `honeycomb_coefficient` of
    /// `buckling.honeycomb_wrinkling_coefficient`. A honeycomb is told from a
    /// foam by `kind`; only with a honeycomb the thickness counts. None:
    /// without a through-thickness modulus.
    pub(crate) fn face_support(
        &self,
        shear_mpa: [f64; 3],
        thickness_mm: f64,
        honeycomb_coefficient: f64,
    ) -> Option<FaceSupport> {
        Some(FaceSupport {
            modulus_mpa: self.through_thickness_modulus_mpa()?,
            shear_mpa,
            honeycomb: match self.kind {
                CoreKind::Honeycomb => Some(HoneycombDepth {
                    coefficient: honeycomb_coefficient,
                    thickness_mm,
                }),
                CoreKind::Foam => None,
            },
        })
    }

    /// Transverse shear strengths [L, W] = [tau_xz, tau_yz] [MPa].
    pub fn shear_strengths_mpa(&self) -> Option<[f64; 2]> {
        let across = self.shear_strength_yz_mpa?;
        Some([self.shear_strength_xz_mpa.unwrap_or(across), across])
    }

    /// Smallest transverse shear strength of all directions [MPa]: governs
    /// where the shear acts in every direction or the direction is unknown.
    pub fn smallest_shear_strength_mpa(&self) -> Option<f64> {
        self.shear_strengths_mpa().map(|[l, w]| l.min(w))
    }
}

/// A named stack: the layers from the outside to the inside. A stack with
/// a core layer is a sandwich, otherwise a solid laminate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Stack {
    /// Name used by the zones.
    pub name: String,
    /// Description.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Where the entry came from (e.g. "library:<file>#<name>" when it was
    /// imported from a material/stack library); absent: entered here.
    /// Informational; the project stays self-contained.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Layers from the outside to the inside.
    pub layers: Vec<StackLayer>,
}

/// A layer of a stack: `count` plies of one ply material at one angle, or
/// plies whose thickness follows a linear distribution of the component
/// (spar caps), or a core.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StackLayer {
    /// Ply material name; give `ply` or `core`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ply: Option<String>,
    /// Ply orientation [deg] against the laminate x axis (span; fuselage:
    /// axis), -90..90; required for a ply. Core: direction of the honeycomb
    /// ribbon; absent: 0 (ribbon along the span or the fuselage axis).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
    /// Number of plies (each `ply_thickness_mm`); give `count` or
    /// `thickness_distribution`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub count: Option<u32>,
    /// Number of the component's linear distribution (LIVT) giving the
    /// thickness of this ply group [mm] over y (e.g. a tapered spar cap).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_distribution: Option<i64>,
    /// Core material name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub core: Option<String>,
    /// Core thickness [mm].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_mm: Option<f64>,
    /// The optimizer leaves the layer as it is: the plies every zone with this
    /// stack must have (handling, impact), or a given core. It only adds plies
    /// to them, between the fixed ones.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub fixed: bool,
    /// Relaxed (fractional) ply count of the optimizer's continuous stage
    /// ([`super::optimizer`]); when set it replaces `count` in the layer
    /// thickness. Internal only: never read from or written to the file.
    #[serde(skip)]
    #[schemars(skip)]
    pub relaxed_count: Option<f64>,
}

impl StackLayer {
    /// Number of plies of a `count` layer (the relaxed count of the
    /// optimizer if set); None for a core or a thickness distribution.
    pub fn ply_count(&self) -> Option<f64> {
        self.relaxed_count.or(self.count.map(f64::from))
    }
}

/// A lay-up zone of a component: shell `shell` of its cross sections is
/// generated from the stack.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LayupZone {
    /// Name of the zone (unique within the component).
    pub name: String,
    /// Label in the drawings and tables; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Shell number (SCHA) of the zone, used by the `webs` and `partition`
    /// steps; must not also be given as a `shell` step.
    pub shell: i64,
    /// Name of the stack.
    pub stack: String,
    /// Principal structural element: its failure would be catastrophic, so
    /// damage tolerance is shown for it ([`super::damage_tolerance`]).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub pse: bool,
}
