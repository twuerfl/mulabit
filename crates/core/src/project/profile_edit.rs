//! Changes of the named profiles of caps and frames by hand (GUI).
//! Names, copies and uses: [`super::definition_edit`].
//!
//! A sill longeron has a profile of its own (`profile`), a named one
//! (`profile_name`) or none (a flat cap). A frame has a named one or none.

use super::definition_edit::{self, DefinitionKind, Place, Scope};
use super::frame_rings;
use super::layup;
use super::model::*;
use super::InputError;

/// Flange width a profile gets when its shape first needs one [m]: the
/// return flange of the canopy rails of the example aircraft.
pub const NEW_FLANGE_WIDTH_M: f64 = 0.025;

/// Width on the skin of a new frame profile [m]: a start value chosen by the
/// port without a source; the user sets the real one.
pub const NEW_FRAME_WIDTH_M: f64 = 0.03;

/// Remark of a new frame profile: its values are assumptions.
const NEW_FRAME_PROFILE_NOTE: &str = "Startwerte, noch nicht ausgelegt";

/// One change of a profile.
#[derive(Clone, Debug, PartialEq)]
pub enum ProfileEdit {
    /// The widths stay, also those the new shape does not use; a flange
    /// width that is missing or not above 0 becomes [`NEW_FLANGE_WIDTH_M`].
    Shape(ProfileShape),
    /// Flange of an angle, legs of a hat [m], above 0.
    FlangeWidth(f64),
    /// Crown of a hat [m], above 0; None: the width of the cap.
    CrownWidth(Option<f64>),
    /// Side wall acting with the cap in column buckling [m], not negative;
    /// None: the default ([`DEFAULT_EFFECTIVE_WALL_HEIGHT_M`]).
    EffectiveWallHeight(Option<f64>),
    /// Stack of flange, legs and crown; None: the stack of the cap's zone.
    FlangeStack(Option<String>),
    /// None: crippling is not evaluated.
    CripplingCurve(Option<String>),
    /// Named profiles only: width on the skin where a frame uses the profile
    /// [m], above 0.
    Width(f64),
    /// Named profiles only: stack on the skin where a frame uses the profile.
    Stack(String),
}

/// The cross-section of a flat cap written out: no elements outside the wall.
fn flat_cap() -> CapProfile {
    CapProfile {
        shape: ProfileShape::Rectangle,
        flange_width_m: None,
        crown_width_m: None,
        flange_stack: None,
        effective_wall_height_m: None,
        crippling_curve: None,
    }
}

fn sill(project: &Project, cutout: usize) -> Option<&SillLongeron> {
    let fuselage = project.components.fuselage.as_ref()?;
    fuselage.cutouts.get(cutout)?.sill_longeron.as_ref()
}

fn sill_mut(project: &mut Project, cutout: usize) -> Option<&mut SillLongeron> {
    let fuselage = project.components.fuselage.as_mut()?;
    fuselage.cutouts.get_mut(cutout)?.sill_longeron.as_mut()
}

/// The profile of the sill longeron of a cutout, its own or the named one, a
/// flat cap written out. None: no sill longeron, or an unknown name.
pub fn at_sill(project: &Project, cutout: usize) -> Option<CapProfile> {
    let sill = sill(project, cutout)?;
    match project.sill_profile(sill) {
        Some(profile) => Some(profile.clone()),
        None => sill.profile_name.is_none().then(flat_cap),
    }
}

/// The width of the cap on the wall at the sill longeron of a cutout [m].
pub fn cap_width_m(project: &Project, cutout: usize) -> Option<f64> {
    Some(sill(project, cutout)?.width_m)
}

/// The first cutout whose sill longeron uses the profile `name`.
pub fn first_use(project: &Project, name: &str) -> Option<usize> {
    let fuselage = project.components.fuselage.as_ref()?;
    fuselage.cutouts.iter().position(|cutout| {
        let sill = cutout.sill_longeron.as_ref();
        sill.is_some_and(|s| s.profile_name.as_deref() == Some(name))
    })
}

/// The stacks the flanges can have, in file order: without a thickness
/// distribution, as for the own profile of a sill longeron.
pub fn flange_stack_choices(project: &Project) -> Vec<String> {
    definition_edit::choices(project, &Place::CapFlange { cutout: 0 })
}

/// Why the own profile of the sill longeron of a cutout cannot become a
/// definition: values that load there, but not in `laminates.profiles`.
/// Empty: it can, or there is no own profile.
pub fn own_profile_errors(project: &Project, cutout: usize) -> Vec<InputError> {
    let mut errors = Vec::new();
    let empty = Laminates::default();
    if let Some(profile) = sill(project, cutout).and_then(|s| s.profile.as_ref()) {
        layup::validate_profile_values(
            project.laminates.as_ref().unwrap_or(&empty),
            profile,
            &format!("components.fuselage.cutouts[{cutout}].sill_longeron.profile"),
            &mut |path, message| errors.push(InputError::new(path, message)),
        );
    }
    errors
}

/// Turns the own profile of the sill longeron of a cutout into a definition
/// called `name` (with a number if taken) and assigns it there; the name. The
/// computation does not change. A flat cap becomes a rectangle. None: no
/// sill longeron, it has a named profile already, its values are not allowed
/// in a definition ([`own_profile_errors`]), or the name is empty; the
/// project is unchanged.
pub fn add_from_sill(project: &mut Project, cutout: usize, name: &str) -> Option<String> {
    let sill = sill(project, cutout)?;
    let name = name.trim();
    if sill.profile_name.is_some()
        || name.is_empty()
        || !own_profile_errors(project, cutout).is_empty()
    {
        return None;
    }
    let profile = sill.profile.clone().unwrap_or_else(flat_cap);
    let name = definition_edit::free_name(project, DefinitionKind::SectionProfile, name);
    project.laminates.as_mut()?.profiles.push(SectionProfile {
        name: name.clone(),
        label: None,
        profile,
        width_m: None,
        stack: None,
        note: None,
    });
    assign(project, cutout, Some(&name)).then_some(name)
}

/// Gives the sill longeron of a cutout a named profile instead of its present
/// one, or (None) the values of its named profile as its own; the
/// computation does not change then. False: there is no such sill longeron or
/// definition; the project is unchanged.
pub fn assign(project: &mut Project, cutout: usize, name: Option<&str>) -> bool {
    let Some(present) = sill(project, cutout) else {
        return false;
    };
    let (profile, profile_name) = match name {
        Some(name) => {
            let mut laminates = project.laminates.iter();
            if !laminates.any(|l| layup::section_profile(l, name).is_some()) {
                return false;
            }
            (None, Some(name.to_string()))
        }
        None => {
            let own = project.sill_profile(present).cloned();
            if present.profile_name.is_some() && own.is_none() {
                return false; // an unknown name has no values
            }
            (own, None)
        }
    };
    let Some(sill) = sill_mut(project, cutout) else {
        return false;
    };
    (sill.profile, sill.profile_name) = (profile, profile_name);
    true
}

/// Where the named profile of a sill longeron is used besides it: what else
/// changes with [`edit_sill`] in [`Scope::All`]. Empty for an own profile.
pub fn other_uses(project: &Project, cutout: usize) -> Vec<Place> {
    let Some(name) = sill(project, cutout).and_then(|s| s.profile_name.as_deref()) else {
        return Vec::new();
    };
    let own_path = format!("components.fuselage.cutouts[{cutout}].sill_longeron.profile_name");
    uses_besides(project, name, &own_path)
}

/// The uses of the profile `name` but the one at `own_path`.
fn uses_besides(project: &Project, name: &str, own_path: &str) -> Vec<Place> {
    definition_edit::used_by(project, DefinitionKind::SectionProfile, name)
        .into_iter()
        .filter(|r| r.path != own_path)
        .map(|r| r.place)
        .collect()
}

/// Changes a named profile, everywhere it is used. False: there is no such
/// definition, stack or crippling curve, or the size is not allowed
/// ([`ProfileEdit`]); the project is unchanged.
pub fn set(project: &mut Project, name: &str, edit: &ProfileEdit) -> bool {
    if !is_allowed(project, edit) {
        return false;
    }
    let mut profiles = project.laminates.iter_mut().flat_map(|l| &mut l.profiles);
    let Some(definition) = profiles.find(|p| p.name == name) else {
        return false;
    };
    change_definition(definition, edit);
    true
}

/// Changes the profile at the sill longeron of a cutout: its own one, or the
/// named one for everything that uses it or for this place alone. In
/// [`Scope::OnlyHere`] a definition that is used elsewhere is copied, the sill
/// longeron gets the copy and the copy changes: one change of the project, so
/// one step to undo; an edit that changes no value makes no copy. False: as
/// for [`set`], or there is no such sill longeron.
pub fn edit_sill(project: &mut Project, cutout: usize, edit: &ProfileEdit, scope: Scope) -> bool {
    let Some(present) = sill(project, cutout) else {
        return false;
    };
    let Some(name) = present.profile_name.clone() else {
        let only_named = matches!(edit, ProfileEdit::Width(_) | ProfileEdit::Stack(_));
        if only_named || !is_allowed(project, edit) {
            return false;
        }
        if let Some(sill) = sill_mut(project, cutout) {
            change(sill.profile.get_or_insert_with(flat_cap), edit);
        }
        return true;
    };
    if scope == Scope::All || other_uses(project, cutout).is_empty() {
        return set(project, &name, edit);
    }
    edit_copy(project, &name, edit, |project, copy| {
        assign(project, cutout, Some(copy))
    })
    .is_some()
}

/// Copies the definition `name`, assigns the copy and changes it.
fn edit_copy(
    project: &mut Project,
    name: &str,
    edit: &ProfileEdit,
    assign: impl FnOnce(&mut Project, &str) -> bool,
) -> Option<()> {
    let shared = layup::section_profile(project.laminates.as_ref()?, name)?;
    is_allowed(project, edit).then_some(())?;
    let mut changed = shared.clone();
    change_definition(&mut changed, edit);
    if changed == *shared {
        return Some(());
    }
    let copy = definition_edit::copy(project, DefinitionKind::SectionProfile, name)?;
    (set(project, &copy, edit) && assign(project, &copy)).then_some(())
}

fn frame(project: &Project, index: usize) -> Option<&Frame> {
    project.components.fuselage.as_ref()?.frames.get(index)
}

/// The names of the profiles a frame can have, in file order: those with a
/// width and a stack ([`frame_rings::is_frame_profile`]).
pub fn frame_choices(project: &Project) -> Vec<String> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let profiles = laminates.profiles.iter();
    profiles
        .filter(|p| frame_rings::is_frame_profile(laminates, p))
        .map(|p| p.name.clone())
        .collect()
}

/// Gives a frame a named profile or (None) takes it away. False: there is no
/// such frame, or the profile is none of its [`frame_choices`]; the project is
/// unchanged.
pub fn assign_frame(project: &mut Project, index: usize, name: Option<&str>) -> bool {
    if name.is_some_and(|name| !frame_choices(project).iter().any(|c| c == name)) {
        return false;
    }
    let fuselage = project.components.fuselage.as_mut();
    let Some(frame) = fuselage.and_then(|f| f.frames.get_mut(index)) else {
        return false;
    };
    frame.profile_name = name.map(String::from);
    true
}

/// Makes a hat profile with start values called `name` (with a number if
/// taken) and assigns it to a frame; the name. Its stack is the first one of
/// the project without a core, else the first one. None: no such frame, it has
/// a profile already, there is no stack, or the name is empty; the project is
/// unchanged.
pub fn add_for_frame(project: &mut Project, index: usize, name: &str) -> Option<String> {
    let name = name.trim();
    if name.is_empty() || frame(project, index)?.profile_name.is_some() {
        return None;
    }
    let stacks = flange_stack_choices(project);
    let laminates = project.laminates.as_ref()?;
    let is_solid = |name: &&String| {
        layup::stack(laminates, name).is_some_and(|s| s.layers.iter().all(|l| l.core.is_none()))
    };
    let stack = stacks.iter().find(is_solid).or(stacks.first())?.clone();
    let name = definition_edit::free_name(project, DefinitionKind::SectionProfile, name);
    let definition = SectionProfile {
        name: name.clone(),
        label: None,
        profile: CapProfile {
            shape: ProfileShape::Hat,
            flange_width_m: Some(NEW_FLANGE_WIDTH_M),
            ..flat_cap()
        },
        width_m: Some(NEW_FRAME_WIDTH_M),
        stack: Some(stack),
        note: Some(NEW_FRAME_PROFILE_NOTE.into()),
    };
    if !frame_rings::is_frame_profile(laminates, &definition) {
        return None;
    }
    project.laminates.as_mut()?.profiles.push(definition);
    assign_frame(project, index, Some(&name)).then_some(name)
}

/// Where the profile of a frame is used besides it: what else changes with
/// [`edit_frame`] in [`Scope::All`].
pub fn other_uses_of_frame(project: &Project, index: usize) -> Vec<Place> {
    let Some(name) = frame(project, index).and_then(|f| f.profile_name.as_deref()) else {
        return Vec::new();
    };
    let own_path = format!("components.fuselage.frames[{index}].profile_name");
    uses_besides(project, name, &own_path)
}

/// [`edit_sill`] for the profile of a frame. False: as for [`set`], or the
/// frame has no profile.
pub fn edit_frame(project: &mut Project, index: usize, edit: &ProfileEdit, scope: Scope) -> bool {
    let Some(name) = frame(project, index).and_then(|f| f.profile_name.clone()) else {
        return false;
    };
    if scope == Scope::All || other_uses_of_frame(project, index).is_empty() {
        return set(project, &name, edit);
    }
    edit_copy(project, &name, edit, |project, copy| {
        assign_frame(project, index, Some(copy))
    })
    .is_some()
}

/// Is the size in the range of its field, and do the stack and the crippling
/// curve an edit names exist?
fn is_allowed(project: &Project, edit: &ProfileEdit) -> bool {
    let (kind, name) = match edit {
        ProfileEdit::FlangeWidth(width_m)
        | ProfileEdit::CrownWidth(Some(width_m))
        | ProfileEdit::Width(width_m) => return is_width(*width_m),
        ProfileEdit::EffectiveWallHeight(Some(height_m)) => {
            return height_m.is_finite() && *height_m >= 0.0
        }
        ProfileEdit::FlangeStack(Some(name)) | ProfileEdit::Stack(name) => {
            (DefinitionKind::Stack, name)
        }
        ProfileEdit::CripplingCurve(Some(name)) => (DefinitionKind::CripplingCurve, name),
        _ => return true,
    };
    definition_edit::names(project, kind).contains(&name.as_str())
}

fn is_width(width_m: f64) -> bool {
    width_m.is_finite() && width_m > 0.0
}

fn change_definition(definition: &mut SectionProfile, edit: &ProfileEdit) {
    match edit {
        ProfileEdit::Width(width_m) => definition.width_m = Some(*width_m),
        ProfileEdit::Stack(name) => definition.stack = Some(name.clone()),
        _ => change(&mut definition.profile, edit),
    }
}

fn change(profile: &mut CapProfile, edit: &ProfileEdit) {
    match edit {
        ProfileEdit::Shape(shape) => {
            profile.shape = *shape;
            if *shape != ProfileShape::Rectangle && !profile.flange_width_m.is_some_and(is_width) {
                profile.flange_width_m = Some(NEW_FLANGE_WIDTH_M);
            }
        }
        ProfileEdit::FlangeWidth(width_m) => profile.flange_width_m = Some(*width_m),
        ProfileEdit::CrownWidth(width_m) => profile.crown_width_m = *width_m,
        ProfileEdit::EffectiveWallHeight(height_m) => profile.effective_wall_height_m = *height_m,
        ProfileEdit::FlangeStack(name) => profile.flange_stack.clone_from(name),
        ProfileEdit::CripplingCurve(name) => profile.crippling_curve.clone_from(name),
        // no values of the cross-section itself
        ProfileEdit::Width(_) | ProfileEdit::Stack(_) => {}
    }
}
