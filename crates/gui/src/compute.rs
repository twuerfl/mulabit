//! Computation in the background: one thread per job, result via `mpsc`.
//! Stale results (older generation) are discarded, so a hanging run does
//! not block the GUI.
//!
//! The computation runs directly on the bytes
//! ([`mulabit_core::aero::cards::run_bytes`]).

use crate::encoding::decode_cp850;
use mulabit_core::aero::cards::{Distribution, RunOptions};
use mulabit_core::consts::PERCENT_PER_UNIT;
use mulabit_core::input::dlff::Diagnostic;
use mulabit_core::input::geometry::Geometry;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::time::{Duration, Instant};

/// One output station of a load case (original units).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Station {
    /// span station y [m]
    pub y_m: f64,
    /// chord T [m]
    pub chord_m: f64,
    /// shear force Q [N]
    pub shear_force_n: f64,
    /// bending moment MB [N m]
    pub bending_moment_n_m: f64,
    /// torsion moment MD [N m]
    pub torsion_moment_n_m: f64,
    /// profile pitching moment coefficient
    pub cm: f64,
    /// centre of gravity in percent of the chord (listing `SMP%`, xi*100)
    pub cg_percent_chord: f64,
    /// local lift coefficient (listing `CA LOK.`)
    pub lift_coefficient_local: f64,
}

/// One computed load case.
#[derive(Clone, Debug)]
pub struct CaseView {
    /// 1-based number (order as in the listing)
    pub number: usize,
    pub title: String,
    /// load factor n
    pub load_factor: f64,
    /// load factor as given on the card
    pub card_load_factor: f64,
    /// total mass [kg]
    pub mass_kg: f64,
    /// dynamic pressure [N/m^2]
    pub dynamic_pressure_pa: f64,
    /// flight speed V [km/h]
    pub speed_kmh: f64,
    /// printed lift coefficient CA of the wing
    pub lift_coefficient: f64,
    /// non-lifting mass [kg]
    pub non_lifting_mass_kg: f64,
    /// ballast switched on [kg]
    pub ballast_kg: f64,
    /// listed alpha distributions
    pub distribution_numbers: Vec<i64>,
    /// 1-based line of the triggering card (0 = unknown)
    pub line: usize,
    pub stations: Vec<Station>,
}

/// Everything one computation delivers.
#[derive(Clone, Debug, Default)]
pub struct Computed {
    pub cases: Vec<CaseView>,
    /// distributions of the last MLTH card
    pub distributions: Vec<Distribution>,
    pub geometry: Option<Geometry>,
    /// diagnostics of the core (1-based lines)
    pub diagnostics: Vec<Diagnostic>,
    /// LFS envelopes (card line, result)
    pub lfs_envelopes: Vec<(usize, mulabit_core::aero::lfs::Envelope)>,
    /// cross-section stations (STRT) of the core
    pub sections: Vec<mulabit_core::section::SectionStation>,
    /// planform of the cross-section part (T(y), x_LE(y))
    pub planform: mulabit_core::section::station_input::Planform,
    /// BIEG cards: deflection line and twist per load case
    pub deflections: Vec<mulabit_core::section::deflection::Deflection>,
    /// LSTB cards: neutral point, elevator deflections
    pub lstb_results: Vec<mulabit_core::aero::lstb::LstbResult>,
    /// fuselage (RULA): cut loads at x_i, half width a(x)
    pub fuselage: mulabit_core::section::fuselage::Fuselage,
    /// RULA cards of the fuselage run
    pub rula_cards: Vec<mulabit_core::section::fuselage::RulaCard>,
    /// computed RUMP cards
    pub rump_results: Vec<mulabit_core::section::fuselage::RumpResult>,
}

/// Computation result for one generation.
pub struct Outcome {
    pub generation: u64,
    pub result: Result<Computed, String>,
    pub elapsed: Duration,
}

/// Load cases from the core converted to the GUI view.
pub fn case_views(records: &[mulabit_core::aero::cards::LoadCaseRecord]) -> Vec<CaseView> {
    records
        .iter()
        .enumerate()
        .map(|(i, record)| CaseView {
            number: i + 1,
            title: decode_cp850(&record.title).trim().to_owned(),
            load_factor: record.result.load_factor,
            card_load_factor: record.result.card_load_factor,
            mass_kg: record.result.mass_kg,
            dynamic_pressure_pa: record.result.dynamic_pressure_pa,
            speed_kmh: record.result.speed_kmh,
            lift_coefficient: record.result.lift_coefficient_wing,
            non_lifting_mass_kg: record.result.non_lifting_mass_kg,
            ballast_kg: record.result.ballast_kg,
            distribution_numbers: record.result.distribution_numbers.clone(),
            line: record.result.line,
            stations: record
                .stations_m
                .iter()
                .zip(&record.result.stations)
                .map(|(&y_m, station)| Station {
                    y_m,
                    chord_m: station.chord_m,
                    shear_force_n: station.shear_force_n,
                    bending_moment_n_m: station.bending_moment_n_m,
                    torsion_moment_n_m: station.torsion_moment_n_m,
                    cm: station.cm,
                    cg_percent_chord: station.cg_chord_frac * PERCENT_PER_UNIT,
                    lift_coefficient_local: station.ca_local,
                })
                .collect(),
        })
        .collect()
}

/// Computes synchronously (bytes as on disk). Panics of the core are
/// caught and reported as errors.
pub fn compute_bytes(bytes: &[u8], run_options: &RunOptions) -> Result<Computed, String> {
    let data = bytes.to_vec();
    let options = run_options.clone();
    let outcome =
        std::panic::catch_unwind(move || mulabit_core::aero::cards::run_bytes(data, &options));
    match outcome {
        Ok(mut results) => Ok(Computed {
            cases: case_views(&results.load_cases),
            distributions: results.distributions.pop().unwrap_or_default(),
            geometry: results.geometry,
            diagnostics: results.diagnostics,
            lfs_envelopes: results
                .envelopes
                .iter()
                .map(|e| (e.line, e.envelope))
                .collect(),
            sections: results.sections,
            planform: results.planform,
            deflections: results.deflections,
            lstb_results: results.lstb,
            fuselage: results.fuselage,
            rula_cards: results.rula_cards,
            rump_results: results.rump_results,
        }),
        Err(payload) => {
            let message = payload
                .downcast_ref::<String>()
                .cloned()
                .or_else(|| payload.downcast_ref::<&str>().map(|s| (*s).to_owned()))
                .unwrap_or_else(|| crate::i18n::tr("unbekannt").into());
            Err(crate::trf!(
                "Rechenkern abgebrochen (panic): {message}",
                "Computation core aborted (panic): {message}"
            ))
        }
    }
}

/// Parameters of the original (air density 1.24544455), for comparisons
/// with reference listings in tests.
#[cfg(test)]
pub fn original_run_options() -> RunOptions {
    let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../core/tests/fixtures/original_params.toml");
    RunOptions::from_config(Some(&path)).unwrap()
}

/// Job management: hands jobs to worker threads and keeps only the
/// result of the newest generation.
pub struct Worker {
    sender: Sender<Outcome>,
    receiver: Receiver<Outcome>,
    /// generation of the newest submitted job
    generation: u64,
    /// generation still running (0 = idle)
    running_generation: u64,
    started_at: Option<Instant>,
}

impl Default for Worker {
    fn default() -> Self {
        let (sender, receiver) = channel();
        Worker {
            sender,
            receiver,
            generation: 0,
            running_generation: 0,
            started_at: None,
        }
    }
}

impl Worker {
    /// Starts a new job; `notify` is called on completion (e.g.
    /// `ctx.request_repaint()`).
    pub fn submit(
        &mut self,
        bytes: Vec<u8>,
        run_options: RunOptions,
        notify: impl FnOnce() + Send + 'static,
    ) {
        self.generation += 1;
        let generation = self.generation;
        self.running_generation = generation;
        self.started_at = Some(Instant::now());
        let sender = self.sender.clone();
        std::thread::Builder::new()
            .name(format!("mulabit-calc-{generation}"))
            .spawn(move || {
                let start = Instant::now();
                let result = compute_bytes(&bytes, &run_options);
                let _ = sender.send(Outcome {
                    generation,
                    result,
                    elapsed: start.elapsed(),
                });
                notify();
            })
            .expect("Thread starten");
    }

    /// Newest finished result of the current generation (older ones are
    /// discarded).
    pub fn poll(&mut self) -> Option<Outcome> {
        let mut latest = None;
        while let Ok(outcome) = self.receiver.try_recv() {
            if outcome.generation == self.generation {
                self.running_generation = 0;
                self.started_at = None;
                latest = Some(outcome);
            }
        }
        latest
    }

    /// The result of a job still running is no longer wanted.
    pub fn discard(&mut self) {
        self.generation += 1;
        self.running_generation = 0;
        self.started_at = None;
    }

    pub fn busy(&self) -> bool {
        self.running_generation != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worker_roundtrip() {
        let mut worker = Worker::default();
        worker.submit(b"C leer\r\n".to_vec(), RunOptions::default(), || {});
        let start = Instant::now();
        loop {
            if let Some(outcome) = worker.poll() {
                assert_eq!(outcome.result.unwrap().cases.len(), 0);
                break;
            }
            assert!(start.elapsed() < Duration::from_secs(10));
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!worker.busy());
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "proprietary_tests/compute.rs"]
mod proprietary_tests;
