//! MULABIT GUI. Usage: `mulabit-gui [input.dat]`.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

fn main() -> eframe::Result {
    let file_to_open = std::env::args_os().nth(1).map(std::path::PathBuf::from);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("MULABIT")
            .with_inner_size([1280.0, 820.0])
            .with_min_inner_size([640.0, 400.0]),
        ..Default::default()
    };
    eframe::run_native(
        "MULABIT",
        options,
        Box::new(move |cc| {
            Ok(Box::new(mulabit_gui::app::MulabitApp::new(
                cc,
                file_to_open,
            )))
        }),
    )
}
