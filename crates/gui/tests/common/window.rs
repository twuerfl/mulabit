//! The GUI operated with the mouse and keyboard in headless frames.

// no test file uses all of it
#![allow(dead_code)]

use mulabit_core::project::Project;
use mulabit_gui::app::MulabitApp;
use std::path::PathBuf;

/// Usual window size [pt]; high enough for the station list of the Starship.
const SCREEN: egui::Vec2 = egui::vec2(1600.0, 3000.0);

/// The GUI with an example project in frames without a window.
pub struct Window {
    pub ctx: egui::Context,
    pub app: MulabitApp,
    /// Window size [pt].
    pub size: egui::Vec2,
    /// Drawn texts of the last frame.
    pub texts: Vec<(String, egui::Rect)>,
    /// Drawn grips of the last frame.
    pub grips: Vec<egui::Pos2>,
}

/// Radius of a grip of the cross section [px].
const GRIP_RADIUS_PX: f32 = 4.5;

fn collect_grips(shape: &egui::Shape, grips: &mut Vec<egui::Pos2>) {
    match shape {
        egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| collect_grips(s, grips)),
        egui::Shape::Circle(c) if c.radius == GRIP_RADIUS_PX => grips.push(c.center),
        _ => {}
    }
}

fn collect(shape: &egui::Shape, texts: &mut Vec<(String, egui::Rect)>) {
    match shape {
        egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| collect(s, texts)),
        egui::Shape::Text(t) => {
            texts.push((t.galley.text().to_string(), t.visual_bounding_rect()));
        }
        _ => {}
    }
}

impl Window {
    pub fn open(file: &str) -> Window {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(file);
        let mut app = MulabitApp::default();
        app.open_project(&path);
        assert!(app.project.is_some());
        Window {
            ctx: egui::Context::default(),
            app,
            size: SCREEN,
            texts: Vec::new(),
            grips: Vec::new(),
        }
    }

    pub fn project(&self) -> &Project {
        self.app.project.as_ref().unwrap().built.input_project()
    }

    pub fn frame(&mut self, events: Vec<egui::Event>) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, self.size)),
            events,
            ..Default::default()
        };
        let mut output = self.ctx.run_ui(input, |ui| self.app.draw(ui));
        output.textures_delta.clear();
        self.texts.clear();
        self.grips.clear();
        for shape in &output.shapes {
            collect_grips(&shape.shape, &mut self.grips);
            collect(&shape.shape, &mut self.texts);
        }
    }

    /// Frames without input until the layout has settled.
    pub fn settle(&mut self) {
        for _ in 0..4 {
            self.frame(Vec::new());
        }
    }

    pub fn shows(&self, text: &str) -> bool {
        self.texts.iter().any(|(t, _)| t.contains(text))
    }

    /// Middle of the last drawn text that is exactly `text`.
    pub fn place(&self, text: &str) -> egui::Pos2 {
        let found = self.texts.iter().rev().find(|(t, _)| t == text);
        let all = || self.texts.iter().map(|t| &t.0).collect::<Vec<_>>();
        found
            .unwrap_or_else(|| panic!("{text:?} is not shown: {:?}", all()))
            .1
            .center()
    }

    pub fn button(&mut self, pos: egui::Pos2, pressed: bool) {
        self.frame(vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            },
        ]);
    }

    pub fn click_at(&mut self, pos: egui::Pos2) {
        self.frame(vec![egui::Event::PointerMoved(pos)]);
        self.button(pos, true);
        self.button(pos, false);
        self.settle();
    }

    pub fn click(&mut self, text: &str) {
        let pos = self.place(text);
        self.click_at(pos);
    }

    pub fn type_text(&mut self, text: &str) {
        let key = |key, pressed, modifiers| egui::Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers,
        };
        self.frame(vec![key(egui::Key::A, true, egui::Modifiers::COMMAND)]);
        self.frame(vec![egui::Event::Text(text.to_string())]);
    }

    pub fn enter(&mut self) {
        self.frame(vec![egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Default::default(),
        }]);
        self.settle();
    }

    /// Presses the mouse button at `start` and moves, still pressed.
    pub fn drag(&mut self, start: egui::Pos2, step: egui::Vec2) -> egui::Pos2 {
        self.frame(vec![egui::Event::PointerMoved(start)]);
        self.button(start, true);
        let mut pos = start;
        for _ in 0..8 {
            pos += step;
            self.frame(vec![egui::Event::PointerMoved(pos)]);
        }
        pos
    }

    pub fn drag_and_release(&mut self, start: egui::Pos2, step: egui::Vec2) {
        let pos = self.drag(start, step);
        self.button(pos, false);
        self.settle();
    }

    /// The field to the right of a label.
    pub fn field(&self, label: &str) -> egui::Pos2 {
        let row = egui::Rect::from_center_size(self.place(label), egui::vec2(0.0, 4.0));
        let right = self.texts.iter().filter(|(_, r)| {
            r.left() > row.left() + 20.0 && r.top() < row.bottom() && r.bottom() > row.top()
        });
        let first = right.min_by(|a, b| a.1.left().total_cmp(&b.1.left()));
        first.expect("a field").1.center()
    }

    /// Types a number into the field to the right of a label.
    pub fn enter_number(&mut self, label: &str, number: &str) {
        let field = self.field(label);
        self.click_at(field);
        self.type_text(number);
        self.enter();
    }
}
