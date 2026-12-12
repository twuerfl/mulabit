//! Raw text editor: card names (columns 1-4) and comment lines
//! highlighted, lines with diagnostics shaded, line numbers, jump to line.

use crate::app::MulabitApp;
use crate::deck::{Deck, LineKind, KNOWN_CARDS};
use crate::plausi::Severity;
use egui::text::{CCursor, CCursorRange, LayoutJob};
use egui::{Color32, FontId, TextFormat};
use std::hash::{Hash, Hasher};

/// Width of the card name field (columns 1-4) [characters].
const CARD_NAME_WIDTH: usize = 4;

/// Vertical inner margin of the TextEdit [px] (keeps the line numbers
/// aligned with the text).
const TEXT_EDIT_MARGIN_PX: f32 = 2.0;

/// Cache of the highlight result (the layouter is called several times per
/// frame).
#[derive(Default)]
pub struct HighlightCache {
    key: u64,
    job: Option<LayoutJob>,
}

/// Colors of the syntax highlighting.
struct Palette {
    text: Color32,
    comment: Color32,
    /// known card name
    card: Color32,
    /// unknown card name
    unknown: Color32,
    /// comment line that the core reads as data
    comment_as_data: Color32,
    background_error: Color32,
    background_warning: Color32,
}

fn palette(dark: bool) -> Palette {
    if dark {
        Palette {
            text: Color32::from_gray(220),
            comment: Color32::from_rgb(0x7f, 0x9f, 0x7f),
            card: Color32::from_rgb(0x6a, 0xab, 0xf1),
            unknown: Color32::from_rgb(0xe7, 0x66, 0x24),
            comment_as_data: Color32::from_rgb(0xff, 0x8a, 0x8a),
            background_error: Color32::from_rgba_unmultiplied(0xff, 0x40, 0x40, 40),
            background_warning: Color32::from_rgba_unmultiplied(0xf0, 0xb4, 0x29, 30),
        }
    } else {
        Palette {
            text: Color32::from_gray(20),
            comment: Color32::from_rgb(0x4a, 0x7a, 0x4a),
            card: Color32::from_rgb(0x17, 0x57, 0xac),
            unknown: Color32::from_rgb(0xb0, 0x4a, 0x10),
            comment_as_data: Color32::from_rgb(0xc0, 0x1c, 0x1c),
            background_error: Color32::from_rgba_unmultiplied(0xff, 0x40, 0x40, 45),
            background_warning: Color32::from_rgba_unmultiplied(0xf0, 0xb4, 0x29, 50),
        }
    }
}

/// LayoutJob for the text. `marks` = (0-based line, severity); the most
/// severe diagnostic of a line determines its background.
pub fn highlight(text: &str, dark: bool, marks: &[(usize, Severity)], font: FontId) -> LayoutJob {
    let deck = Deck::parse(text);
    let palette = palette(dark);
    let mut job = LayoutJob::default();
    let format = |color: Color32, background: Color32| TextFormat {
        font_id: font.clone(),
        color,
        background,
        ..Default::default()
    };
    for (i, line) in text.split_inclusive('\n').enumerate() {
        let kind = deck.line_kinds.get(i).copied().unwrap_or(LineKind::Data);
        let background = match marks.iter().filter(|m| m.0 == i).map(|m| m.1).max() {
            Some(Severity::Error) => palette.background_error,
            Some(Severity::Warning) => palette.background_warning,
            _ => Color32::TRANSPARENT,
        };
        match kind {
            LineKind::Comment => job.append(line, 0.0, format(palette.comment, background)),
            LineKind::CommentAsData => {
                job.append(line, 0.0, format(palette.comment_as_data, background))
            }
            LineKind::CardStart => {
                let split = line
                    .char_indices()
                    .nth(CARD_NAME_WIDTH)
                    .map_or(line.len(), |(byte, _)| byte);
                let (name, rest) = line.split_at(split);
                let known = KNOWN_CARDS.contains(&name.trim());
                let color = if known { palette.card } else { palette.unknown };
                job.append(name, 0.0, format(color, background));
                job.append(rest, 0.0, format(palette.text, background));
            }
            _ => job.append(line, 0.0, format(palette.text, background)),
        }
    }
    job
}

/// Character index of the start of a line (0-based line).
pub fn char_index_of_line(text: &str, line: usize) -> usize {
    if line == 0 {
        return 0;
    }
    let mut newlines = 0;
    for (char_index, ch) in text.chars().enumerate() {
        if ch == '\n' {
            newlines += 1;
            if newlines == line {
                return char_index + 1;
            }
        }
    }
    text.chars().count()
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let id = egui::Id::unique("rohtext_editor");
    let jump = app.pending_jump_line.take();
    let jump_char_index = jump.map(|line| char_index_of_line(&app.document.text, line));
    if let Some(char_index) = jump_char_index {
        let mut state = egui::text_edit::TextEditState::load(ui.ctx(), id).unwrap_or_default();
        state
            .cursor
            .set_char_range(Some(CCursorRange::one(CCursor::new(char_index))));
        state.store(ui.ctx(), id);
        ui.memory_mut(|m| m.request_focus(id));
    }
    let dark = ui.visuals().dark_mode;
    let font = egui::TextStyle::Monospace.resolve(ui.style());
    let marks: Vec<(usize, Severity)> = app
        .diagnostics
        .iter()
        .filter_map(|d| d.line.map(|line| (line, d.severity)))
        .collect();
    let line_count = app.document.text.split('\n').count().max(1);
    let cache = &mut app.highlight;
    let mut layouter = |ui: &egui::Ui, buffer: &dyn egui::TextBuffer, _wrap_width: f32| {
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        buffer.as_str().hash(&mut hasher);
        dark.hash(&mut hasher);
        marks.hash(&mut hasher);
        font.size.to_bits().hash(&mut hasher);
        let key = hasher.finish();
        if cache.key != key || cache.job.is_none() {
            cache.key = key;
            cache.job = Some(highlight(buffer.as_str(), dark, &marks, font.clone()));
        }
        let mut job = cache.job.clone().unwrap_or_default();
        job.wrap.max_width = f32::INFINITY; // no wrapping: line numbers stay aligned
        ui.fonts_mut(|f| f.layout_job(job))
    };
    let mut changed = false;
    egui::ScrollArea::both()
        .id_salt("rohtext_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            ui.horizontal_top(|ui| {
                let line_numbers: String = (1..=line_count).map(|i| format!("{i:5}\n")).collect();
                ui.vertical(|ui| {
                    ui.add_space(TEXT_EDIT_MARGIN_PX);
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new(line_numbers.trim_end())
                                .monospace()
                                .color(ui.visuals().weak_text_color()),
                        )
                        .selectable(false),
                    );
                });
                let output = egui::TextEdit::multiline(&mut app.document.text)
                    .id(id)
                    .code_editor()
                    .desired_width(f32::INFINITY)
                    .desired_rows(40)
                    .lock_focus(true)
                    .layouter(&mut layouter)
                    .show(ui);
                changed = output.response.response.changed();
                if let Some(char_index) = jump_char_index {
                    let cursor_rect = output
                        .galley
                        .pos_from_cursor(CCursor::new(char_index))
                        .translate(output.galley_pos.to_vec2())
                        .expand(4.0);
                    ui.scroll_to_rect(cursor_rect, Some(egui::Align::Center));
                }
            });
        });
    if changed {
        app.on_edit();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_index() {
        let text = "ab\ncä\n\nx";
        assert_eq!(char_index_of_line(text, 0), 0);
        assert_eq!(char_index_of_line(text, 1), 3);
        assert_eq!(char_index_of_line(text, 2), 6);
        assert_eq!(char_index_of_line(text, 3), 7);
    }

    #[test]
    fn highlight_sections() {
        let job = highlight(
            "C x\nUMR 1 2\nXYZ 1\n",
            false,
            &[(2, Severity::Error)],
            FontId::monospace(12.0),
        );
        let palette = palette(false);
        assert_eq!(job.text, "C x\nUMR 1 2\nXYZ 1\n");
        assert_eq!(job.sections[0].format.color, palette.comment);
        assert_eq!(job.sections[1].format.color, palette.card);
        assert_eq!(job.sections[3].format.color, palette.unknown);
        assert_eq!(job.sections[3].format.background, palette.background_error);
    }
}
