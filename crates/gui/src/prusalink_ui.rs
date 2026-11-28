//! "Send to PrusaLink" on the FDM export page: pick or enter PrusaLink settings, then upload the
//! sliced G-code with the same code as `campanion send`. Upload only unless "Start printing
//! after upload" is ticked; that box clears itself after every send. Settings are the user's own
//! (`<config>/prusalink/NAME.json`, owner-only); nothing is filled in for them.

use std::sync::mpsc::{self, Receiver, TryRecvError};

use campanion_cli::ProfileStore;
use campanion_cli::send::{link_names, link_path};
use campanion_link::{LinkSettings, UploadOptions, is_campanion_fff_gcode, load_settings, save_settings, upload};
use eframe::egui::{self, RichText};

use crate::theme;

/// Settings being entered.
#[derive(Default, Clone)]
pub struct LinkForm {
    pub name: String,
    pub host: String,
    pub username: String,
    pub password: String,
    pub storage: String,
}

/// State of the PrusaLink panel.
#[derive(Default)]
pub struct PrusaLinkPanel {
    /// Saved settings names.
    pub names: Vec<String>,
    /// Chosen saved settings.
    pub selected: String,
    /// The settings form is open.
    pub editing: bool,
    pub form: LinkForm,
    /// File name on the printer; empty uses the export file name.
    pub remote_name: String,
    pub overwrite: bool,
    /// Start printing after the upload. Off by default and cleared after each send.
    pub start: bool,
    /// Last result: (ok, message).
    pub status: Option<(bool, String)>,
    pending: Option<Receiver<Result<String, String>>>,
}

impl PrusaLinkPanel {
    /// Reload saved names; keep the selection when it still exists.
    pub fn refresh(&mut self, store: &ProfileStore) {
        self.names = link_names(store);
        if !self.names.contains(&self.selected) {
            self.selected = self.names.first().cloned().unwrap_or_default();
        }
    }

    /// Whether an upload is running.
    pub fn busy(&self) -> bool {
        self.pending.is_some()
    }

    /// Save the form. Every field is required; missing ones are listed together.
    pub fn save_form(&mut self, store: &ProfileStore) -> Result<(), String> {
        let f = &self.form;
        let mut missing = Vec::new();
        for (label, value) in [("name", &f.name), ("host", &f.host), ("user name", &f.username), ("password", &f.password), ("storage", &f.storage)] {
            if value.trim().is_empty() {
                missing.push(label);
            }
        }
        if !missing.is_empty() {
            return Err(format!("PrusaLink settings are missing: {}", missing.join(", ")));
        }
        let name = f.name.trim().to_string();
        let path = link_path(store, &name).map_err(|e| e.to_string())?;
        let settings = LinkSettings {
            name: name.clone(),
            host: f.host.trim().to_string(),
            username: f.username.trim().to_string(),
            password: f.password.clone(),
            storage: f.storage.trim().trim_matches('/').to_string(),
        };
        save_settings(&path, &settings).map_err(|e| e.to_string())?;
        self.form = LinkForm::default();
        self.editing = false;
        self.refresh(store);
        self.selected = name;
        Ok(())
    }

    /// Start an upload in the background. `default_name` is used when no remote name is given.
    pub fn begin_send(&mut self, store: &ProfileStore, gcode: &str, default_name: &str) -> Result<(), String> {
        if self.busy() {
            return Err("an upload is already running".into());
        }
        if gcode.is_empty() {
            return Err("slice the job before sending".into());
        }
        if !is_campanion_fff_gcode(gcode.as_bytes()) {
            return Err("this G-code does not carry the CAMpanion FFF header".into());
        }
        if self.selected.is_empty() {
            return Err("enter PrusaLink settings first (Settings…)".into());
        }
        let path = link_path(store, &self.selected).map_err(|e| e.to_string())?;
        let settings = load_settings(&path).map_err(|e| e.to_string())?;
        let remote = if self.remote_name.trim().is_empty() { format!("{}.gcode", default_name.trim()) } else { self.remote_name.trim().to_string() };
        let options = UploadOptions { remote_name: remote, overwrite: self.overwrite, start: self.start };
        // Starting is a per-send choice; never carry it over to the next send.
        self.start = false;
        let bytes = gcode.as_bytes().to_vec();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let result = upload(&settings, &bytes, &options)
                .map(|o| {
                    if o.started {
                        format!("Uploaded {} to {} and asked it to start printing", o.path, settings.host)
                    } else {
                        format!("Uploaded {} to {} (not started)", o.path, settings.host)
                    }
                })
                .map_err(|e| e.to_string());
            let _ = tx.send(result);
        });
        self.pending = Some(rx);
        self.status = Some((true, "Uploading…".into()));
        Ok(())
    }

    /// Collect a finished upload. Returns true when the status changed.
    pub fn poll(&mut self) -> bool {
        let Some(rx) = &self.pending else { return false };
        match rx.try_recv() {
            Ok(result) => {
                self.status = Some(match result {
                    Ok(msg) => (true, msg),
                    Err(err) => (false, err),
                });
                self.pending = None;
                true
            }
            Err(TryRecvError::Empty) => false,
            Err(TryRecvError::Disconnected) => {
                self.status = Some((false, "the upload stopped without a result".into()));
                self.pending = None;
                true
            }
        }
    }
}

/// The panel. `default_name` is the export file name (without `.gcode`).
pub fn show(ui: &mut egui::Ui, panel: &mut PrusaLinkPanel, store: &ProfileStore, gcode: &str, default_name: &str) {
    if panel.poll() {
        ui.ctx().request_repaint();
    }
    if panel.busy() {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
    }
    ui.horizontal(|ui| {
        ui.label(RichText::new("PrusaLink").strong());
        egui::ComboBox::from_id_salt("prusalink-select")
            .selected_text(if panel.selected.is_empty() { "no settings saved" } else { panel.selected.as_str() })
            .show_ui(ui, |ui| {
                for name in panel.names.clone() {
                    ui.selectable_value(&mut panel.selected, name.clone(), name);
                }
            });
        if ui.button("Settings…").on_hover_text("Enter your PrusaLink host, user name, password and storage").clicked() {
            panel.editing = !panel.editing;
        }
        ui.label("Name on printer");
        ui.add(egui::TextEdit::singleline(&mut panel.remote_name).desired_width(140.0).hint_text(format!("{default_name}.gcode")));
        ui.checkbox(&mut panel.overwrite, "Overwrite");
        ui.checkbox(&mut panel.start, "Start printing after upload");
        let label = if panel.start { "Send and start print" } else { "Send to PrusaLink" };
        let enabled = !panel.busy() && !panel.selected.is_empty() && !gcode.is_empty();
        if ui.add_enabled(enabled, egui::Button::new(label)).clicked()
            && let Err(err) = panel.begin_send(store, gcode, default_name)
        {
            panel.status = Some((false, err));
        }
    });
    ui.label(
        RichText::new("Upload only unless “Start printing after upload” is ticked (it clears after each send). Plain http on your network.")
            .color(theme::MUTED)
            .size(11.0),
    );
    if panel.editing {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            egui::Grid::new("prusalink-form").num_columns(2).show(ui, |ui| {
                ui.label("Name");
                ui.add(egui::TextEdit::singleline(&mut panel.form.name).desired_width(200.0));
                ui.end_row();
                ui.label("Host[:port]");
                ui.add(egui::TextEdit::singleline(&mut panel.form.host).desired_width(200.0));
                ui.end_row();
                ui.label("User name");
                ui.add(egui::TextEdit::singleline(&mut panel.form.username).desired_width(200.0));
                ui.end_row();
                ui.label("Password");
                ui.add(egui::TextEdit::singleline(&mut panel.form.password).password(true).desired_width(200.0));
                ui.end_row();
                ui.label("Storage");
                ui.add(egui::TextEdit::singleline(&mut panel.form.storage).desired_width(200.0));
                ui.end_row();
            });
            ui.label(
                RichText::new("Use the user name and password shown in your printer's PrusaLink settings. They are saved owner-only in your config folder, with the password in plain text.")
                    .color(theme::MUTED)
                    .size(11.0),
            );
            ui.horizontal(|ui| {
                if ui.button("Save settings").clicked() {
                    panel.status = Some(match panel.save_form(store) {
                        Ok(()) => (true, format!("Saved PrusaLink settings `{}`", panel.selected)),
                        Err(err) => (false, err),
                    });
                }
                if ui.button("Cancel").clicked() {
                    panel.form = LinkForm::default();
                    panel.editing = false;
                }
            });
        });
    }
    if let Some((ok, msg)) = &panel.status {
        ui.label(RichText::new(msg).color(if *ok { theme::MUTED } else { theme::OFF_BED }).size(12.0));
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::expect_used, clippy::unwrap_used)]

    use std::io::{BufRead, BufReader, Read, Write};
    use std::net::TcpListener;
    use std::sync::{Arc, Mutex};

    use super::*;

    const GCODE: &str = "; generated by CAMpanion 0.0.0 (campanion fff); not yet proven on a printer, check before printing\nG21\n";

    fn store(name: &str) -> ProfileStore {
        let dir = std::env::temp_dir().join(format!("campanion-gui-prusalink-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        ProfileStore::from_dir(dir)
    }

    /// No-auth mock of the three PrusaLink v1 calls; records PUT headers.
    fn mock() -> (String, Arc<Mutex<Vec<String>>>) {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = listener.local_addr().expect("addr").to_string();
        let log = Arc::new(Mutex::new(Vec::new()));
        let seen = Arc::clone(&log);
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else { continue };
                let mut reader = BufReader::new(stream.try_clone().expect("clone"));
                let mut head = String::new();
                let mut len = 0usize;
                loop {
                    let mut line = String::new();
                    if reader.read_line(&mut line).unwrap_or(0) == 0 || line.trim().is_empty() {
                        break;
                    }
                    if let Some(v) = line.to_ascii_lowercase().strip_prefix("content-length:") {
                        len = v.trim().parse().unwrap_or(0);
                    }
                    head.push_str(&line);
                }
                let mut body = vec![0; len];
                let _ = reader.read_exact(&mut body);
                let (status, payload) = if head.starts_with("GET /api/version") {
                    ("200 OK", r#"{"capabilities":{"upload-by-put":true}}"#)
                } else if head.starts_with("GET /api/v1/storage") {
                    ("200 OK", r#"{"storage_list":[{"path":"/local","available":true,"read_only":false}]}"#)
                } else {
                    seen.lock().unwrap().push(head.clone());
                    ("201 Created", "")
                };
                let _ = stream.write_all(format!("HTTP/1.1 {status}\r\nContent-Length: {}\r\n\r\n{payload}", payload.len()).as_bytes());
            }
        });
        (addr, log)
    }

    fn wait(panel: &mut PrusaLinkPanel) {
        for _ in 0..500 {
            if panel.poll() {
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        panic!("upload did not finish");
    }

    #[test]
    fn the_form_lists_every_missing_value_and_saves_nothing() {
        let store = store("missing");
        let mut panel = PrusaLinkPanel::default();
        let err = panel.save_form(&store).expect_err("refused");
        for k in ["name", "host", "user name", "password", "storage"] {
            assert!(err.contains(k), "{k}: {err}");
        }
        panel.refresh(&store);
        assert!(panel.names.is_empty());
    }

    #[test]
    fn send_needs_settings_and_a_campanion_header() {
        let store = store("needs");
        let mut panel = PrusaLinkPanel::default();
        assert!(panel.begin_send(&store, GCODE, "part").expect_err("refused").contains("settings"));
        assert!(panel.begin_send(&store, "G28\n", "part").expect_err("refused").contains("header"));
    }

    #[test]
    fn upload_only_by_default_and_start_clears_after_one_send() {
        let (host, log) = mock();
        let store = store("send");
        let mut panel = PrusaLinkPanel {
            form: LinkForm { name: "bench".into(), host, username: "test-user".into(), password: "test-password".into(), storage: "local".into() },
            ..PrusaLinkPanel::default()
        };
        panel.save_form(&store).expect("save");
        assert_eq!(panel.selected, "bench");
        panel.begin_send(&store, GCODE, "part").expect("send");
        wait(&mut panel);
        assert_eq!(panel.status.as_ref().map(|s| s.0), Some(true), "{:?}", panel.status);
        panel.start = true;
        panel.begin_send(&store, GCODE, "part").expect("send");
        assert!(!panel.start, "start must clear after a send");
        wait(&mut panel);
        assert!(panel.status.as_ref().is_some_and(|s| s.1.contains("start printing")), "{:?}", panel.status);
        let log = log.lock().unwrap();
        assert_eq!(log.len(), 2);
        assert!(log[0].starts_with("PUT /api/v1/files/local/part.gcode") && log[0].contains("Print-After-Upload: ?0"));
        assert!(log[1].contains("Print-After-Upload: ?1"));
    }
}
