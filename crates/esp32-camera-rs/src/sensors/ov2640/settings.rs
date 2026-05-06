//! Register init tables from Espressif `esp32-camera`
//! (`sensors/private_include/ov2640_settings.h`), ported to Rust in `settings_*.inc.rs` in this repo.

include!("settings_cif.inc.rs");
include!("settings_jpeg3.inc.rs");
include!("settings_to_cif.inc.rs");
include!("settings_to_svga.inc.rs");
include!("set_window_cif_jpeg_tail.inc.rs");
