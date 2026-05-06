//! Camera driver layer — mirrors esp32-camera [`driver/`](https://github.com/espressif/esp32-camera/tree/master/driver).
//!
//! C sources for reference: `sccb.c`, `esp_camera.c`, `cam_hal.c`, …

pub mod cam_hal;
pub mod sccb;
