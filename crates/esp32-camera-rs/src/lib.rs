//! SPDX-License-Identifier: MIT
//!
//! OV2640 sensor control over SCCB (I²C-compatible) for ESP32-class boards using [`esp-hal`].
//!
//! Layout mirrors [espressif/esp32-camera](https://github.com/espressif/esp32-camera):
//! `driver/`, `sensors/`, `conversions/`.
//!
//! Register tables for the default **CIF** profile after reset are derived from Espressif’s
//! `esp32-camera` component (Apache-2.0).
//!
//! ## DMA / camera HAL
//! The [`driver::cam_hal`] module is the portable part of [`cam_hal.c`](https://github.com/espressif/esp32-camera/blob/master/driver/cam_hal.c)
//! and `ll_cam_dma_*` from [`target/esp32/ll_cam.c`](https://github.com/espressif/esp32-camera/blob/master/target/esp32/ll_cam.c): `lldesc` descriptors,
//! JPEG buffer sizing, SOI/EOI markers, and the FIFO filter. FreeRTOS queues and I²S register programming stay in the firmware.
//!
//! ## Next step
//! Wire this layer to I²S RX interrupts and GPIO VSYNC in firmware (see this crate’s `README.md` and the ESP32 TRM for I²S camera mode).

#![no_std]
extern crate alloc;

pub mod config;
pub mod conversions;
pub mod driver;
pub mod error;
pub mod sensors;

pub use esp_hal;

pub use driver::cam_hal;

// Flat re-exports for a small, stable root API (matches pre-refactor paths).
pub use driver::sccb;
pub use sensors::ov2640;
pub use sensors::ov2640::regs;
