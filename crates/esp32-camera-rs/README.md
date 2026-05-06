# esp32-camera-rs

`#![no_std]` helper crate for bringing up an **OV2640** image sensor over **SCCB** (I²C-compatible) on classic **ESP32**, aligned with Espressif [`esp-hal`](https://github.com/esp-rs/esp-hal) **1.1**.

Register tables for the default **CIF** profile match Espressif [`esp32-camera`](https://github.com/espressif/esp32-camera) (`ov2640_settings_cif`); the Rust `include!` slices live in this crate (`settings_*.inc.rs`).

## Quick start (sensor over SCCB)

This crate does **not** configure GPIO matrix or I²S camera mode; it only runs the same SCCB sequences as upstream `ov2640.c`. After you construct an `embedded_hal::i2c::I2c` implementation and a `DelayNs` implementation from your board setup:

```rust
use esp32_camera_rs::ov2640::{
    self, Ov2640JpegFramesize, OV2640_SCCB_ADDR,
};

// Optional: fail fast if the bus address or sensor is wrong.
let id = ov2640::verify(i2c, OV2640_SCCB_ADDR)?;

// Software reset + load Espressif’s default CIF table (`ov2640_settings_cif`).
ov2640::reset_and_load_cif(i2c, delay, OV2640_SCCB_ADDR)?;

// JPEG window + PLL path for a known framesize (QVGA / CIF / VGA presets).
Ov2640JpegFramesize::QVGA.apply(i2c, delay, OV2640_SCCB_ADDR)?;
```

Lower-level pieces are available if you assemble the sequence yourself:

```rust
use esp32_camera_rs::ov2640;
use esp32_camera_rs::driver::sccb::{read_reg, write_reg};

write_reg(i2c, OV2640_SCCB_ADDR, ov2640::regs::BANK_SEL, ov2640::BANK_SENSOR)?;
let pid = read_reg(i2c, OV2640_SCCB_ADDR, ov2640::REG_PID)?;
```

Runtime tuning goes through `ov2640::set_control_by_name` and helpers in `ov2640::controls`.

## Board pins

[`config::CameraPins`](src/config.rs) is a **logical** map of GPIO numbers for your PCB; it does not initialize peripherals. Fill it in where you document or pass routing into your firmware setup:

```rust
use esp32_camera_rs::config::CameraPins;

let _pins = CameraPins {
    pwdn_gpio: None,
    reset_gpio: Some(16),
    sda_gpio: 26,
    scl_gpio: 27,
    xclk_gpio: 0,
    d7_gpio: 35,
    d6_gpio: 34,
    d5_gpio: 39,
    d4_gpio: 36,
    d3_gpio: 21,
    d2_gpio: 19,
    d1_gpio: 18,
    d0_gpio: 5,
    vsync_gpio: 25,
    href_gpio: 23,
    pclk_gpio: 22,
};
```

## Portable DMA / JPEG helpers (`cam_hal`)

[`driver::cam_hal`](src/driver/cam_hal) mirrors Espressif `cam_hal.c` / `ll_cam.c` pieces that do **not** touch FreeRTOS or I²S registers: linked descriptors, JPEG buffer sizing, SOI/EOI checks, and FIFO filters. Use them when your firmware feeds DMA buffers from the camera ISR:

```rust
use esp32_camera_rs::cam_hal::{
    dma_filter_jpeg,
    dma_sizes_jpeg,
    verify_jpeg_soi,
    DmaBufferLayout,
};
```

I²S parallel camera mode, VSYNC GPIO, and EOF interrupts stay in application code; see [esp-hal I2S parallel docs](https://docs.espressif.com/projects/rust/esp-hal/1.1.0/esp32/esp_hal/i2s/parallel/index.html) (ESP32).

## Layout (vs upstream esp32-camera)

| Upstream (C) | This crate (Rust) |
|----------------|---------------------|
| `driver/sccb.c` | [`src/driver/sccb.rs`](src/driver/sccb.rs) |
| `driver/cam_hal.c` + DMA in `ll_cam.c` | [`src/driver/cam_hal/`](src/driver/cam_hal) (`lldesc`, JPEG sizing, SOI/EOI, `dma_filter_jpeg`) |
| `driver/esp_camera.c`, `cam_hal.c`, … | (future) `src/driver/…` |
| `sensors/ov2640.c` | [`src/sensors/ov2640/mod.rs`](src/sensors/ov2640/mod.rs) |
| `sensors/private_include/ov2640_regs.h` | [`src/sensors/ov2640/regs.rs`](src/sensors/ov2640/regs.rs) |
| `sensors/private_include/ov2640_settings.h` | [`src/sensors/ov2640/settings.rs`](src/sensors/ov2640/settings.rs) + `settings_*.inc.rs` (`cif`, `jpeg3`, `to_cif`, `set_window_cif_jpeg_tail`) |
| `conversions/*` | [`src/conversions/`](src/conversions) (stubs) |

The crate root re-exports `sccb`, `ov2640`, and `regs` for a short `use esp32_camera_rs::ov2640` path, and re-exports [`esp_hal`](https://docs.espressif.com/projects/rust/esp-hal/) as `esp32_camera_rs::esp_hal`.

## Implemented

- SCCB read/write and bank-aware register tables
- `detect` / `verify` using `REG_PID` (`0x26`)
- Software reset + `OV2640_SETTINGS_CIF` load (`reset_and_load_cif`)
- `apply_settings_jpeg3` + `apply_set_window_cif_jpeg` — same as `set_pixformat(JPEG)` and the tail of `set_framesize(CIF)` / `set_window` in `ov2640.c` (PLL `CLKRC`/`R_DVP_SP`, CIF window)
- [`config::CameraPins`](src/config.rs) for PCB routing
- `cam_hal`: `lldesc` ring sizing, `dma_filter_jpeg` / `dma_filter_jpeg_lane`, JPEG SOI/EOI helpers
- `ov2640::controls`: brightness/contrast/saturation/quality/AEC/AGC/mirroring/effects, etc. (same as CameraWebServer `var`/`val`); tables in `tuning_tables.inc.rs` (same source as upstream `ov2640_settings.h`)

## Next (not in this crate yet)

- Full `esp_camera` port (queues, `cam_task`, GPIO reset where present, all sensors).

## License

- Original Rust code in this crate: **MIT** ([`LICENSE`](../../LICENSE); Copyright Artemiy Davydov).
- Portions ported from Espressif [`esp32-camera`](https://github.com/espressif/esp32-camera) are used under **Apache-2.0** ([`LICENSE-APACHE-2.0.txt`](../../LICENSE-APACHE-2.0.txt)).
- Register blobs trace upstream paths that include **OpenMV**-licensed sensor tables in Espressif’s tree; see [`NOTICE`](../../NOTICE).
