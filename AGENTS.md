# Agent rules: ESP32 / OV2640 camera & GSM

## Language (project text)

All **human-readable text** in this repository must be **English only**: comments, doc comments, user-facing strings, log messages, `README` prose, commit messages, and agent-facing notes. Do not add non-English copy in source or docs unless it is a **verbatim quote** from upstream (e.g. Espressif symbol names or quoted identifiers).

## Camera — canonical source

All frame capture logic, DMA, I²S “LCD/CAM”, SCCB, sensor registers, and buffer sizing must be **ported verbatim** from the Espressif repository:

**https://github.com/espressif/esp32-camera**

Upstream file references are mandatory in comments on ported blocks (for example: “port of `target/esp32/ll_cam.c`, function `ll_cam_config`”).

## Camera — what is forbidden

- **Do not invent** register sequences, DMA formulas, FIFO filters, timings, GPIO matrix wiring, or I²S0 bitfields—only what exists in C and in `esp32-camera` / IDF headers referenced by the driver.
- **Do not substitute** behavior “by analogy” with another chip, HAL, or article: if it is not in the C code, it does not belong in Rust until the matching upstream fragment is ported.
- **Do not shorten** or “improve” algorithms (descriptor layout, `dma_filter`, `rx_eof_num` accounting, etc.) without a verbatim match in the C source.

## Camera — what is allowed

- Rust syntax, types, and `unsafe` where C is implicit; `esp-hal` / PAC wrappers **only** if they program the same registers and values as in C.
- Rust-style names (`snake_case`) while preserving **one-to-one** meaning and operation order; comments keep the original C names.
- Minimal adaptations for `no_std` / no FreeRTOS, **with an explicit pointer** to the replaced C fragment (queues, tasks, `ets_delay` → project equivalent).

## GSM — canonical source

SIM800 (and related modem) AT command flows, GPRS attach/detach sequences, and TCP/HTTP behavior being ported must be **traced to** the TinyGSM project:

**https://github.com/vshymanskyy/TinyGSM**

Upstream file references are mandatory in comments on ported blocks (for example: “port of `TinyGsmClientSIM800.h`, method `gprsConnect`”).

## GSM — what is forbidden

- **Do not invent** AT command sequences, expected responses, timeouts, or modem state machines—only what exists in TinyGSM or in modem documentation already relied on by that upstream code.
- **Do not substitute** behavior “by analogy” with another modem module or library: if it is not in TinyGSM (or the same datasheet fragments TinyGSM uses), it does not belong in Rust until the matching upstream fragment is ported.
- **Do not reorder** or “improve” AT dialogues (connection setup, CGATT/CIP*, PPP prelude, etc.) without a verbatim match in the TinyGSM source.

## GSM — what is allowed

- Rust syntax, async I/O (`embedded-io-async`), and error types where Arduino/TinyGSM is synchronous or implicit.
- Rust-style names while preserving **one-to-one** meaning and command order; comments keep the original TinyGSM class / method / macro names.
- Minimal adaptations for `no_std` / Embassy, **with an explicit pointer** to the replaced upstream fragment (Arduino `delay`, `Stream` helpers, etc.).

## Repository scope

These rules primarily apply to:

- `crates/esp32-camera-rs/`
- `crates/openbirdhouse/src/camera/` (sensor/DMA port, `hardware.rs` pin bundle, `capture.rs` JPEG policy / mutexed bus)
- `crates/esp32-gsm-rs/`
- `crates/openbirdhouse/src/network/cellular/` (`gsm.rs`, `gsm_transport.rs`) and other code that drives the SIM800 path built on this crate

## When context is missing

- **Camera:** read the original C in `esp32-camera` (and `esp-idf` where it is included). Do not fill gaps by guessing: either port the next upstream fragment, or leave an explicit `todo` / blocker with a file reference.
- **GSM:** read the corresponding headers and modules in TinyGSM (e.g. `src/TinyGsmClientSIM800.h`). Same rule: port the next upstream fragment or leave an explicit `todo` / blocker with a file reference.
