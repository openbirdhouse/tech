//! In-memory log ring: UTF-8 bytes ending with `\n`. When the next line would not fit, the buffer is cleared
//! then the line is appended (truncated if still oversized).
//!
//! Storage is a [`alloc::vec::Vec`] allocated from the global heap (SPIRAM after [`crate::platform::psram_layout::try_init_psram_external_heap`]).

extern crate alloc;

use alloc::vec::Vec;
use core::cell::RefCell;
use core::fmt::Write as _;

use critical_section::Mutex;

static LOG: Mutex<RefCell<Option<Vec<u8>>>> = Mutex::new(RefCell::new(None));

/// Pre-allocate the log ring (`capacity` bytes, length 0). Call after PSRAM heap is registered, before [`init`].
pub fn init_storage(capacity: usize) -> Result<(), &'static str> {
    let mut v = Vec::new();
    if v.try_reserve_exact(capacity).is_err() {
        return Err("log_buffer: try_reserve_exact failed");
    }
    critical_section::with(|cs| {
        *LOG.borrow_ref_mut(cs) = Some(v);
    });
    Ok(())
}

/// One consistent copy of the entire ring for streaming (e.g. `GET /logs`) while logging continues.
#[cfg(feature = "indoor-test")]
pub fn snapshot() -> Vec<u8> {
    critical_section::with(|cs| {
        let slot = LOG.borrow_ref(cs);
        match slot.as_ref() {
            Some(v) => v.clone(),
            None => Vec::new(),
        }
    })
}

fn push_bytes_inner(v: &mut Vec<u8>, data: &[u8]) {
    let cap = v.capacity();
    let needed = data.len();
    if needed > cap {
        v.clear();
        let _ = v.extend_from_slice(&data[..needed.min(cap)]);
        return;
    }
    if v.len() + needed > cap {
        v.clear();
    }
    let _ = v.extend_from_slice(data);
}

/// Append one log line (should include trailing `\n`).
pub fn push_line_bytes(data: &[u8]) {
    critical_section::with(|cs| {
        let mut slot = LOG.borrow_ref_mut(cs);
        let Some(v) = slot.as_mut() else {
            return;
        };
        push_bytes_inner(v, data);
    });
}

struct BufferLogger;

impl log::Log for BufferLogger {
    fn enabled(&self, metadata: &log::Metadata<'_>) -> bool {
        metadata.level() <= log::max_level()
    }

    fn log(&self, record: &log::Record<'_>) {
        if !self.enabled(record.metadata()) {
            return;
        }

        let mut line: heapless::String<384> = heapless::String::new();
        let _ = writeln!(
            &mut line,
            "[{}] {} — {}",
            record.level(),
            record.target(),
            record.args()
        );

        // One `Printer::write_bytes` call holds esp-println's UART mutex for the whole slice.
        // Do not use `esp_println::println!` here: its `Write` impl forwards to `write_bytes` per
        // `write_str` chunk, so the lock is released between chunks and another task/core can
        // interleave output (e.g. Wi-Fi vs GSM stages).
        esp_println::Printer::write_bytes(line.as_bytes());

        push_line_bytes(line.as_bytes());
    }

    fn flush(&self) {}
}

static LOGGER: BufferLogger = BufferLogger;

/// Installs the global logger (UART via [`esp_println`] and the in-memory ring). Call once before any `log::` use.
pub fn init(level: log::LevelFilter) -> Result<(), log::SetLoggerError> {
    log::set_logger(&LOGGER)?;
    log::set_max_level(level);
    Ok(())
}
