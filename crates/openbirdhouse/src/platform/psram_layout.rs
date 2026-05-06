//! Map **all** usable SPIRAM into the global allocator as one **external** region.
//!
//! Internal `dram_seg` `.bss` competes with the main CPU stack (`esp_hal` `stack.x`). Large buffers should
//! come from this PSRAM-backed heap (`alloc` / `Vec`) instead of fixed `.bss` reservations.
//!
//! We do **not** carve out fixed sub-ranges here: the firmware does not “secretly” consume PSRAM; anything
//! you need (JPEG scratch, log ring, WiFi) competes fairly on the same external heap. If that exhausts,
//! allocation fails — same as any other OOM.

use core::mem;

use esp_alloc::{HeapRegion, MemoryCapability, HEAP};
use esp_hal::peripherals::PSRAM;
use esp_hal::psram::{Psram, PsramConfig};

/// Soft cap for JPEG assembly scratch reservation (`try_reserve_exact`).
///
/// VGA JPEG on the wire often exceeds `width * height / 5`; `esp32-camera` framebuffer sizing is typically
/// hundreds of KiB. Keep this **above** one `dma_sizes_jpeg` filtered step (`dma_half_buffer_size / 4`, 1024 B on
/// ESP32) past `floor(cap / piece_len)` so assembly never stops on the byte guard before `verify_jpeg_eoi` sees EOI.
pub const PSRAM_FRAME_HEAP_CAP: usize = 384 * 1024;

/// Soft cap for the in-memory log ring (`Vec` capacity in [`crate::platform::log_buffer`]).
pub const PSRAM_LOG_RING_CAP: usize = 64 * 1024;

/// # Safety
/// Call **once** after [`esp_alloc::heap_allocator!`] has registered the internal (reclaimed) region.
pub unsafe fn try_init_psram_external_heap(psram: PSRAM<'static>) -> Result<(), &'static str> {
    let psram_dev = Psram::new(psram, PsramConfig::default());
    let (base, total) = psram_dev.raw_parts();
    if base.is_null() || total == 0 {
        return Err("PSRAM not mapped (missing chip or init failed)");
    }

    unsafe {
        HEAP.add_region(HeapRegion::new(
            base,
            total,
            MemoryCapability::External.into(),
        ));
    }

    mem::forget(psram_dev);
    Ok(())
}
