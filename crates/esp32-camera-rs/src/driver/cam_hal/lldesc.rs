//! ESP32 legacy DMA linked-descriptor (`lldesc_t`) — port of `allocate_dma_descriptors()` from
//! [`cam_hal.c`](https://github.com/espressif/esp32-camera/blob/master/driver/cam_hal.c)
//! and the ROM format in [`lldesc.h`](https://github.com/espressif/esp-idf/blob/master/components/esp_rom/esp32/include/esp32/rom/lldesc.h).
//!
//! First word (LSB → MSB): `size` 12b, `length` 12b, `offset` 5b, `sosf`, `eof`, `owner`.

use alloc::vec::Vec;

/// Packed SLC/I²S DMA descriptor DW0 (matches `lldesc_t` on ESP32).
#[inline]
pub fn pack_dw0(size: u32, length: u32, offset: u32, sosf: u32, eof: u32, owner: u32) -> u32 {
    (size & 0xfff)
        | ((length & 0xfff) << 12)
        | ((offset & 0x1f) << 24)
        | ((sosf & 1) << 29)
        | ((eof & 1) << 30)
        | ((owner & 1) << 31)
}

/// One descriptor ring entry (12 bytes on Xtensa ESP32).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Lldesc {
    pub dw0: u32,
    pub buf: *mut u8,
    pub empty: u32,
}

impl Lldesc {
    pub fn set_chain_link(&mut self, next: *const Lldesc) {
        self.empty = next as u32;
    }
}

/// Descriptor ring: same algorithm as in C — `empty` points to the next entry (last → first).
///
/// `node_size` — buffer segment size per node (bytes), as in `allocate_dma_descriptors(..., size, buffer)`.
///
/// **Important:** `Vec<Lldesc>` memory on ESP32 must be DMA-capable (internal SRAM);
/// use an allocator with `MALLOC_CAP_DMA` when you wire it to the global allocator.
pub fn allocate_dma_ring(count: usize, node_size: u16, buffer: *mut u8) -> Option<Vec<Lldesc>> {
    if count == 0 || buffer.is_null() {
        return None;
    }
    let mut dma = Vec::with_capacity(count);
    let node_sz = u32::from(node_size);
    for x in 0..count {
        let dw0 = pack_dw0(node_sz, 0, 0, 0, 0, 1);
        let buf = unsafe { buffer.byte_add(node_size as usize * x) };
        dma.push(Lldesc {
            dw0,
            buf,
            empty: 0,
        });
    }
    let base = dma.as_mut_ptr();
    for x in 0..count {
        let next = unsafe { base.add((x + 1) % count) };
        dma[x].empty = next as u32;
    }
    Some(dma)
}
