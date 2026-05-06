//! Unpack I²S FIFO words into frame bytes — port of `ll_cam_dma_filter_jpeg` from
//! [`target/esp32/ll_cam.c`](https://github.com/espressif/esp32-camera/blob/master/target/esp32/ll_cam.c).

/// Port of `ll_cam_dma_filter_jpeg`: returns the number of **`dma_elem_t` elements** (as in C), not `dst` bytes.
pub fn dma_filter_jpeg(dst: &mut [u8], src: &[u8]) -> usize {
    let elements = src.len() / 4;
    let end = elements / 4;
    let mut src_off = 0usize;
    let mut dst_off = 0usize;
    for _ in 0..end {
        for _ in 0..4 {
            let Some(chunk) = src.get(src_off..src_off + 4) else {
                return elements;
            };
            if dst_off >= dst.len() {
                return elements;
            }
            let w = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            let bytes = w.to_le_bytes();
            dst[dst_off] = bytes[2];
            src_off += 4;
            dst_off += 1;
        }
    }
    elements
}

/// Same `SM_0A00_0B00` packing as `dma_filter_jpeg`, but the frame byte is `chunk[lane]` (0..4).
/// For ESP32-CAM / `ll_cam`, `lane == 2` is typical (`sample1` in `dma_elem_t`).
pub fn dma_filter_jpeg_lane(dst: &mut [u8], src: &[u8], lane: u8) -> usize {
    let lane = lane as usize;
    if lane >= 4 {
        return 0;
    }
    let elements = src.len() / 4;
    let end = elements / 4;
    let mut src_off = 0usize;
    let mut dst_off = 0usize;
    for _ in 0..end {
        for _ in 0..4 {
            let Some(chunk) = src.get(src_off..src_off + 4) else {
                return elements;
            };
            if dst_off >= dst.len() {
                return elements;
            }
            dst[dst_off] = chunk[lane];
            src_off += 4;
            dst_off += 1;
        }
    }
    elements
}
