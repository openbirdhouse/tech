//! DMA buffer sizing — port of `ll_cam_dma_sizes` / `cam_dma_config` fragments from
//! [`target/esp32/ll_cam.c`](https://github.com/espressif/esp32-camera/blob/master/target/esp32/ll_cam.c)
//! and [`cam_hal.c`](https://github.com/espressif/esp32-camera/blob/master/driver/cam_hal.c).
//!
//! The full `ll_cam_calc_rgb_dma` (RAW/YUV) path depends on sample/byte units across branches;
//! for reliability **JPEG** mode (`jpeg_mode`) is fully spelled out here, as in upstream for ESP32.

/// Default values from esp32-camera Kconfig.
pub const CAMERA_DMA_BUFFER_SIZE_MAX: usize = 32768;
pub const LCD_CAM_DMA_NODE_BUFFER_MAX_SIZE: usize = 2048;

/// Layout result (all sizes in **bytes**, after multiplying by the FIFO element size as in the C driver).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmaBufferLayout {
    pub dma_buffer_size: usize,
    pub dma_half_buffer_size: usize,
    pub dma_node_buffer_size: usize,
    pub dma_half_buffer_cnt: usize,
    pub dma_node_cnt: usize,
    pub frame_copy_cnt: usize,
}

/// JPEG on ESP32: fixed constants from `ll_cam_dma_sizes()` with `jpeg_mode` — `target/esp32/ll_cam.c`.
///
/// `recv_size` matches `cam_obj->recv_size` after `cam_config()` in `driver/cam_hal.c`:
/// for JPEG with `CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE_AUTO` it is `width * height / 5`, else `CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE`.
pub fn dma_sizes_jpeg(recv_size: usize) -> DmaBufferLayout {
    let dma_half_buffer_cnt = 8usize;
    let dma_node_buffer_size = 2048usize;
    let dma_half_buffer_size = dma_node_buffer_size * 2;
    let dma_buffer_size = dma_half_buffer_cnt * dma_half_buffer_size;
    let dma_node_cnt = dma_buffer_size / dma_node_buffer_size;
    let frame_copy_cnt = recv_size / dma_half_buffer_size.max(1);
    DmaBufferLayout {
        dma_buffer_size,
        dma_half_buffer_size,
        dma_node_buffer_size,
        dma_half_buffer_cnt,
        dma_node_cnt,
        frame_copy_cnt,
    }
}

/// As in `cam_task` (`cam_hal.c`): `(dma_half_buffer_size * fb_bpp) / (dma_bytes_per_item * in_bpp)`.
pub fn pixels_per_dma_half(
    dma_half_buffer_size: usize,
    fb_bytes_per_pixel: usize,
    dma_bytes_per_item: usize,
    in_bytes_per_pixel: usize,
) -> usize {
    let d = dma_bytes_per_item.max(1) * in_bytes_per_pixel.max(1);
    (dma_half_buffer_size * fb_bytes_per_pixel) / d
}
