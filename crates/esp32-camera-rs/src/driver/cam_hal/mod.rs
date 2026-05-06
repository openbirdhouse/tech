//! Camera HAL: DMA rings, buffer sizes, JPEG markers, FIFO unpack — logic from
//! [`driver/cam_hal.c`](https://github.com/espressif/esp32-camera/blob/master/driver/cam_hal.c)
//! and [`target/esp32/ll_cam.c`](https://github.com/espressif/esp32-camera/blob/master/target/esp32/ll_cam.c).
//!
//! There is **no** binding to FreeRTOS, queues, or I²S registers here — firmware must hook those up
//! (`in_suc_eof` interrupts, VSYNC, start/stop `ll_cam_*`) using the same sizes and filters.

pub mod dma_filter;
pub mod jpeg_probe;
pub mod lldesc;
pub mod sizing;

pub use dma_filter::{dma_filter_jpeg, dma_filter_jpeg_lane};
pub use jpeg_probe::{
    jpeg_first_valid_raster_end, jpeg_has_start_of_scan, jpeg_sof0_dimensions, verify_jpeg_eoi,
    verify_jpeg_soi, verify_jpeg_soi_last, JPEG_EOI, JPEG_SOI,
};
pub use lldesc::{allocate_dma_ring, pack_dw0, Lldesc};
pub use sizing::{
    dma_sizes_jpeg, pixels_per_dma_half, CAMERA_DMA_BUFFER_SIZE_MAX,
    LCD_CAM_DMA_NODE_BUFFER_MAX_SIZE, DmaBufferLayout,
};
