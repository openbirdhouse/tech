//! JPEG capture policy on the mutexed SCCB/DMA path: production VGA upload and optional dev HTTP `/photo` (`indoor-test`).

extern crate alloc;

use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::RefCell;

use critical_section::Mutex;
use embassy_time::{Duration, Timer};
use esp32_camera_rs::ov2640::{Ov2640JpegFramesize, Ov2640OutputScale, OV2640_SCCB_ADDR};
use esp_hal::delay::Delay;

#[cfg(feature = "indoor-test")]
use serde::Deserialize;

use super::{AiThinkerCameraBus, AiThinkerCameraHardware, CameraInitError};

static BUS: Mutex<RefCell<Option<AiThinkerCameraBus<'static>>>> = Mutex::new(RefCell::new(None));

#[cfg(feature = "indoor-test")]
#[derive(Debug, Default, Deserialize)]
#[serde(default)]
pub struct PhotoQuery {
    #[serde(alias = "size")]
    pub framesize: Option<String>,
    pub quality: Option<i32>,
    pub brightness: Option<i32>,
    pub contrast: Option<i32>,
    pub saturation: Option<i32>,
    pub gainceiling: Option<i32>,
    pub special_effect: Option<i32>,
    pub wb_mode: Option<i32>,
    pub ae_level: Option<i32>,
    pub agc_gain: Option<i32>,
    pub aec_value: Option<i32>,
    pub hmirror: Option<i32>,
    pub vflip: Option<i32>,
    pub colorbar: Option<i32>,
    pub awb: Option<i32>,
    pub aec: Option<i32>,
    pub agc: Option<i32>,
    pub awb_gain: Option<i32>,
    pub aec2: Option<i32>,
    pub dcw: Option<i32>,
    pub bpc: Option<i32>,
    pub wpc: Option<i32>,
    pub raw_gma: Option<i32>,
    pub lenc: Option<i32>,
}

#[cfg(feature = "indoor-test")]
fn framesize_from_query(q: &PhotoQuery) -> Ov2640JpegFramesize {
    let s = q.framesize.as_deref().unwrap_or("vga").trim();
    if s.eq_ignore_ascii_case("qvga") {
        Ov2640JpegFramesize::QVGA
    } else if s.eq_ignore_ascii_case("cif") {
        Ov2640JpegFramesize::CIF
    } else {
        Ov2640JpegFramesize::VGA
    }
}

fn control_pairs_defaults() -> Vec<(&'static str, i32)> {
    vec![
        ("quality", 10),
        ("brightness", 0),
        ("contrast", 1),
        ("saturation", 0),
        ("gainceiling", 6),
        ("special_effect", 0),
        ("wb_mode", 0),
        ("ae_level", 0),
        ("agc_gain", 10),
        ("aec_value", 600),
        ("hmirror", 0),
        ("vflip", 0),
        ("colorbar", 0),
        ("awb", 1),
        ("aec", 1),
        ("agc", 1),
        ("awb_gain", 1),
        ("aec2", 0),
        ("dcw", 1),
        ("bpc", 1),
        ("wpc", 1),
        ("raw_gma", 1),
        ("lenc", 1),
    ]
}

#[cfg(feature = "indoor-test")]
fn control_pairs_from_query(q: &PhotoQuery) -> Vec<(&'static str, i32)> {
    vec![
        ("quality", q.quality.unwrap_or(10)),
        ("brightness", q.brightness.unwrap_or(0)),
        ("contrast", q.contrast.unwrap_or(1)),
        ("saturation", q.saturation.unwrap_or(0)),
        ("gainceiling", q.gainceiling.unwrap_or(6)),
        ("special_effect", q.special_effect.unwrap_or(0)),
        ("wb_mode", q.wb_mode.unwrap_or(0)),
        ("ae_level", q.ae_level.unwrap_or(0)),
        ("agc_gain", q.agc_gain.unwrap_or(10)),
        ("aec_value", q.aec_value.unwrap_or(600)),
        ("hmirror", q.hmirror.unwrap_or(0)),
        ("vflip", q.vflip.unwrap_or(0)),
        ("colorbar", q.colorbar.unwrap_or(0)),
        ("awb", q.awb.unwrap_or(1)),
        ("aec", q.aec.unwrap_or(1)),
        ("agc", q.agc.unwrap_or(1)),
        ("awb_gain", q.awb_gain.unwrap_or(1)),
        ("aec2", q.aec2.unwrap_or(0)),
        ("dcw", q.dcw.unwrap_or(1)),
        ("bpc", q.bpc.unwrap_or(1)),
        ("wpc", q.wpc.unwrap_or(1)),
        ("raw_gma", q.raw_gma.unwrap_or(1)),
        ("lenc", q.lenc.unwrap_or(1)),
    ]
}

/// # Safety
/// `hw` must be `AiThinkerCameraHardware<'static>` (typically `transmute` from `Peripherals` in `main`).
pub async unsafe fn try_init_camera(
    delay: &mut Delay,
    hw: AiThinkerCameraHardware<'static>,
) -> Result<(), CameraInitError> {
    let AiThinkerCameraHardware {
        ledc,
        xclk_pin,
        i2c0,
        sda,
        scl,
        pwdn_pin,
        i2s0,
        p5,
        p18,
        p19,
        p21,
        p36,
        p39,
        p34,
        p35,
        p22,
        p23,
        p25,
    } = hw;

    let bus = super::try_init_for_ai_thinker_take_bus(
        delay, ledc, xclk_pin, i2c0, sda, scl, pwdn_pin,
    )?;

    match unsafe {
        super::jpeg_dma_prepare_hardware_ai_thinker(
            i2s0,
            p5,
            p18,
            p19,
            p21,
            p36,
            p39,
            p34,
            p35,
            p22,
            p23,
            p25,
            super::JPEG_RECV_SIZE_AUTO_MAX,
        )
    } {
        Ok(()) => {}
        Err(e) => {
            log::warn!("camera: JPEG DMA init failed ({e})");
        }
    }

    critical_section::with(|cs| {
        *BUS.borrow_ref_mut(cs) = Some(bus);
    });

    Ok(())
}

/// VGA JPEG with default OV2640 controls for the upload path.
pub async fn capture_jpeg_for_upload() -> Result<Vec<u8>, String> {
    let pairs = control_pairs_defaults();
    capture_jpeg_inner(Ov2640JpegFramesize::VGA, &pairs).await
}

/// JPEG capture from query parameters (`indoor-test` / dev_http `/photo` only).
#[cfg(feature = "indoor-test")]
pub async fn capture_jpeg_for_query(q: &PhotoQuery) -> Result<Vec<u8>, String> {
    let fs = framesize_from_query(q);
    let pairs = control_pairs_from_query(q);
    capture_jpeg_inner(fs, &pairs).await
}

async fn capture_jpeg_inner(
    fs: Ov2640JpegFramesize,
    pairs: &[(&'static str, i32)],
) -> Result<Vec<u8>, String> {
    if !super::jpeg_dma_is_prepared() {
        return Err(String::from("JPEG DMA hardware not initialized"));
    }

    let mut bus = match critical_section::with(|cs| BUS.borrow_ref_mut(cs).take()) {
        Some(b) => b,
        None => return Err(String::from("camera bus not initialized")),
    };

    let mut delay = Delay::new();
    let apply_err: Option<String> = if let Err(e) = fs.apply(&mut bus.i2c, &mut delay, OV2640_SCCB_ADDR) {
        Some(format!("framesize {}: {:?}", fs.label, e))
    } else {
        let settle_ms = if fs.scale == Ov2640OutputScale::Svga {
            100u64
        } else {
            40u64
        };
        Timer::after(Duration::from_millis(settle_ms)).await;

        let mut ctl_err = None;
        for (var, val) in pairs {
            if let Err(e) = bus.set_control(var, *val) {
                ctl_err = Some(format!("{}={}: {:?}", var, val, e));
                break;
            }
            Timer::after(Duration::from_millis(25)).await;
        }
        if let Some(e) = ctl_err {
            Some(e)
        } else {
            let mut jpeg_res =
                unsafe { super::try_dma_jpeg_capture_again(&mut delay, fs.jpeg_recv_auto).await };
            if jpeg_res.is_err() {
                Timer::after(Duration::from_millis(40)).await;
                jpeg_res = unsafe { super::try_dma_jpeg_capture_again(&mut delay, fs.jpeg_recv_auto).await };
            }
            match jpeg_res {
                Ok(jpeg) => {
                    critical_section::with(|cs| {
                        *BUS.borrow_ref_mut(cs) = Some(bus);
                    });
                    return Ok(jpeg);
                }
                Err(e) => {
                    super::log_ov2640_after_jpeg_dma_fail(&mut bus.i2c);
                    Some(String::from(e))
                }
            }
        }
    };

    critical_section::with(|cs| {
        *BUS.borrow_ref_mut(cs) = Some(bus);
    });

    Err(apply_err.expect("success returns early"))
}
