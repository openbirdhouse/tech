//! OV2640 + JPEG capture — ports [`esp32_camera_rs::cam_hal`] / espressif `esp32-camera` (`ll_cam.c`, `cam_hal.c`).

extern crate alloc;

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cell::RefCell;
use core::mem;

use critical_section::Mutex;
use embedded_hal::delay::DelayNs;
use esp32_camera_rs::cam_hal::{
    DmaBufferLayout, Lldesc, allocate_dma_ring, dma_filter_jpeg, dma_sizes_jpeg,
    jpeg_has_start_of_scan, jpeg_sof0_dimensions, verify_jpeg_soi, JPEG_EOI, JPEG_SOI,
};
use esp32_camera_rs::config::CameraPins;

use esp32_camera_rs::ov2640::{self, OV2640_SCCB_ADDR};

use esp_hal::Blocking;
use esp_hal::delay::Delay;
use esp_hal::gpio::{
    DriveMode, Input, InputConfig, InputSignal, Level, Output, OutputConfig, Pull,
};
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::ledc::{
    HighSpeed, Ledc,
    channel::{self, ChannelIFace},
    timer::{self, HSClockSource, TimerIFace},
};
use embassy_time::{Duration, Timer};
use esp_hal::peripherals::I2S0;
use esp_hal::time::Rate;
use esp32::i2s0::RegisterBlock;

/// AI-Thinker ESP32-CAM pinout (GPIO numbers). For another board, change pins and the call site in [`try_init_for_ai_thinker`].
pub const AI_THINKER_CAM_PINS: CameraPins = CameraPins {
    pwdn_gpio: Some(32),
    reset_gpio: None,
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

/// XCLK frequency as in `camera_example_config` — `driver/include/esp_camera.h` (`xclk_freq_hz = 20000000`).
pub const XCLK_FREQ_HZ: u32 = 20_000_000;

/// With `CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE_AUTO`: `recv_size = width * height / 5` — `driver/cam_hal.c` (`cam_config`).
/// `FRAMESIZE_CIF` = 400×296 — `driver/include/sensor.h`; `resolution[]` table — `driver/sensor.c`.
#[allow(dead_code)]
pub const JPEG_RECV_SIZE_AUTO_CIF: usize = 400usize * 296usize / 5usize;

/// Largest `recv_size` we use (VGA 640×480 / 5) — caps returned JPEG length and assembly `recv_size`.
pub const JPEG_RECV_SIZE_AUTO_MAX: usize = 640usize * 480usize / 5usize;

/// Max assembly scratch bytes for one capture (`try_reserve_exact`); align with [`crate::platform::psram_layout::PSRAM_FRAME_HEAP_CAP`].
pub const JPEG_FRAME_BUFFER_BYTES: usize = crate::platform::psram_layout::PSRAM_FRAME_HEAP_CAP;

/// Largest JPEG length we accept from assembly (same cap as scratch).
pub const JPEG_FRAME_MAX: usize = JPEG_FRAME_BUFFER_BYTES;

/// DMA pull stride during marker scans (ring is 8 halves; long scans must interleave `take`).
const JPEG_SCAN_DMA_DRAIN_STRIDE: usize = 24usize;

/// ESP32 JPEG `dma_sizes_jpeg`: `dma_buffer_size` is always `8 × 4 KiB` half-buffers — `esp32_camera_rs` `cam_hal::sizing`.
pub const JPEG_DMA_BUFFER_BYTES: usize = 32768;

/// Reclaimed DRAM2 (`dram2_seg` in `esp-hal` `memory.x`) is **98 768** B. DMA workspace is a static in `.dram2_uninit`;
/// the rest is the global heap — must fit together.
pub const JPEG_RECLAIMED_HEAP_BYTES: usize = 63 * 1024;

/// Static DMA ring buffer (not from `alloc`): `mem::forget` on a heap `Vec` made those 32 KiB unusable for JPEG `Vec` growth.
#[unsafe(link_section = ".dram2_uninit")]
static mut JPEG_DMA_WORKSPACE: core::mem::MaybeUninit<[u8; JPEG_DMA_BUFFER_BYTES]> =
    core::mem::MaybeUninit::uninit();

#[inline]
#[allow(unsafe_op_in_unsafe_fn)] // `addr_of_mut!` of `static mut` for DMA base pointer
unsafe fn jpeg_dma_workspace_ptr() -> *mut u8 {
    (*core::ptr::addr_of_mut!(JPEG_DMA_WORKSPACE))
        .as_mut_ptr()
        .cast::<u8>()
}

#[derive(Debug)]
pub enum CameraInitError {
    #[allow(dead_code)]
    I2cConfig(esp_hal::i2c::master::ConfigError),
    #[allow(dead_code)]
    LedcTimer(esp_hal::ledc::timer::Error),
    #[allow(dead_code)]
    LedcChannel(esp_hal::ledc::channel::Error),
    #[allow(dead_code)]
    Ov2640(esp32_camera_rs::error::Ov2640Error<esp_hal::i2c::master::Error>),
}

/// XCLK for OV2640 — port `camera_example_config` / `driver/xclk.c` (LEDC). GPIO0 on AI-Thinker; clock kept via [`mem::forget`].
fn start_xclk_ledc(
    ledc: esp_hal::peripherals::LEDC,
    xclk_pin: esp_hal::peripherals::GPIO0,
) -> Result<(), CameraInitError> {
    let ledc = Ledc::new(ledc);
    let mut htimer = ledc.timer::<HighSpeed>(timer::Number::Timer0);
    htimer
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty1Bit,
            clock_source: HSClockSource::APBClk,
            frequency: Rate::from_hz(XCLK_FREQ_HZ),
        })
        .map_err(CameraInitError::LedcTimer)?;

    let mut xclk = ledc.channel::<HighSpeed>(channel::Number::Channel0, xclk_pin);
    xclk.configure(channel::config::Config {
        timer: &htimer,
        duty_pct: 50,
        drive_mode: DriveMode::PushPull,
    })
    .map_err(CameraInitError::LedcChannel)?;

    mem::forget(xclk);
    mem::forget(htimer);
    mem::forget(ledc);
    Ok(())
}

/// SCCB + PWDN after [`try_init_for_ai_thinker_take_bus`] — keep `pwdn` low while using `i2c`.
pub struct AiThinkerCameraBus<'a> {
    pub i2c: I2c<'a, Blocking>,
    /// Must stay in scope — PWDN low while the sensor is used.
    #[allow(dead_code)]
    pub pwdn: Output<'a>,
}

impl<'a> AiThinkerCameraBus<'a> {
    /// Same `var` / `val` as CameraWebServer `/control` — [`esp32_camera_rs::ov2640::set_control_by_name`].
    pub fn set_control(&mut self, var: &str, val: i32) -> Result<(), CameraInitError> {
        ov2640::set_control_by_name(&mut self.i2c, OV2640_SCCB_ADDR, var, val)
            .map_err(CameraInitError::Ov2640)
    }
}

/// SCCB + PWDN sequence and sensor reset as in `camera_probe()` — `driver/esp_camera.c`.
///
/// Returns I²C + PWDN so you can call [`AiThinkerCameraBus::set_control`] between captures.
pub fn try_init_for_ai_thinker_take_bus<'a>(
    delay: &mut Delay,
    ledc: esp_hal::peripherals::LEDC<'a>,
    xclk_pin: esp_hal::peripherals::GPIO0<'a>,
    i2c0: esp_hal::peripherals::I2C0<'a>,
    sda: esp_hal::peripherals::GPIO26<'a>,
    scl: esp_hal::peripherals::GPIO27<'a>,
    pwdn_pin: esp_hal::peripherals::GPIO32<'a>,
) -> Result<AiThinkerCameraBus<'a>, CameraInitError> {
    // `camera_probe`: `CAMERA_ENABLE_OUT_CLOCK` before SCCB
    start_xclk_ledc(ledc, xclk_pin)?;

    // `camera_probe`: `SCCB_Init` before PWDN/RESET lines
    let i2c_cfg = I2cConfig::default().with_frequency(Rate::from_hz(
        // `CONFIG_SCCB_CLK_FREQ` default 100000 — esp32-camera `Kconfig`; `SCCB_FREQ` in `driver/sccb.c`
        100_000,
    ));
    let mut i2c = I2c::new(i2c0, i2c_cfg)
        .map_err(CameraInitError::I2cConfig)?
        .with_sda(sda)
        .with_scl(scl);

    // `esp_camera.c` `camera_probe`: PWDN — «logic is inverted compared to reset pin»:
    // `gpio_set_level(pwdn, 1); vTaskDelay(10); gpio_set_level(pwdn, 0); vTaskDelay(10);`
    let mut pwdn = Output::new(pwdn_pin, Level::High, OutputConfig::default());
    delay.delay_ms(10);
    pwdn.set_low();
    delay.delay_ms(10);

    // After PWDN/RESET: `vTaskDelay(10)` before sensor search — `esp_camera.c` `camera_probe`
    delay.delay_ms(10);

    ov2640::verify(&mut i2c, OV2640_SCCB_ADDR).map_err(CameraInitError::Ov2640)?;
    // `ov2640.c` `reset`: COM7_SRST, `vTaskDelay(10)`, `ov2640_settings_cif` — see `reset_and_load_cif`
    ov2640::reset_and_load_cif(&mut i2c, delay, OV2640_SCCB_ADDR)
        .map_err(CameraInitError::Ov2640)?;
    // `set_pixformat(..., PIXFORMAT_JPEG)` — `ov2640_settings_jpeg3` + `vTaskDelay(10)` in `ov2640.c`
    ov2640::apply_settings_jpeg3(&mut i2c, OV2640_SCCB_ADDR)
        .map_err(|e| CameraInitError::Ov2640(esp32_camera_rs::error::Ov2640Error::Bus(e)))?;
    delay.delay_ms(10);
    // `set_framesize(CIF)` → `set_window(..., JPEG)` — without this DVP stays non-JPEG (no SOI).
    ov2640::apply_set_window_cif_jpeg(&mut i2c, delay, OV2640_SCCB_ADDR)
        .map_err(CameraInitError::Ov2640)?;

    Ok(AiThinkerCameraBus { i2c, pwdn })
}

/// Same as [`try_init_for_ai_thinker_take_bus`] but drops the bus (XCLK and sensor stay running).
#[allow(dead_code)]
pub fn try_init_for_ai_thinker(
    delay: &mut Delay,
    ledc: esp_hal::peripherals::LEDC,
    xclk_pin: esp_hal::peripherals::GPIO0,
    i2c0: esp_hal::peripherals::I2C0,
    sda: esp_hal::peripherals::GPIO26,
    scl: esp_hal::peripherals::GPIO27,
    pwdn_pin: esp_hal::peripherals::GPIO32,
) -> Result<(), CameraInitError> {
    let _bus = try_init_for_ai_thinker_take_bus(delay, ledc, xclk_pin, i2c0, sda, scl, pwdn_pin)?;
    Ok(())
}

#[inline]
fn route_cam_in<P: esp_hal::gpio::InputPin>(pin: P, sig: InputSignal) {
    route_cam_in_pull(pin, sig, Pull::None);
}

#[inline]
fn route_cam_in_pull<P: esp_hal::gpio::InputPin>(pin: P, sig: InputSignal, pull: Pull) {
    let i = Input::new(pin, InputConfig::default().with_pull(pull));
    sig.connect_to(&i.peripheral_input());
    mem::forget(i);
}

/// `ll_cam_config` — `target/esp32/ll_cam.c`.
unsafe fn ll_cam_config(i2s: &'static RegisterBlock) {
    i2s.conf().modify(|_, w| {
        w.rx_reset().set_bit();
        w.rx_fifo_reset().set_bit();
        w
    });
    i2s.conf().modify(|_, w| {
        w.rx_reset().clear_bit();
        w.rx_fifo_reset().clear_bit();
        w
    });
    i2s.lc_conf().modify(|_, w| {
        w.in_rst().set_bit();
        w.ahbm_fifo_rst().set_bit();
        w.ahbm_rst().set_bit();
        w
    });
    i2s.lc_conf().modify(|_, w| {
        w.in_rst().clear_bit();
        w.ahbm_fifo_rst().clear_bit();
        w.ahbm_rst().clear_bit();
        w
    });

    i2s.conf().modify(|_, w| {
        w.rx_slave_mod().set_bit();
        w.rx_right_first().clear_bit();
        w.rx_msb_right().clear_bit();
        w.rx_msb_shift().clear_bit();
        w.rx_mono().clear_bit();
        w.rx_short_sync().clear_bit();
        w
    });
    i2s.conf2().modify(|_, w| {
        w.lcd_en().set_bit();
        w.camera_en().set_bit();
        w
    });
    i2s.clkm_conf().modify(|_, w| unsafe {
        w.clkm_div_a().bits(0);
        w.clkm_div_b().bits(0);
        w.clkm_div_num().bits(2);
        w
    });
    i2s.fifo_conf().modify(|_, w| unsafe {
        w.dscr_en().set_bit();
        w.rx_fifo_mod().bits(3); // `SM_0A00_0B00` — `ll_cam_set_sample_mode` JPEG in `ll_cam.c`
        w.rx_fifo_mod_force_en().set_bit();
        w
    });
    i2s.conf_chan().modify(|_, w| unsafe {
        w.rx_chan_mod().bits(1);
        w
    });
    i2s.sample_rate_conf().modify(|_, w| unsafe {
        w.rx_bits_mod().bits(0);
        w
    });
    i2s.timing().write(|w| unsafe {
        w.bits(0);
        w
    });
    i2s.timing().modify(|_, w| {
        w.rx_dsync_sw().set_bit();
        w
    });
}

/// `ll_cam_set_pin` — `ll_cam.c` (no dedicated GPIO ISR on VSYNC; matrix only).
/// VSYNC level on the pad — `GPIO.in` (`data_next`), GPIO0–31.
#[inline]
fn gpio_data_in_bit(gpio: u8) -> bool {
    let bits = unsafe { (*esp32::GPIO::PTR).in_().read().data_next().bits() };
    (bits & (1u32 << u32::from(gpio))) != 0
}

/// Same sync idea as `CAM_VSYNC_EVENT` + `GPIO_PIN_INTR_POSEDGE` in `ll_cam.c`:
/// for typical OV2640 the line is **high** between frames and **low** longer during the frame — wait for `low` first,
/// then **rising** (end of frame / start of blanking), so `ll_cam_start` lines up with upstream phase.
///
/// Uses [`Timer::after`] so the Embassy executor can run WiFi/TCP between polls (see `/photo` path).
async fn wait_vsync_low_then_rising_async(vsync_gpio: u8) -> Result<(), &'static str> {
    const SPIN_US: u64 = 5;
    let mut t = 0u32;
    while gpio_data_in_bit(vsync_gpio) {
        Timer::after(Duration::from_micros(SPIN_US)).await;
        t = t.saturating_add(1);
        if t > (500_000 / SPIN_US as u32) {
            return Err("VSYNC: stuck high");
        }
    }
    t = 0;
    let mut prev = false;
    const T2: u32 = 2_000_000 / SPIN_US as u32;
    while t <= T2 {
        Timer::after(Duration::from_micros(SPIN_US)).await;
        let now = gpio_data_in_bit(vsync_gpio);
        if !prev && now {
            Timer::after(Duration::from_micros(2)).await;
            return Ok(());
        }
        prev = now;
        t += 1;
    }
    Err("VSYNC: timeout after low, no rising edge")
}

/// Fallback if polarity or timing differs: any level transition.
async fn wait_vsync_any_edge_async(vsync_gpio: u8) -> Result<(), &'static str> {
    const SPIN_US: u64 = 5;
    const TMAX: u32 = 2_000_000 / SPIN_US as u32;
    let mut prev = gpio_data_in_bit(vsync_gpio);
    let mut t = 0u32;
    while t <= TMAX {
        Timer::after(Duration::from_micros(SPIN_US)).await;
        let now = gpio_data_in_bit(vsync_gpio);
        if now != prev {
            Timer::after(Duration::from_micros(10)).await;
            return Ok(());
        }
        prev = now;
        t += 1;
    }
    Err("VSYNC: no edges detected")
}

async fn wait_vsync_for_dma_start_async(vsync_gpio: u8) -> Result<(), &'static str> {
    match wait_vsync_low_then_rising_async(vsync_gpio).await {
        Ok(()) => Ok(()),
        Err(_) => wait_vsync_any_edge_async(vsync_gpio).await,
    }
}

/// Count level transitions on the pad (for PCLK the step must be ≪ clock period — see `delay_ns`).
fn count_gpio_edges(delay: &mut Delay, gpio: u8, iterations: u32, step_ns: u32) -> u32 {
    let mut prev = gpio_data_in_bit(gpio);
    let mut n = 0u32;
    for _ in 0..iterations {
        delay.delay_ns(step_ns);
        let now = gpio_data_in_bit(gpio);
        if now != prev {
            n = n.saturating_add(1);
        }
        prev = now;
    }
    n
}

/// ~5 ms window, 250 ns step — with DVP running, PCLK is typically MHz so there are thousands of edges.
fn dvp_pclk_edge_count_5ms(delay: &mut Delay, pclk_gpio: u8) -> u32 {
    const STEP_NS: u32 = 250;
    const ITERS: u32 = 20_000;
    count_gpio_edges(delay, pclk_gpio, ITERS, STEP_NS)
}

/// Minimum PCLK edges in ~5 ms to treat the bus as alive (below — no output, wrong pin, or `GPIO.in` not readable).
const DVP_PCLK_ALIVE_MIN_EDGES: u32 = 200;

/// PCLK edge count over ~5 ms when VSYNC wait fails — below [`DVP_PCLK_ALIVE_MIN_EDGES`] the bus is treated as dead.
pub fn log_dvp_pad_probe(delay: &mut Delay) -> u32 {
    dvp_pclk_edge_count_5ms(delay, AI_THINKER_CAM_PINS.pclk_gpio)
}

/// SCCB snapshot after JPEG capture failure (expect IMAGE_MODE `0xda` ≈ 0x12 after `jpeg3`).
pub fn log_ov2640_after_jpeg_dma_fail(i2c: &mut I2c<'_, Blocking>) {
    use esp32_camera_rs::driver::sccb::{read_reg, write_reg};
    use esp32_camera_rs::ov2640::regs::{BANK_DSP, BANK_SEL, BANK_SENSOR, COM7, OV2640_SCCB_ADDR};

    const REG_IMAGE_MODE_DA: u8 = 0xDA;
    const REG_SYSRESET_E0: u8 = 0xE0;

    let a = OV2640_SCCB_ADDR;
    let mut image_mode = 0xfe_u8;
    let mut e0dsp = 0xfe_u8;
    let mut com7 = 0xfe_u8;
    if write_reg(i2c, a, BANK_SEL, BANK_DSP).is_ok() {
        image_mode = read_reg(i2c, a, REG_IMAGE_MODE_DA).unwrap_or(0xfe);
        e0dsp = read_reg(i2c, a, REG_SYSRESET_E0).unwrap_or(0xfe);
    }
    if write_reg(i2c, a, BANK_SEL, BANK_SENSOR).is_ok() {
        com7 = read_reg(i2c, a, COM7).unwrap_or(0xfe);
    }
    log::warn!(
        "OV2640 (post JPEG fail): IMAGE_MODE={:#02x} COM7={:#02x} SYSRESET_E0={:#02x}",
        image_mode,
        com7,
        e0dsp,
    );
}

unsafe fn ll_cam_set_pin_ai_thinker(
    p5: esp_hal::peripherals::GPIO5<'_>,
    p18: esp_hal::peripherals::GPIO18<'_>,
    p19: esp_hal::peripherals::GPIO19<'_>,
    p21: esp_hal::peripherals::GPIO21<'_>,
    p36: esp_hal::peripherals::GPIO36<'_>,
    p39: esp_hal::peripherals::GPIO39<'_>,
    p34: esp_hal::peripherals::GPIO34<'_>,
    p35: esp_hal::peripherals::GPIO35<'_>,
    p22: esp_hal::peripherals::GPIO22<'_>,
    p23: esp_hal::peripherals::GPIO23<'_>,
    p25: esp_hal::peripherals::GPIO25<'_>,
) {
    InputSignal::I2S0I_H_ENABLE.connect_to(&Level::High);
    route_cam_in(p5, InputSignal::I2S0I_DATA_0);
    route_cam_in(p18, InputSignal::I2S0I_DATA_1);
    route_cam_in(p19, InputSignal::I2S0I_DATA_2);
    route_cam_in(p21, InputSignal::I2S0I_DATA_3);
    route_cam_in(p36, InputSignal::I2S0I_DATA_4);
    route_cam_in(p39, InputSignal::I2S0I_DATA_5);
    route_cam_in(p34, InputSignal::I2S0I_DATA_6);
    route_cam_in(p35, InputSignal::I2S0I_DATA_7);
    route_cam_in_pull(p22, InputSignal::I2S0I_WS, Pull::None);
    route_cam_in_pull(p25, InputSignal::I2S0I_V_SYNC, Pull::Up);
    route_cam_in_pull(p23, InputSignal::I2S0I_H_SYNC, Pull::None);
}

/// Busy-wait until `in_suc_eof` asserts (does not clear raw).
#[allow(unsafe_op_in_unsafe_fn)]
unsafe fn i2s_block_until_in_suc_eof(
    i2s: &'static RegisterBlock,
    delay: &mut Delay,
) -> Result<(), &'static str> {
    for _ in 0..500_000u32 {
        if i2s.int_raw().read().in_suc_eof().bit() {
            return Ok(());
        }
        delay.delay_us(1);
    }
    Err("I2S in_suc_eof timeout")
}

/// Read `IN_SUC_EOF_DES_ADDR` and clear `in_suc_eof` (call only when `in_suc_eof` raw is already set).
#[allow(unsafe_op_in_unsafe_fn)]
unsafe fn i2s_take_in_suc_eof_des_addr(i2s: &'static RegisterBlock) -> u32 {
    let eof_desc_phys = i2s
        .in_eof_des_addr()
        .read()
        .in_suc_eof_des_addr()
        .bits();
    i2s.int_clr().write(|w| {
        w.in_suc_eof().bit(true);
        w
    });
    eof_desc_phys
}

#[inline]
unsafe fn i2s_int_raw_in_suc_eof(i2s: &'static RegisterBlock) -> bool {
    i2s.int_raw().read().in_suc_eof().bit()
}

unsafe fn ll_cam_start(i2s: &'static RegisterBlock, desc0: *const Lldesc, dma_half: usize) {
    i2s.conf().modify(|_, w| {
        w.rx_start().clear_bit();
        w
    });
    i2s.int_ena().modify(|_, w| {
        w.in_suc_eof().set_bit();
        w
    });
    i2s.conf().modify(|_, w| {
        w.rx_reset().set_bit();
        w.rx_fifo_reset().set_bit();
        w
    });
    i2s.conf().modify(|_, w| {
        w.rx_reset().clear_bit();
        w.rx_fifo_reset().clear_bit();
        w
    });
    i2s.lc_conf().modify(|_, w| {
        w.in_rst().set_bit();
        w.ahbm_fifo_rst().set_bit();
        w.ahbm_rst().set_bit();
        w
    });
    i2s.lc_conf().modify(|_, w| {
        w.in_rst().clear_bit();
        w.ahbm_fifo_rst().clear_bit();
        w.ahbm_rst().clear_bit();
        w
    });
    let eof_n = (dma_half / 4) as u32;
    i2s.rxeof_num().write(|w| unsafe {
        w.rx_eof_num().bits(eof_n);
        w
    });
    let addr = (desc0 as u32) & 0x000f_ffff;
    i2s.in_link().write(|w| unsafe {
        w.inlink_addr().bits(addr);
        w.inlink_stop().clear_bit();
        w.inlink_start().set_bit();
        w.inlink_restart().clear_bit();
        w
    });
    i2s.int_clr().write(|w| {
        w.in_suc_eof().bit(true);
        w
    });
    i2s.conf().modify(|_, w| {
        w.rx_start().set_bit();
        w
    });
}

#[derive(Clone, Copy)]
struct PreparedJpegDma {
    dma_ptr: usize,
    #[allow(dead_code)]
    dma_len: usize,
    desc0: usize,
    layout: DmaBufferLayout,
}

static JPEG_DMA_PREPARED: Mutex<RefCell<Option<PreparedJpegDma>>> = Mutex::new(RefCell::new(None));

#[inline]
pub fn jpeg_dma_is_prepared() -> bool {
    critical_section::with(|cs| JPEG_DMA_PREPARED.borrow_ref(cs).is_some())
}

fn release_prepared_jpeg_dma() {
    critical_section::with(|cs| {
        let opt = JPEG_DMA_PREPARED.borrow_ref_mut(cs).take();
        if let Some(prep) = opt {
            unsafe {
                let n = prep.layout.dma_node_cnt;
                let raw = core::ptr::slice_from_raw_parts_mut(prep.desc0 as *mut Lldesc, n);
                drop(Box::from_raw(raw));
            }
        }
    });
}

/// Reject wildly non-JPEG-like buffers after assemble.
#[inline]
fn jpeg_assembled_passes_ff_density(buf: &[u8]) -> bool {
    let n = buf.len();
    if n < 2048 {
        return true;
    }
    let ff_n = buf.iter().filter(|&&b| b == 0xff).count();
    let min = if n >= 8192 {
        n / 768
    } else {
        (n / 200).max(24)
    };
    ff_n >= min
}

/// Pull every raised `in_suc_eof`: `take` + `dma_filter_jpeg` + append (port `cam_hal.c` EOF copy order).
#[allow(unsafe_op_in_unsafe_fn)]
unsafe fn jpeg_dma_drain_signaled_halves_into_jpeg(
    i2s: &'static RegisterBlock,
    dma_ptr: *mut u8,
    half: usize,
    hcnt: usize,
    piece_len: usize,
    piece: &mut [u8],
    dma_iter: &mut usize,
    max_eof: usize,
    jpeg: &mut Vec<u8>,
    _leading_diag: bool,
) -> Result<(), &'static str> {
    loop {
        if *dma_iter >= max_eof {
            return Ok(());
        }
        if !i2s_int_raw_in_suc_eof(i2s) {
            return Ok(());
        }
        let idx = *dma_iter % hcnt;
        let _ = i2s_take_in_suc_eof_des_addr(i2s);
        let raw = core::slice::from_raw_parts(dma_ptr.add(idx * half), half);
        dma_filter_jpeg(piece, raw);

        if jpeg.len().saturating_add(piece_len) > JPEG_FRAME_MAX {
            return Err("JPEG assembly exceeds JPEG_FRAME_MAX");
        }
        if jpeg
            .try_reserve(jpeg.len().saturating_add(piece_len))
            .is_err()
        {
            return Err("heap: out of memory for JPEG assembly");
        }
        jpeg.extend_from_slice(&piece[..piece_len]);
        *dma_iter += 1;
    }
}

/// First valid `FF D9` raster end (port `cam_hal.c` / `jpeg_probe`) with interleaved DMA pulls.
#[allow(unsafe_op_in_unsafe_fn)]
unsafe fn jpeg_dma_interleaved_first_valid_raster_end(
    i2s: &'static RegisterBlock,
    dma_ptr: *mut u8,
    half: usize,
    hcnt: usize,
    piece_len: usize,
    piece: &mut [u8],
    dma_iter: &mut usize,
    max_eof: usize,
    jpeg: &mut Vec<u8>,
    soi: usize,
    leading_for_drain_diag: bool,
) -> Result<Option<usize>, &'static str> {
    if soi >= jpeg.len() {
        return Ok(None);
    }
    let mut i = soi;
    loop {
        if !jpeg_has_start_of_scan(&jpeg[soi..]) {
            return Ok(None);
        }
        jpeg_dma_drain_signaled_halves_into_jpeg(
            i2s,
            dma_ptr,
            half,
            hcnt,
            piece_len,
            piece,
            dma_iter,
            max_eof,
            jpeg,
            leading_for_drain_diag,
        )?;
        loop {
            if i.saturating_add(JPEG_EOI.len()) > jpeg.len() {
                break;
            }

            if i % JPEG_SCAN_DMA_DRAIN_STRIDE == 0 {
                jpeg_dma_drain_signaled_halves_into_jpeg(
                    i2s,
                    dma_ptr,
                    half,
                    hcnt,
                    piece_len,
                    piece,
                    dma_iter,
                    max_eof,
                    jpeg,
                    leading_for_drain_diag,
                )?;
                if i.saturating_add(JPEG_EOI.len()) > jpeg.len() {
                    break;
                }
            }

            let eoi_here =
                jpeg.get(i..i.saturating_add(JPEG_EOI.len())) == Some(JPEG_EOI);
            if !eoi_here {
                i += 1;
                continue;
            }

            let end = i.saturating_add(JPEG_EOI.len());
            let frame = &jpeg[soi..end];
            let valid_dims = jpeg_sof0_dimensions(frame).is_some();
            let has_sos = jpeg_has_start_of_scan(frame);

            let accept = has_sos
                && valid_dims
                && {
                    let probe_lo = soi.saturating_add(JPEG_SOI.len()).min(jpeg.len());
                    let probe_hi = end.min(jpeg.len());
                    if probe_lo >= probe_hi {
                        true
                    } else {
                        verify_jpeg_soi(&jpeg[probe_lo..probe_hi]) < 0
                    }
                };
            if accept {
                return Ok(Some(end));
            }
            i += 1;
        }

        jpeg_dma_drain_signaled_halves_into_jpeg(
            i2s,
            dma_ptr,
            half,
            hcnt,
            piece_len,
            piece,
            dma_iter,
            max_eof,
            jpeg,
            leading_for_drain_diag,
        )?;
        if i.saturating_add(JPEG_EOI.len()) > jpeg.len() {
            return Ok(None);
        }
    }
}

/// First `FF D8 FF` with interleaved DMA pulls.
#[allow(unsafe_op_in_unsafe_fn)]
unsafe fn jpeg_dma_interleaved_find_first_soi_offset(
    i2s: &'static RegisterBlock,
    dma_ptr: *mut u8,
    half: usize,
    hcnt: usize,
    piece_len: usize,
    piece: &mut [u8],
    dma_iter: &mut usize,
    max_eof: usize,
    jpeg: &mut Vec<u8>,
    leading_for_drain_diag: bool,
) -> Result<Option<usize>, &'static str> {
    let mut i = 0usize;
    loop {
        if jpeg.len() < JPEG_SOI.len() {
            let len_was = jpeg.len();
            jpeg_dma_drain_signaled_halves_into_jpeg(
                i2s,
                dma_ptr,
                half,
                hcnt,
                piece_len,
                piece,
                dma_iter,
                max_eof,
                jpeg,
                leading_for_drain_diag,
            )?;
            if jpeg.len() == len_was && !i2s_int_raw_in_suc_eof(i2s) {
                return Ok(None);
            }
            continue;
        }

        loop {
            if i % JPEG_SCAN_DMA_DRAIN_STRIDE == 0 {
                jpeg_dma_drain_signaled_halves_into_jpeg(
                    i2s,
                    dma_ptr,
                    half,
                    hcnt,
                    piece_len,
                    piece,
                    dma_iter,
                    max_eof,
                    jpeg,
                    leading_for_drain_diag,
                )?;
            }
            let lim = jpeg.len().saturating_sub(JPEG_SOI.len());
            if i > lim {
                break;
            }
            if jpeg.get(i..i.saturating_add(JPEG_SOI.len())) == Some(JPEG_SOI) {
                return Ok(Some(i));
            }
            i += 1;
        }

        let len_was = jpeg.len();
        jpeg_dma_drain_signaled_halves_into_jpeg(
            i2s,
            dma_ptr,
            half,
            hcnt,
            piece_len,
            piece,
            dma_iter,
            max_eof,
            jpeg,
            leading_for_drain_diag,
        )?;
        if jpeg.len() == len_was && !i2s_int_raw_in_suc_eof(i2s) {
            return Ok(None);
        }
    }
}

/// Last `FF D8 FF` with interleaved DMA pulls (replaces unbounded `verify_jpeg_soi_last` scan).
#[allow(unsafe_op_in_unsafe_fn)]
unsafe fn jpeg_dma_interleaved_find_last_soi_offset(
    i2s: &'static RegisterBlock,
    dma_ptr: *mut u8,
    half: usize,
    hcnt: usize,
    piece_len: usize,
    piece: &mut [u8],
    dma_iter: &mut usize,
    max_eof: usize,
    jpeg: &mut Vec<u8>,
    leading_for_drain_diag: bool,
) -> Result<Option<usize>, &'static str> {
    loop {
        if jpeg.len() < JPEG_SOI.len() {
            let len_was = jpeg.len();
            jpeg_dma_drain_signaled_halves_into_jpeg(
                i2s,
                dma_ptr,
                half,
                hcnt,
                piece_len,
                piece,
                dma_iter,
                max_eof,
                jpeg,
                leading_for_drain_diag,
            )?;
            if jpeg.len() == len_was && !i2s_int_raw_in_suc_eof(i2s) {
                return Ok(None);
            }
            continue;
        }

        let mut i = jpeg.len() - JPEG_SOI.len();
        loop {
            if i % JPEG_SCAN_DMA_DRAIN_STRIDE == 0 {
                let len_before = jpeg.len();
                jpeg_dma_drain_signaled_halves_into_jpeg(
                    i2s,
                    dma_ptr,
                    half,
                    hcnt,
                    piece_len,
                    piece,
                    dma_iter,
                    max_eof,
                    jpeg,
                    leading_for_drain_diag,
                )?;
                if jpeg.len() != len_before {
                    i = jpeg.len().saturating_sub(JPEG_SOI.len());
                    continue;
                }
                if jpeg.len() < JPEG_SOI.len() {
                    break;
                }
            }
            if jpeg.get(i..i.saturating_add(JPEG_SOI.len())) == Some(JPEG_SOI) {
                return Ok(Some(i));
            }
            if i == 0 {
                break;
            }
            i -= 1;
        }

        let len_was = jpeg.len();
        jpeg_dma_drain_signaled_halves_into_jpeg(
            i2s,
            dma_ptr,
            half,
            hcnt,
            piece_len,
            piece,
            dma_iter,
            max_eof,
            jpeg,
            leading_for_drain_diag,
        )?;
        if jpeg.len() == len_was && !i2s_int_raw_in_suc_eof(i2s) {
            return Ok(None);
        }
    }
}

/// One JPEG: VSYNC, `ll_cam_start`, EOF assembly, `ll_cam_stop` (`cam_hal.c`-style).
#[allow(unsafe_op_in_unsafe_fn)]
async unsafe fn jpeg_dma_run_eof_assembly(
    delay: &mut Delay,
    i2s: &'static RegisterBlock,
    dma_ptr: *mut u8,
    desc0: *const Lldesc,
    layout: DmaBufferLayout,
    jpeg_recv_size: usize,
) -> Result<Vec<u8>, &'static str> {
    Timer::after(Duration::from_millis(50)).await;
    let vsync_synced = wait_vsync_for_dma_start_async(AI_THINKER_CAM_PINS.vsync_gpio)
        .await
        .is_ok();
    if !vsync_synced {
        let pclk_n = log_dvp_pad_probe(delay);
        if pclk_n < DVP_PCLK_ALIVE_MIN_EDGES {
            return Err(
                "DVP: no activity on PCLK (GPIO.in) — no line clock; check XCLK, DVP solder joints, JPEG on parallel output",
            );
        }
    }

    let half = layout.dma_half_buffer_size;
    let hcnt = layout.dma_half_buffer_cnt;
    let piece_len = half / 4;
    let recv_eof_budget = jpeg_recv_size.max(JPEG_RECV_SIZE_AUTO_CIF);
    let max_eof_recv =
        (recv_eof_budget + piece_len - 1) / piece_len + layout.dma_half_buffer_cnt + 16;
    let max_eof_by_frame = (JPEG_FRAME_MAX + piece_len - 1) / piece_len + 4;
    let max_eof = max_eof_recv.max(max_eof_by_frame);

    let mut piece = alloc::vec![0u8; piece_len];
    let mut jpeg = Vec::new();
    const LEADING_PREFIX_MAX: usize = 96 * 1024;
    let mut leading_soi_done = false;

    ll_cam_start(i2s, desc0, layout.dma_half_buffer_size);

    // Discard one full RX ring (`ll_cam.c` jpeg `dma_half_buffer_cnt`).
    for prime_i in 0..hcnt {
        if let Err(e) = i2s_block_until_in_suc_eof(i2s, delay) {
            ll_cam_stop(i2s);
            return Err(e);
        }
        let _prime_eof = i2s_take_in_suc_eof_des_addr(i2s);
        let pidx = prime_i % hcnt;
        let raw = core::slice::from_raw_parts(dma_ptr.add(pidx * half), half);
        dma_filter_jpeg(&mut piece, raw);
    }

    let mut dma_iter: usize = 0;
    while dma_iter < max_eof {
        if !i2s_int_raw_in_suc_eof(i2s) {
            if let Err(e) = i2s_block_until_in_suc_eof(i2s, delay) {
                ll_cam_stop(i2s);
                return Err(e);
            }
        }

        if let Err(e) = jpeg_dma_drain_signaled_halves_into_jpeg(
            i2s,
            dma_ptr,
            half,
            hcnt,
            piece_len,
            &mut piece,
            &mut dma_iter,
            max_eof,
            &mut jpeg,
            leading_soi_done,
        ) {
            ll_cam_stop(i2s);
            return Err(e);
        }

        if !leading_soi_done {
            match jpeg_dma_interleaved_find_first_soi_offset(
                i2s,
                dma_ptr,
                half,
                hcnt,
                piece_len,
                &mut piece,
                &mut dma_iter,
                max_eof,
                &mut jpeg,
                leading_soi_done,
            ) {
                Ok(Some(o)) => {
                    if o > 0 {
                        jpeg.copy_within(o.., 0);
                        jpeg.truncate(jpeg.len() - o);
                    }
                    leading_soi_done = true;
                }
                Ok(None) => {
                    if jpeg.len() > LEADING_PREFIX_MAX {
                        ll_cam_stop(i2s);
                        return Err("JPEG SOI not found in leading DMA prefix");
                    }
                    continue;
                }
                Err(e) => {
                    ll_cam_stop(i2s);
                    return Err(e);
                }
            }
        }

        let soi_first: isize = if jpeg.len() >= JPEG_SOI.len()
            && jpeg.get(0..JPEG_SOI.len()) == Some(JPEG_SOI)
        {
            0
        } else {
            verify_jpeg_soi(&jpeg)
        };
        let soi_last: isize = match jpeg_dma_interleaved_find_last_soi_offset(
            i2s,
            dma_ptr,
            half,
            hcnt,
            piece_len,
            &mut piece,
            &mut dma_iter,
            max_eof,
            &mut jpeg,
            leading_soi_done,
        ) {
            Ok(Some(o)) => o as isize,
            Ok(None) => -1,
            Err(e) => {
                ll_cam_stop(i2s);
                return Err(e);
            }
        };

        if leading_soi_done && soi_first < 0 && soi_last < 0 {
            ll_cam_stop(i2s);
            return Err("JPEG SOI invariant lost after leading strip");
        }

        if soi_first >= 0 || soi_last >= 0 {
            let mut candidates = [soi_first, soi_last];
            if soi_first == soi_last {
                candidates[1] = -1;
            }
            for soi_try in candidates {
                if soi_try < 0 {
                    continue;
                }
                let soi = soi_try as usize;
                match jpeg_dma_interleaved_first_valid_raster_end(
                    i2s,
                    dma_ptr,
                    half,
                    hcnt,
                    piece_len,
                    &mut piece,
                    &mut dma_iter,
                    max_eof,
                    &mut jpeg,
                    soi,
                    leading_soi_done,
                ) {
                    Err(e) => {
                        ll_cam_stop(i2s);
                        return Err(e);
                    }
                    Ok(Some(end)) => {
                        jpeg.copy_within(soi..end, 0);
                        jpeg.truncate(end - soi);
                        if !jpeg_assembled_passes_ff_density(&jpeg) {
                            ll_cam_stop(i2s);
                            return Err("JPEG sanity: 0xff density too low");
                        }
                        ll_cam_stop(i2s);
                        return Ok(jpeg);
                    }
                    Ok(None) => {}
                }
            }
        }
    }

    ll_cam_stop(i2s);

    log::warn!(
        "JPEG capture: incomplete frame ({}/{} eof iters, {} B assembled)",
        dma_iter,
        max_eof,
        jpeg.len()
    );
    Err("JPEG SOI/EOI not found in DMA capture")
}

unsafe fn ll_cam_stop(i2s: &'static RegisterBlock) {
    i2s.conf().modify(|_, w| {
        w.rx_start().clear_bit();
        w
    });
    i2s.int_ena().modify(|_, w| {
        w.in_suc_eof().clear_bit();
        w
    });
    i2s.int_clr().write(|w| {
        w.in_suc_eof().bit(true);
        w
    });
    i2s.in_link().modify(|_, w| {
        w.inlink_stop().set_bit();
        w
    });
}

/// Prepare I²S camera RX + leaked `lldesc` ring (`esp32-camera` sizing). Does not start capture.
///
/// # Safety
/// Consumes `I2S0` and DVP GPIO pins via [`mem::forget`].
#[allow(clippy::too_many_arguments)]
#[allow(unsafe_op_in_unsafe_fn)]
pub unsafe fn jpeg_dma_prepare_hardware_ai_thinker(
    i2s0: I2S0<'_>,
    p5: esp_hal::peripherals::GPIO5<'_>,
    p18: esp_hal::peripherals::GPIO18<'_>,
    p19: esp_hal::peripherals::GPIO19<'_>,
    p21: esp_hal::peripherals::GPIO21<'_>,
    p36: esp_hal::peripherals::GPIO36<'_>,
    p39: esp_hal::peripherals::GPIO39<'_>,
    p34: esp_hal::peripherals::GPIO34<'_>,
    p35: esp_hal::peripherals::GPIO35<'_>,
    p22: esp_hal::peripherals::GPIO22<'_>,
    p23: esp_hal::peripherals::GPIO23<'_>,
    p25: esp_hal::peripherals::GPIO25<'_>,
    jpeg_recv_size: usize,
) -> Result<(), &'static str> {
    if jpeg_recv_size == 0 || jpeg_recv_size > JPEG_RECV_SIZE_AUTO_MAX {
        return Err("jpeg_recv_size out of range");
    }
    release_prepared_jpeg_dma();

    mem::forget(i2s0);

    let dport = esp_hal::peripherals::DPORT::regs();
    dport
        .perip_clk_en()
        .modify(|_, w| w.i2s0_clk_en().set_bit());
    dport.perip_rst_en().modify(|_, w| w.i2s0_rst().clear_bit());

    let i2s: &'static RegisterBlock = unsafe { &*esp32::I2S0::PTR };

    ll_cam_set_pin_ai_thinker(p5, p18, p19, p21, p36, p39, p34, p35, p22, p23, p25);
    ll_cam_config(i2s);

    let layout = dma_sizes_jpeg(jpeg_recv_size);
    let dma_buf_len = layout.dma_buffer_size;
    if dma_buf_len != JPEG_DMA_BUFFER_BYTES {
        return Err("jpeg dma_buffer_size mismatch vs static workspace");
    }
    let dma_ptr = unsafe { jpeg_dma_workspace_ptr() };
    let ring = allocate_dma_ring(
        layout.dma_node_cnt,
        layout.dma_node_buffer_size as u16,
        dma_ptr,
    );
    let Some(ring) = ring else {
        return Err("allocate_dma_ring");
    };
    let descs: &'static mut [Lldesc] = Box::leak(ring.into_boxed_slice());
    let desc0 = descs.as_ptr();

    let dma_len = JPEG_DMA_BUFFER_BYTES;
    let dma_ptr_usize = dma_ptr as usize;
    let desc0_usize = desc0 as usize;
    critical_section::with(|cs| {
        *JPEG_DMA_PREPARED.borrow_ref_mut(cs) = Some(PreparedJpegDma {
            dma_ptr: dma_ptr_usize,
            dma_len,
            desc0: desc0_usize,
            layout,
        });
    });

    Ok(())
}

/// # Safety
/// Same as [`jpeg_dma_prepare_hardware_ai_thinker`].
#[allow(clippy::too_many_arguments)]
#[allow(unsafe_op_in_unsafe_fn)]
#[allow(dead_code)]
pub async unsafe fn try_dma_jpeg_one_shot_ai_thinker(
    delay: &mut Delay,
    i2s0: I2S0<'_>,
    p5: esp_hal::peripherals::GPIO5<'_>,
    p18: esp_hal::peripherals::GPIO18<'_>,
    p19: esp_hal::peripherals::GPIO19<'_>,
    p21: esp_hal::peripherals::GPIO21<'_>,
    p36: esp_hal::peripherals::GPIO36<'_>,
    p39: esp_hal::peripherals::GPIO39<'_>,
    p34: esp_hal::peripherals::GPIO34<'_>,
    p35: esp_hal::peripherals::GPIO35<'_>,
    p22: esp_hal::peripherals::GPIO22<'_>,
    p23: esp_hal::peripherals::GPIO23<'_>,
    p25: esp_hal::peripherals::GPIO25<'_>,
    jpeg_recv_size: usize,
) -> Result<Vec<u8>, &'static str> {
    jpeg_dma_prepare_hardware_ai_thinker(
        i2s0, p5, p18, p19, p21, p36, p39, p34, p35, p22, p23, p25, jpeg_recv_size,
    )?;
    let prep = critical_section::with(|cs| *JPEG_DMA_PREPARED.borrow_ref(cs));
    let Some(prep) = prep else {
        return Err("JPEG DMA prepare internal inconsistency (no leaked ring)");
    };

    let i2s: &'static RegisterBlock = unsafe { &*esp32::I2S0::PTR };
    let dma_ptr = prep.dma_ptr as *mut u8;
    let desc0 = prep.desc0 as *const Lldesc;
    let layout = prep.layout;
    let mut jpeg = jpeg_dma_run_eof_assembly(delay, i2s, dma_ptr, desc0, layout, jpeg_recv_size).await?;
    if jpeg.len() > JPEG_FRAME_MAX {
        return Err("JPEG length exceeds JPEG_FRAME_MAX");
    }
    jpeg.shrink_to_fit();
    Ok(jpeg)
}

/// Capture one JPEG using the ring from [`jpeg_dma_prepare_hardware_ai_thinker`].
/// Match `jpeg_recv_size` to `Ov2640JpegFramesize::jpeg_recv_auto` (`cam_hal.c` `width * height / 5`).
///
/// # Safety
/// Peripheral wiring must match the prior prepare call.
#[inline]
#[allow(unsafe_op_in_unsafe_fn)]
pub async unsafe fn try_dma_jpeg_capture_again(
    delay: &mut Delay,
    jpeg_recv_size: usize,
) -> Result<Vec<u8>, &'static str> {
    if jpeg_recv_size == 0 || jpeg_recv_size > JPEG_RECV_SIZE_AUTO_MAX {
        return Err("jpeg_recv_size out of range");
    }
    let prep = critical_section::with(|cs| *JPEG_DMA_PREPARED.borrow_ref(cs))
        .ok_or("JPEG DMA not prepared - run jpeg_dma_prepare_hardware_ai_thinker first")?;
    let i2s: &'static RegisterBlock = &*esp32::I2S0::PTR;
    let dma_ptr = prep.dma_ptr as *mut u8;
    let desc0 = prep.desc0 as *const Lldesc;
    let mut jpeg = jpeg_dma_run_eof_assembly(
        delay,
        i2s,
        dma_ptr,
        desc0,
        prep.layout,
        jpeg_recv_size,
    )
    .await?;
    if jpeg.len() > JPEG_FRAME_MAX {
        return Err("JPEG length exceeds JPEG_FRAME_MAX");
    }
    jpeg.shrink_to_fit();
    Ok(jpeg)
}
