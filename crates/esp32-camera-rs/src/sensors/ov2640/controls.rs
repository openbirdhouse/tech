//! OV2640 runtime controls — port of the `set_*` functions from `sensors/ov2640.c`.
//!
//! Names and `val` semantics match Arduino **CameraWebServer** (`/control?var=…&val=…`);
//! see `app_httpd.cpp` in [arduino-esp32 CameraWebServer](https://github.com/espressif/arduino-esp32/tree/master/libraries/ESP32/examples/Camera/CameraWebServer).

include!("tuning_tables.inc.rs");

use embedded_hal::i2c::I2c;

use super::regs::{
    BANK_DSP, BANK_SEL, BANK_SENSOR, COM7, COM7_COLOR_BAR, COM8, COM8_AEC_EN, COM8_AGC_EN,
};
use crate::driver::sccb::{read_reg as sccb_read, write_reg as sccb_write};
use crate::error::Ov2640Error;

// --- Registers from ov2640_regs.h used only here ---

const QS: u8 = 0x44;
const GAIN: u8 = 0x00;
const REG04: u8 = 0x04;
const AEC: u8 = 0x10;
const COM9: u8 = 0x14;
const REG45: u8 = 0x45;
const CTRL0: u8 = 0xc2;
const CTRL1: u8 = 0xc3;
const CTRL2: u8 = 0x86;
const CTRL3: u8 = 0x87;
const REG_DSP_C7: u8 = 0xc7;

const REG04_HFLIP_IMG: u8 = 0x80;
const REG04_VFLIP_IMG: u8 = 0x40;
const REG04_VREF_EN: u8 = 0x10;

#[inline]
fn bus<E>(e: Result<(), E>) -> Result<(), Ov2640Error<E>> {
    e.map_err(Ov2640Error::Bus)
}

#[inline]
fn set_bank<I: I2c>(i2c: &mut I, addr: u8, bank: u8) -> Result<(), Ov2640Error<I::Error>> {
    bus(sccb_write(i2c, addr, BANK_SEL, bank))
}

#[inline]
fn wr<I: I2c>(i2c: &mut I, addr: u8, bank: u8, reg: u8, val: u8) -> Result<(), Ov2640Error<I::Error>> {
    set_bank(i2c, addr, bank)?;
    bus(sccb_write(i2c, addr, reg, val))
}

/// `(c & !((mask as u16) << offset)) | (((value & mask) as u16) << offset)` — same as `set_reg_bits` in `ov2640.c`.
fn set_reg_bits<I: I2c>(
    i2c: &mut I,
    addr: u8,
    bank: u8,
    reg: u8,
    offset: u8,
    mask: u8,
    value: u8,
) -> Result<(), Ov2640Error<I::Error>> {
    set_bank(i2c, addr, bank)?;
    let c = sccb_read(i2c, addr, reg).map_err(Ov2640Error::Bus)?;
    let m = (mask as u16) << offset;
    let new_v = (c as u16 & !m) | (((value & mask) as u16) << offset);
    bus(sccb_write(i2c, addr, reg, new_v as u8))
}

/// Same as `write_reg_bits`: `offset = 0`, the `mask` field is written as `mask` or `0`.
fn write_reg_bits_mask<I: I2c>(
    i2c: &mut I,
    addr: u8,
    bank: u8,
    reg: u8,
    mask: u8,
    enable: bool,
) -> Result<(), Ov2640Error<I::Error>> {
    let v = if enable { mask } else { 0 };
    set_reg_bits(i2c, addr, bank, reg, 0, mask, v)
}

fn apply_dsp_row<I: I2c>(
    i2c: &mut I,
    addr: u8,
    hdr: &[u8],
    data: &[u8],
) -> Result<(), Ov2640Error<I::Error>> {
    if hdr.len() != data.len() {
        return Err(Ov2640Error::InvalidControl);
    }
    set_bank(i2c, addr, BANK_DSP)?;
    for i in 0..hdr.len() {
        bus(sccb_write(i2c, addr, hdr[i], data[i]))?;
    }
    Ok(())
}

// --- Public setters (as in `ov2640.c`) ---

/// `set_quality` — JPEG quality `QS`, 0..63.
pub fn set_quality<I: I2c>(i2c: &mut I, addr: u8, q: i32) -> Result<(), Ov2640Error<I::Error>> {
    let q = q.clamp(0, 63) as u8;
    wr(i2c, addr, BANK_DSP, QS, q)
}

/// `set_contrast` — level **-2..2** (as in C after `level += 3` → table row 1..5).
pub fn set_contrast<I: I2c>(i2c: &mut I, addr: u8, level: i32) -> Result<(), Ov2640Error<I::Error>> {
    let idx = (level + 3) as usize;
    let n = OV2640_CONTRAST_REGS.len().saturating_sub(1);
    if idx == 0 || idx > n {
        return Err(Ov2640Error::InvalidControl);
    }
    apply_dsp_row(
        i2c,
        addr,
        &OV2640_CONTRAST_REGS[0],
        &OV2640_CONTRAST_REGS[idx],
    )
}

/// `set_brightness` — **-2..2**.
pub fn set_brightness<I: I2c>(i2c: &mut I, addr: u8, level: i32) -> Result<(), Ov2640Error<I::Error>> {
    let idx = (level + 3) as usize;
    let n = OV2640_BRIGHTNESS_REGS.len().saturating_sub(1);
    if idx == 0 || idx > n {
        return Err(Ov2640Error::InvalidControl);
    }
    apply_dsp_row(
        i2c,
        addr,
        &OV2640_BRIGHTNESS_REGS[0],
        &OV2640_BRIGHTNESS_REGS[idx],
    )
}

/// `set_saturation` — **-2..2**.
pub fn set_saturation<I: I2c>(i2c: &mut I, addr: u8, level: i32) -> Result<(), Ov2640Error<I::Error>> {
    let idx = (level + 3) as usize;
    let n = OV2640_SATURATION_REGS.len().saturating_sub(1);
    if idx == 0 || idx > n {
        return Err(Ov2640Error::InvalidControl);
    }
    apply_dsp_row(
        i2c,
        addr,
        &OV2640_SATURATION_REGS[0],
        &OV2640_SATURATION_REGS[idx],
    )
}

/// `set_special_effect` — `val` 0..6 (in C inside `effect++` → row index 1..7).
pub fn set_special_effect<I: I2c>(i2c: &mut I, addr: u8, val: i32) -> Result<(), Ov2640Error<I::Error>> {
    let effect = val.saturating_add(1);
    let n = OV2640_SPECIAL_EFFECTS_REGS.len().saturating_sub(1) as i32;
    if effect <= 0 || effect > n {
        return Err(Ov2640Error::InvalidControl);
    }
    let idx = effect as usize;
    apply_dsp_row(
        i2c,
        addr,
        &OV2640_SPECIAL_EFFECTS_REGS[0],
        &OV2640_SPECIAL_EFFECTS_REGS[idx],
    )
}

/// `set_wb_mode` — 0..4 (`NUM_WB_MODES` in C = 4; valid range 0..4).
pub fn set_wb_mode<I: I2c>(i2c: &mut I, addr: u8, mode: i32) -> Result<(), Ov2640Error<I::Error>> {
    if mode < 0 || mode > 4 {
        return Err(Ov2640Error::InvalidControl);
    }
    let mode = mode as usize;
    set_reg_bits(i2c, addr, BANK_DSP, REG_DSP_C7, 6, 1, if mode > 0 { 1 } else { 0 })?;
    if mode > 0 {
        apply_dsp_row(
            i2c,
            addr,
            &OV2640_WB_MODES_REGS[0],
            &OV2640_WB_MODES_REGS[mode],
        )?;
    }
    Ok(())
}

/// `set_ae_level` — **-2..2**.
pub fn set_ae_level<I: I2c>(i2c: &mut I, addr: u8, level: i32) -> Result<(), Ov2640Error<I::Error>> {
    let idx = (level + 3) as usize;
    let n = OV2640_AE_LEVELS_REGS.len().saturating_sub(1);
    if idx == 0 || idx > n {
        return Err(Ov2640Error::InvalidControl);
    }
    set_bank(i2c, addr, BANK_SENSOR)?;
    let hdr = &OV2640_AE_LEVELS_REGS[0];
    let data = &OV2640_AE_LEVELS_REGS[idx];
    for i in 0..hdr.len() {
        bus(sccb_write(i2c, addr, hdr[i], data[i]))?;
    }
    Ok(())
}

/// `set_gainceiling` — 0..6 (`gainceiling_t` in `sensor.h`).
pub fn set_gainceiling<I: I2c>(i2c: &mut I, addr: u8, ceiling: i32) -> Result<(), Ov2640Error<I::Error>> {
    if !(0..=6).contains(&ceiling) {
        return Err(Ov2640Error::InvalidControl);
    }
    set_reg_bits(i2c, addr, BANK_SENSOR, COM9, 5, 7, ceiling as u8)
}

/// `set_agc_gain` — 0..30.
pub fn set_agc_gain<I: I2c>(i2c: &mut I, addr: u8, gain: i32) -> Result<(), Ov2640Error<I::Error>> {
    let gain = gain.clamp(0, 30) as usize;
    wr(i2c, addr, BANK_SENSOR, GAIN, OV2640_AGC_GAIN_TBL[gain])
}

/// `set_aec_value` — 0..1200.
pub fn set_aec_value<I: I2c>(i2c: &mut I, addr: u8, value: i32) -> Result<(), Ov2640Error<I::Error>> {
    let value = value.clamp(0, 1200) as u16;
    set_reg_bits(i2c, addr, BANK_SENSOR, REG04, 0, 3, (value & 0x3) as u8)?;
    wr(i2c, addr, BANK_SENSOR, AEC, ((value >> 2) & 0xFF) as u8)?;
    set_reg_bits(i2c, addr, BANK_SENSOR, REG45, 0, 0x3f, (value >> 10) as u8)?;
    Ok(())
}

pub fn set_colorbar<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_SENSOR, COM7, COM7_COLOR_BAR, enable)
}

pub fn set_whitebal<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    const AWB: u8 = 0x08;
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL1, AWB, enable)
}

pub fn set_gain_ctrl<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_SENSOR, COM8, COM8_AGC_EN, enable)
}

pub fn set_exposure_ctrl<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_SENSOR, COM8, COM8_AEC_EN, enable)
}

pub fn set_hmirror<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_SENSOR, REG04, REG04_HFLIP_IMG, enable)
}

pub fn set_vflip<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_SENSOR, REG04, REG04_VREF_EN, enable)?;
    write_reg_bits_mask(i2c, addr, BANK_SENSOR, REG04, REG04_VFLIP_IMG, enable)?;
    Ok(())
}

pub fn set_awb_gain<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL1, 0x04, enable)
}

pub fn set_aec2<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    // C: `enable?0:1` at offset 6 mask 1 — inverted sense
    set_reg_bits(i2c, addr, BANK_DSP, CTRL0, 6, 1, if enable { 0 } else { 1 })
}

pub fn set_dcw<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL2, 0x20, enable)
}

pub fn set_bpc<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL3, 0x80, enable)
}

pub fn set_wpc<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL3, 0x40, enable)
}

pub fn set_raw_gma<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL1, 0x20, enable)
}

pub fn set_lenc<I: I2c>(i2c: &mut I, addr: u8, enable: bool) -> Result<(), Ov2640Error<I::Error>> {
    write_reg_bits_mask(i2c, addr, BANK_DSP, CTRL1, 0x02, enable)
}

/// Parse `var` / `val` like CameraWebServer `cmd_handler` (`var` = query `var`, `val` = integer).
///
/// Same names as in [app_httpd.cpp](https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/Camera/CameraWebServer/app_httpd.cpp)
/// (except `led_intensity` and no `framesize` change — for CIF/JPEG see the separate init pipeline).
pub fn set_control_by_name<I: I2c>(
    i2c: &mut I,
    addr: u8,
    var: &str,
    val: i32,
) -> Result<(), Ov2640Error<I::Error>> {
    match var {
        "quality" => set_quality(i2c, addr, val),
        "contrast" => set_contrast(i2c, addr, val),
        "brightness" => set_brightness(i2c, addr, val),
        "saturation" => set_saturation(i2c, addr, val),
        "gainceiling" => set_gainceiling(i2c, addr, val),
        "colorbar" => set_colorbar(i2c, addr, val != 0),
        "awb" => set_whitebal(i2c, addr, val != 0),
        "agc" => set_gain_ctrl(i2c, addr, val != 0),
        "aec" => set_exposure_ctrl(i2c, addr, val != 0),
        "hmirror" => set_hmirror(i2c, addr, val != 0),
        "vflip" => set_vflip(i2c, addr, val != 0),
        "awb_gain" => set_awb_gain(i2c, addr, val != 0),
        "agc_gain" => set_agc_gain(i2c, addr, val),
        "aec_value" => set_aec_value(i2c, addr, val),
        "aec2" => set_aec2(i2c, addr, val != 0),
        "dcw" => set_dcw(i2c, addr, val != 0),
        "bpc" => set_bpc(i2c, addr, val != 0),
        "wpc" => set_wpc(i2c, addr, val != 0),
        "raw_gma" => set_raw_gma(i2c, addr, val != 0),
        "lenc" => set_lenc(i2c, addr, val != 0),
        "special_effect" => set_special_effect(i2c, addr, val),
        "wb_mode" => set_wb_mode(i2c, addr, val),
        "ae_level" => set_ae_level(i2c, addr, val),
        "framesize" => Err(Ov2640Error::Unsupported),
        _ => Err(Ov2640Error::UnknownControl),
    }
}
