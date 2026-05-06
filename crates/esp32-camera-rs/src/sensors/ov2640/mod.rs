//! OV2640 sensor — Rust port of esp32-camera `sensors/ov2640.c`.
//!
//! Private headers upstream live under `sensors/private_include/` (`ov2640_regs.h`, `ov2640_settings.h`).

pub mod controls;
pub mod regs;
pub mod settings;

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

use crate::driver::sccb::{read_reg as sccb_read, write_reg as sccb_write};
use crate::error::Ov2640Error;

pub use controls::set_control_by_name;
pub use regs::{
    BANK_SENSOR, COM7, COM7_SRST, OV2640_PID, OV2640_SCCB_ADDR, REG_MIDH, REG_MIDL, REG_PID,
    REG_VER,
};

/// `set_framesize` branch in `sensors/ov2640.c` — which `ov2640_settings_to_*` table follows `R_BYPASS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ov2640OutputScale {
    /// `ov2640_settings_to_cif` — QVGA / CIF class.
    Cif,
    /// `ov2640_settings_to_svga` — VGA class.
    Svga,
}

/// 4∶3 JPEG targets matching Espressif `resolution[]` + `set_framesize` (`driver/sensor.c`, `ov2640.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ov2640JpegFramesize {
    pub label: &'static str,
    pub scale: Ov2640OutputScale,
    pub offset_x: i32,
    pub offset_y: i32,
    pub max_x: i32,
    pub max_y: i32,
    pub width: i32,
    pub height: i32,
    /// `width * height / 5` — JPEG auto `recv_size` (`cam_hal.c` / `cam_config`).
    pub jpeg_recv_auto: usize,
}

impl Ov2640JpegFramesize {
    pub const QVGA: Self = Self {
        label: "QVGA",
        scale: Ov2640OutputScale::Cif,
        offset_x: 0,
        offset_y: 0,
        max_x: 400,
        max_y: 296,
        width: 320,
        height: 240,
        jpeg_recv_auto: 320usize * 240usize / 5usize,
    };
    pub const CIF: Self = Self {
        label: "CIF",
        scale: Ov2640OutputScale::Cif,
        offset_x: 0,
        offset_y: 0,
        max_x: 400,
        max_y: 296,
        width: 400,
        height: 296,
        jpeg_recv_auto: 400usize * 296usize / 5usize,
    };
    pub const VGA: Self = Self {
        label: "VGA",
        scale: Ov2640OutputScale::Svga,
        offset_x: 0,
        offset_y: 0,
        max_x: 800,
        max_y: 600,
        width: 640,
        height: 480,
        jpeg_recv_auto: 640usize * 480usize / 5usize,
    };

    pub const ALL: &[Self] = &[Self::QVGA, Self::CIF, Self::VGA];

    pub fn apply<I, D>(self, i2c: &mut I, delay: &mut D, addr_7: u8) -> Result<(), Ov2640Error<I::Error>>
    where
        I: I2c,
        D: DelayNs,
    {
        apply_set_window_jpeg(
            i2c,
            delay,
            addr_7,
            self.scale,
            self.offset_x,
            self.offset_y,
            self.max_x,
            self.max_y,
            self.width,
            self.height,
        )?;
        // SVGA + JPEG: first pass can leave DSP at prior CIF geometry (SOF0 400×296); second pass latches VGA.
        if self.scale == Ov2640OutputScale::Svga {
            delay.delay_ms(50);
            apply_set_window_jpeg(
                i2c,
                delay,
                addr_7,
                self.scale,
                self.offset_x,
                self.offset_y,
                self.max_x,
                self.max_y,
                self.width,
                self.height,
            )?;
        }
        Ok(())
    }
}

/// DSP window registers for JPEG (`set_window` in `ov2640.c`) — `max_*` / `w` / `h` in **pixel** units (same as upstream after `set_framesize`).
fn dsp_jpeg_window_pairs(
    offset_x: i32,
    offset_y: i32,
    max_x: i32,
    max_y: i32,
    w: i32,
    h: i32,
) -> [(u8, u8); 10] {
    let max_x = max_x / 4;
    let max_y = max_y / 4;
    let w = w / 4;
    let h = h / 4;
    let vhyx = (((max_y >> 1) & 0x80)
        | ((offset_y >> 4) & 0x70)
        | ((max_x >> 5) & 0x08)
        | ((offset_x >> 8) & 0x07)) as u8;
    let test = ((max_x >> 2) & 0x80) as u8;
    let zmhh = (((h >> 6) & 0x04) | ((w >> 8) & 0x03)) as u8;
    [
        (255, 0),
        (81, (max_x & 0xFF) as u8),
        (82, (max_y & 0xFF) as u8),
        (83, (offset_x & 0xFF) as u8),
        (84, (offset_y & 0xFF) as u8),
        (85, vhyx),
        (87, test),
        (90, (w & 0xFF) as u8),
        (91, (h & 0xFF) as u8),
        (92, zmhh),
    ]
}

/// IDs read from the sensor after successful [`detect`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorId {
    pub pid: u8,
    pub ver: u8,
    pub midl: u8,
    pub midh: u8,
}

fn write_reg_pairs<I: I2c>(i2c: &mut I, addr_7: u8, pairs: &[(u8, u8)]) -> Result<(), I::Error> {
    use regs::BANK_SEL;
    for &(reg, val) in pairs {
        if reg == BANK_SEL {
            sccb_write(i2c, addr_7, BANK_SEL, val)?;
        } else {
            sccb_write(i2c, addr_7, reg, val)?;
        }
    }
    Ok(())
}

/// Stream the default **CIF** register blob after software reset (`ov2640_settings_cif`).
pub fn apply_settings_cif<I: I2c>(i2c: &mut I, addr_7: u8) -> Result<(), I::Error> {
    write_reg_pairs(i2c, addr_7, settings::OV2640_SETTINGS_CIF)
}

/// `ov2640_settings_jpeg3` — `set_pixformat(..., PIXFORMAT_JPEG)` in `sensors/ov2640.c`.
pub fn apply_settings_jpeg3<I: I2c>(i2c: &mut I, addr_7: u8) -> Result<(), I::Error> {
    write_reg_pairs(i2c, addr_7, settings::OV2640_SETTINGS_JPEG3)
}

/// `set_window(..., JPEG)` tail — `R_BYPASS` → `ov2640_settings_to_{cif|svga}` → DSP window → PLL → `jpeg3`.
pub fn apply_set_window_jpeg<I, D>(
    i2c: &mut I,
    delay: &mut D,
    addr_7: u8,
    scale: Ov2640OutputScale,
    offset_x: i32,
    offset_y: i32,
    max_x: i32,
    max_y: i32,
    width: i32,
    height: i32,
) -> Result<(), Ov2640Error<I::Error>>
where
    I: I2c,
    D: DelayNs,
{
    let table: &[(u8, u8)] = match scale {
        Ov2640OutputScale::Cif => settings::OV2640_SETTINGS_TO_CIF,
        Ov2640OutputScale::Svga => settings::OV2640_SETTINGS_TO_SVGA,
    };
    let win = dsp_jpeg_window_pairs(offset_x, offset_y, max_x, max_y, width, height);
    write_reg_pairs(i2c, addr_7, settings::OV2640_SET_WINDOW_CIF_JPEG_HEAD).map_err(Ov2640Error::Bus)?;
    write_reg_pairs(i2c, addr_7, table).map_err(Ov2640Error::Bus)?;
    write_reg_pairs(i2c, addr_7, &win).map_err(Ov2640Error::Bus)?;
    write_reg_pairs(i2c, addr_7, settings::OV2640_SET_WINDOW_CIF_JPEG_PLL).map_err(Ov2640Error::Bus)?;
    delay.delay_ms(10);
    apply_settings_jpeg3(i2c, addr_7).map_err(Ov2640Error::Bus)?;
    delay.delay_ms(10);
    write_reg_pairs(i2c, addr_7, &win).map_err(Ov2640Error::Bus)?;
    delay.delay_ms(10);
    Ok(())
}

/// Same as [`apply_set_window_jpeg`] with `FRAMESIZE_CIF` (400×296), `ASPECT_RATIO_4X3`.
pub fn apply_set_window_cif_jpeg<I, D>(
    i2c: &mut I,
    delay: &mut D,
    addr_7: u8,
) -> Result<(), Ov2640Error<I::Error>>
where
    I: I2c,
    D: DelayNs,
{
    let p = Ov2640JpegFramesize::CIF;
    apply_set_window_jpeg(
        i2c,
        delay,
        addr_7,
        p.scale,
        p.offset_x,
        p.offset_y,
        p.max_x,
        p.max_y,
        p.width,
        p.height,
    )
}

/// Probe the bus for an OV2640 at `addr_7` (typically [`OV2640_SCCB_ADDR`]).
pub fn detect<I: I2c>(i2c: &mut I, addr_7: u8) -> Result<Option<SensorId>, Ov2640Error<I::Error>> {
    sccb_write(i2c, addr_7, regs::BANK_SEL, BANK_SENSOR).map_err(Ov2640Error::Bus)?;
    let pid = sccb_read(i2c, addr_7, REG_PID).map_err(Ov2640Error::Bus)?;
    if pid != OV2640_PID {
        return Ok(None);
    }
    let ver = sccb_read(i2c, addr_7, REG_VER).map_err(Ov2640Error::Bus)?;
    let midl = sccb_read(i2c, addr_7, REG_MIDL).map_err(Ov2640Error::Bus)?;
    let midh = sccb_read(i2c, addr_7, REG_MIDH).map_err(Ov2640Error::Bus)?;
    Ok(Some(SensorId {
        pid,
        ver,
        midl,
        midh,
    }))
}

/// Reset the sensor and load the default **CIF** register blob (Espressif ordering).
pub fn reset_and_load_cif<I, D>(
    i2c: &mut I,
    delay: &mut D,
    addr_7: u8,
) -> Result<(), Ov2640Error<I::Error>>
where
    I: I2c,
    D: DelayNs,
{
    sccb_write(i2c, addr_7, regs::BANK_SEL, BANK_SENSOR).map_err(Ov2640Error::Bus)?;
    sccb_write(i2c, addr_7, COM7, COM7_SRST).map_err(Ov2640Error::Bus)?;
    delay.delay_ms(10);
    apply_settings_cif(i2c, addr_7).map_err(Ov2640Error::Bus)?;
    Ok(())
}

/// Same SCCB sequence as [`detect`], but returns [`Ov2640Error::WrongPid`] when the product ID does not match.
pub fn verify<I: I2c>(i2c: &mut I, addr_7: u8) -> Result<SensorId, Ov2640Error<I::Error>> {
    sccb_write(i2c, addr_7, regs::BANK_SEL, BANK_SENSOR).map_err(Ov2640Error::Bus)?;
    let pid = sccb_read(i2c, addr_7, REG_PID).map_err(Ov2640Error::Bus)?;
    if pid != OV2640_PID {
        return Err(Ov2640Error::WrongPid {
            expected: OV2640_PID,
            got: pid,
        });
    }
    let ver = sccb_read(i2c, addr_7, REG_VER).map_err(Ov2640Error::Bus)?;
    let midl = sccb_read(i2c, addr_7, REG_MIDL).map_err(Ov2640Error::Bus)?;
    let midh = sccb_read(i2c, addr_7, REG_MIDH).map_err(Ov2640Error::Bus)?;
    Ok(SensorId {
        pid,
        ver,
        midl,
        midh,
    })
}
