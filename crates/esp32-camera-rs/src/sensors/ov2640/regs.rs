//! OV2640 register definitions — Rust port of `sensors/private_include/ov2640_regs.h`.

/// Default 7-bit SCCB slave address for OV2640 on typical modules (ESP32-CAM and clones).
pub const OV2640_SCCB_ADDR: u8 = 0x30;

/// Value read from `REG_PID` when `BANK_SEL` = sensor bank.
pub const OV2640_PID: u8 = 0x26;

pub const BANK_SEL: u8 = 0xFF;

pub const BANK_DSP: u8 = 0x00;
pub const BANK_SENSOR: u8 = 0x01;

pub const REG_PID: u8 = 0x0A;
pub const REG_VER: u8 = 0x0B;
pub const REG_MIDL: u8 = 0x1D;
pub const REG_MIDH: u8 = 0x1C;

pub const COM7: u8 = 0x12;
pub const COM7_SRST: u8 = 0x80;
pub const COM7_COLOR_BAR: u8 = 0x02;

pub const COM8: u8 = 0x13;
pub const COM8_AEC_EN: u8 = 0x01;
pub const COM8_AGC_EN: u8 = 0x04;
