//! SCCB — same primitives as `SCCB_Write` / `SCCB_Read` in esp32-camera [`driver/sccb.c`](https://github.com/espressif/esp32-camera/blob/master/driver/sccb.c):
//! start, 7-bit address + W, register, data; read — write register, repeated start, address + R, byte with NACK.
//!
//! Upstream transport is **hardware I²C** in ESP-IDF (`i2c_master_*`, `SCCB_FREQ` = `CONFIG_SCCB_CLK_FREQ`),
//! not software bit-bang. Here — `embedded-hal` I²C with the same transfer protocol.
//!
//! Sensor register tables live in [`crate::sensors`].

use embedded_hal::i2c::I2c;

/// Same as `SCCB_Write` — `driver/sccb.c`.
pub fn write_reg<I: I2c>(i2c: &mut I, addr_7: u8, reg: u8, value: u8) -> Result<(), I::Error> {
    i2c.write(addr_7, &[reg, value])
}

/// Same as `SCCB_Read` — `driver/sccb.c`.
pub fn read_reg<I: I2c>(i2c: &mut I, addr_7: u8, reg: u8) -> Result<u8, I::Error> {
    let mut buf = [0u8; 1];
    i2c.write_read(addr_7, &[reg], &mut buf)?;
    Ok(buf[0])
}
