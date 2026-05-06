//! Board wiring description (logical GPIO indices). Numeric pins match ESP32 GPIO numbers.

/// Parallel camera bus + control lines — fill in for your PCB before hooking up [`esp_hal`] peripherals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CameraPins {
    /// Power-down (active high); use `None` if tied off on the module.
    pub pwdn_gpio: Option<u8>,
    /// Hardware reset; use `None` if not routed.
    pub reset_gpio: Option<u8>,
    /// SCCB data (SIOD / SDA).
    pub sda_gpio: u8,
    /// SCCB clock (SIOC / SCL).
    pub scl_gpio: u8,
    /// External oscillator output to the sensor (LEDC or dedicated clock).
    pub xclk_gpio: u8,
    pub d7_gpio: u8,
    pub d6_gpio: u8,
    pub d5_gpio: u8,
    pub d4_gpio: u8,
    pub d3_gpio: u8,
    pub d2_gpio: u8,
    pub d1_gpio: u8,
    pub d0_gpio: u8,
    pub vsync_gpio: u8,
    pub href_gpio: u8,
    pub pclk_gpio: u8,
}
