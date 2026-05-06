//! AI-Thinker ESP32-CAM: peripheral bundle for SCCB and DVP/I²S setup.

use esp_hal::peripherals::{
    GPIO0, GPIO18, GPIO19, GPIO21, GPIO22, GPIO23, GPIO25, GPIO26, GPIO27, GPIO32, GPIO34, GPIO35,
    GPIO36, GPIO39, GPIO5, I2C0, I2S0, LEDC,
};

pub struct AiThinkerCameraHardware<'a> {
    pub ledc: LEDC<'a>,
    pub xclk_pin: GPIO0<'a>,
    pub i2c0: I2C0<'a>,
    pub sda: GPIO26<'a>,
    pub scl: GPIO27<'a>,
    pub pwdn_pin: GPIO32<'a>,
    pub i2s0: I2S0<'a>,
    pub p5: GPIO5<'a>,
    pub p18: GPIO18<'a>,
    pub p19: GPIO19<'a>,
    pub p21: GPIO21<'a>,
    pub p36: GPIO36<'a>,
    pub p39: GPIO39<'a>,
    pub p34: GPIO34<'a>,
    pub p35: GPIO35<'a>,
    pub p22: GPIO22<'a>,
    pub p23: GPIO23<'a>,
    pub p25: GPIO25<'a>,
}
