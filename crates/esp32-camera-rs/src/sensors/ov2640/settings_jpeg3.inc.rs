// Port of `ov2640_settings_jpeg3` from `sensors/private_include/ov2640_settings.h` (esp32-camera).

pub const OV2640_SETTINGS_JPEG3: &[(u8, u8)] = &[
    (0xFF, 0x00), // BANK_SEL, BANK_DSP
    (0xE0, 0x14), // RESET, RESET_JPEG | RESET_DVP
    (0xDA, 0x12), // IMAGE_MODE, IMAGE_MODE_JPEG_EN | IMAGE_MODE_HREF_VSYNC
    (0xD7, 0x03),
    (0xE1, 0x77),
    (0xE5, 0x1F),
    (0xD9, 0x10),
    (0xDF, 0x80),
    (0x33, 0x80),
    (0x3C, 0x10),
    (0xEB, 0x30),
    (0xDD, 0x7F),
    (0xE0, 0x00), // RESET, 0
    (0, 0),
];
