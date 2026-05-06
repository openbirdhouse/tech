// Tail of `set_window()` for CIF + JPEG: R_BYPASS bypass → … → CLKRC / R_DVP_SP → DSP on.
// CLKRC=0, R_DVP_SP=8 — `ov2640_clk_t` for JPEG in `ov2640.c`.

pub(crate) const OV2640_SET_WINDOW_CIF_JPEG_HEAD: &[(u8, u8)] = &[
    (255, 0),
    (5, 1),
];

pub(crate) const OV2640_SET_WINDOW_CIF_JPEG_PLL: &[(u8, u8)] = &[
    (255, 1),
    (17, 0),
    (255, 0),
    (211, 8),
    (5, 0),
];
