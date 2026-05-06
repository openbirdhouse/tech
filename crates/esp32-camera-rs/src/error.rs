//! Error types for OV2640 SCCB operations.

/// SCCB / identification failures independent of the bus implementation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ov2640Error<E> {
    /// Underlying I²C/SCCB error.
    Bus(E),
    /// `REG_PID` did not match [`crate::regs::OV2640_PID`] — see [`crate::ov2640::verify`].
    WrongPid { expected: u8, got: u8 },
    /// Value outside the valid range for a control function (like `-1` from `ov2640.c`).
    InvalidControl,
    /// Unknown parameter name for [`crate::ov2640::controls::set_control_by_name`].
    UnknownControl,
    /// Parameter not implemented yet (e.g. changing `framesize` without the full pipeline).
    Unsupported,
}

impl<E> From<E> for Ov2640Error<E> {
    fn from(value: E) -> Self {
        Ov2640Error::Bus(value)
    }
}
