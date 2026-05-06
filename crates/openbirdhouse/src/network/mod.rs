//! Networking: link layers (cellular, optional Wi‑Fi STA) and HTTP client workflow toward the device backend.

pub mod cellular;
pub mod http;

#[cfg(feature = "indoor-test")]
pub mod wifi;
