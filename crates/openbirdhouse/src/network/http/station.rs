//! Device backend **wake workflow**: firmware version cache policy + JPEG upload.
//! Uses [`super::device_api::DeviceBackendClient`] over any [`super::transport::HttpTransport`].
//! Modem UART/GPRS and TCP framing for SIM800 stay in [`crate::network::cellular`].

use super::device_api::{DeviceBackendClient, FIRMWARE_CACHE_TTL_MINUTES};
use super::transport::{HttpTransport, HttpTransportError};
use crate::platform::nv_firmware;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StationBackendError {
    UploadNotSuccessful,
    Transport,
}

impl From<HttpTransportError> for StationBackendError {
    fn from(_: HttpTransportError) -> Self {
        StationBackendError::Transport
    }
}

/// Loads cached firmware version or refreshes from the backend when TTL expired / missing.
pub async fn sync_firmware_version_cache<T: HttpTransport>(
    client: &DeviceBackendClient,
    transport: &mut T,
    tcp_port: u16,
    network_minutes_now: Option<u64>,
) {
    if let Some(cached) = nv_firmware::load_if_valid(network_minutes_now) {
        log::info!(
            "Firmware version (cached, TTL {} min): {}",
            FIRMWARE_CACHE_TTL_MINUTES,
            cached
        );
    } else {
        match client.fetch_firmware_version(transport, tcp_port).await {
            Ok(Some(ver)) => {
                log::info!("Firmware version (server): {}", ver);
                if let Some(nm) = network_minutes_now {
                    unsafe {
                        nv_firmware::store_version(ver.as_bytes(), nm, FIRMWARE_CACHE_TTL_MINUTES);
                    }
                }
            }
            Ok(None) => log::warn!("Backend: firmware GET failed or unexpected response"),
            Err(_e) => log::warn!("Backend: firmware GET transport error (continuing)"),
        }
    }
}

/// POST JPEG to [`DeviceBackendClient::DEVICE_PHOTO_UPLOAD_PATH`]; fails on non-2xx or transport error.
pub async fn submit_photo<T: HttpTransport>(
    client: &DeviceBackendClient,
    transport: &mut T,
    tcp_port: u16,
    jpeg: &[u8],
) -> Result<(), StationBackendError> {
    match client
        .upload_device_photo(transport, tcp_port, jpeg)
        .await
    {
        Ok(true) => {
            log::info!("Photo upload OK ({} bytes JPEG)", jpeg.len());
            Ok(())
        }
        Ok(false) => {
            log::warn!("Backend: photo upload HTTP not successful");
            Err(StationBackendError::UploadNotSuccessful)
        }
        Err(e) => Err(e.into()),
    }
}
