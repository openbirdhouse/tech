//! HTTP helpers for `DEVICE_API_BASE_URL`: build requests and parse responses over any [`super::transport::HttpTransport`].

extern crate alloc;

use alloc::format;
use alloc::string::String;

use super::transport::{
    HttpTransport, HttpTransportError,
    http_slice_from_start, http_split_headers_body, http_status_is_2xx,
};

/// NV cache TTL for firmware version polling (network time from modem when available — see [`crate::platform::nv_firmware`]).
pub const FIRMWARE_CACHE_TTL_MINUTES: u64 = 60;

/// Cleartext HTTP port when the active transport has no TLS (e.g. cellular modem TCP).
pub const CELLULAR_HTTP_PORT: u16 = 80;

const USER_AGENT: &str = "openbirdhouse-device/1";

/// Parsed `DEVICE_API_BASE_URL` / `DEVICE_TOKEN` from [`env!`] in [`Self::from_env`].
#[derive(Clone, Copy)]
pub struct DeviceBackendClient {
    pub host: &'static str,
    pub base_path: &'static str,
    pub token: &'static str,
    pub is_https: bool,
}

impl DeviceBackendClient {
    pub const FIRMWARE_VERSION_PATH: &'static str = "/firmware/version";
    pub const DEVICE_PHOTO_UPLOAD_PATH: &'static str = "/device/photos/upload";

    #[must_use]
    pub fn from_env() -> Self {
        let url = env!("DEVICE_API_BASE_URL");
        let (is_https, rest) = if let Some(s) = url.strip_prefix("https://") {
            (true, s)
        } else if let Some(s) = url.strip_prefix("http://") {
            (false, s)
        } else {
            (false, url)
        };
        let (host, base_path) = match rest.find('/') {
            Some(pos) => (&rest[..pos], &rest[pos..]),
            None => (rest, ""),
        };
        Self {
            host,
            base_path,
            token: env!("DEVICE_TOKEN"),
            is_https,
        }
    }

    pub fn warn_if_https_on_cellular(&self) {
        if self.is_https {
            log::warn!(
                "DEVICE_API_BASE_URL uses https; cellular path uses plain HTTP on port 80 — prefer http:// for GSM"
            );
        }
    }

    /// TCP port implied by `DEVICE_API_BASE_URL` (`http` → 80, `https` → 443). GSM uploads use port 80 regardless.
    #[must_use]
    #[allow(dead_code)]
    pub fn tcp_port_from_url_scheme(&self) -> u16 {
        if self.is_https {
            443
        } else {
            80
        }
    }

    fn path_join(&self, tail: &str) -> String {
        let b = self.base_path.trim_end_matches('/');
        let t = tail.trim_start_matches('/');
        format!("{b}/{t}")
    }

    /// `GET …/firmware/version` — fits [`heapless::String<512>`] for typical host/path lengths.
    pub fn build_firmware_version_request(&self) -> heapless::String<512> {
        let path = self.path_join(Self::FIRMWARE_VERSION_PATH);
        let mut req = heapless::String::new();
        let _ = req.push_str("GET ");
        let _ = req.push_str(path.as_str());
        let _ = req.push_str(" HTTP/1.1\r\nHost: ");
        let _ = req.push_str(self.host);
        let _ = req.push_str("\r\nAuthorization: Bearer ");
        let _ = req.push_str(self.token);
        let _ = req.push_str("\r\nUser-Agent: ");
        let _ = req.push_str(USER_AGENT);
        let _ = req.push_str("\r\nConnection: close\r\n\r\n");
        req
    }

    /// `POST …/device/photos/upload` request head (JPEG body appended by transport).
    pub fn build_device_photo_upload_header(&self, content_len: usize) -> String {
        let path = self.path_join(Self::DEVICE_PHOTO_UPLOAD_PATH);
        format!(
            "POST {} HTTP/1.1\r\nHost: {}\r\nAuthorization: Bearer {}\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nConnection: close\r\nUser-Agent: {}\r\n\r\n",
            path,
            self.host,
            self.token,
            content_len,
            USER_AGENT,
        )
    }

    #[must_use]
    pub fn parse_firmware_version_json_body(body: &[u8]) -> Option<String> {
        let s = core::str::from_utf8(body).ok()?;
        let key = "\"version\"";
        let i = s.find(key)?;
        let rest = s.get(i + key.len()..)?;
        let i2 = rest.find(':')?;
        let mut rest = rest.get(i2 + 1..)?.trim_start();
        if rest.starts_with('"') {
            rest = rest.get(1..)?;
            let end = rest.find('"')?;
            return Some(String::from(rest.get(..end)?));
        }
        let end = rest
            .find(|c: char| c == ',' || c == '}' || c.is_whitespace())
            .unwrap_or(rest.len());
        Some(String::from(rest.get(..end)?))
    }

    /// `GET /firmware/version` over `transport`. Use [`CELLULAR_HTTP_PORT`] when TLS is unavailable.
    pub async fn fetch_firmware_version<T: HttpTransport>(
        &self,
        transport: &mut T,
        tcp_port: u16,
    ) -> Result<Option<String>, HttpTransportError> {
        let req = self.build_firmware_version_request();
        let raw = transport
            .roundtrip(self.host, tcp_port, req.as_bytes(), None)
            .await?;
        let view = http_slice_from_start(raw.as_slice());
        if !http_status_is_2xx(view) {
            return Ok(None);
        }
        let Some((_h, body)) = http_split_headers_body(view) else {
            return Ok(None);
        };
        Ok(Self::parse_firmware_version_json_body(body))
    }

    /// `POST /device/photos/upload` with JPEG body. Returns whether the response status was 2xx.
    pub async fn upload_device_photo<T: HttpTransport>(
        &self,
        transport: &mut T,
        tcp_port: u16,
        jpeg: &[u8],
    ) -> Result<bool, HttpTransportError> {
        let hdr = self.build_device_photo_upload_header(jpeg.len());
        let raw = transport
            .roundtrip(self.host, tcp_port, hdr.as_bytes(), Some(jpeg))
            .await?;
        Ok(http_status_is_2xx(http_slice_from_start(raw.as_slice())))
    }
}
