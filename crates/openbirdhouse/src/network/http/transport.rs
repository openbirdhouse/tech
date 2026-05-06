//! One TCP connection per HTTP round-trip (request bytes → raw response bytes).
//!
//! Cellular: [`crate::network::cellular::gsm_transport::GsmHttpTransport`]. Shared parsing helpers below are route-agnostic.

use heapless::Vec as HVec;

/// Fixed upper bound for one HTTP response (headers + body) on constrained transports.
pub type HttpResponseBuf = HVec<u8, 8192>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HttpTransportError {
    TcpConnectFailed,
    SendFailed,
}

/// Runs a single HTTP transaction over whatever link backs this implementation.
pub trait HttpTransport {
    async fn roundtrip(
        &mut self,
        host: &str,
        port: u16,
        request_header: &[u8],
        body: Option<&[u8]>,
    ) -> Result<HttpResponseBuf, HttpTransportError>;
}

#[must_use]
pub fn http_slice_from_start(acc: &[u8]) -> &[u8] {
    if let Some(i) = acc.windows(5).position(|w| w == b"HTTP/") {
        return &acc[i..];
    }
    acc
}

#[must_use]
pub fn http_split_headers_body(acc: &[u8]) -> Option<(&[u8], &[u8])> {
    let ix = find_subslice(acc, b"\r\n\r\n")?;
    Some((&acc[..ix], &acc[ix + 4..]))
}

#[must_use]
pub fn http_response_message_complete(acc: &[u8]) -> bool {
    let view = http_slice_from_start(acc);
    let Some((hdrs, body)) = http_split_headers_body(view) else {
        return false;
    };
    if let Some(n) = parse_content_length(hdrs) {
        body.len() >= n
    } else {
        !body.is_empty()
    }
}

#[must_use]
pub fn http_status_is_2xx(raw: &[u8]) -> bool {
    let v = http_slice_from_start(raw);
    v.windows(4).any(|w| w == b" 200" || w == b" 201" || w == b" 204")
}

fn find_subslice(hay: &[u8], needle: &[u8]) -> Option<usize> {
    hay.windows(needle.len())
        .position(|w| w == needle)
}

fn parse_content_length(headers: &[u8]) -> Option<usize> {
    for line in headers.split(|&b| b == b'\n') {
        let line = line.strip_prefix(&[b'\r']).unwrap_or(line);
        if line.len() >= 15 {
            let key = &line[..15];
            if key.eq_ignore_ascii_case(b"content-length:") {
                let rest = line[15..].trim_ascii();
                return parse_usize_ascii(rest);
            }
        }
    }
    None
}

fn parse_usize_ascii(b: &[u8]) -> Option<usize> {
    let mut v = 0usize;
    let mut saw = false;
    for &c in b {
        if c.is_ascii_digit() {
            saw = true;
            v = v.saturating_mul(10).saturating_add((c - b'0') as usize);
        }
    }
    if saw {
        Some(v)
    } else {
        None
    }
}
