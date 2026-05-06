//! Firmware `GET /firmware/version` string cached in RTC slow persistent RAM (~1 h TTL using GSM `+CCLK` time).

use esp_hal::Persistable;

/// Coarse monotonic minute index for TTL (same formula for “now” and “valid until”).
pub fn gsm_clock_minutes(yy: u64, mm: u64, dd: u64, hh: u64, mi: u64) -> u64 {
    yy.saturating_mul(366 * 24 * 60)
        .saturating_add(mm.saturating_mul(31 * 24 * 60))
        .saturating_add(dd.saturating_mul(24 * 60))
        .saturating_add(hh.saturating_mul(60))
        .saturating_add(mi)
}

/// Parse GSM `AT+CCLK?` payload (quotes optional), format `yy/MM/dd,HH:mm:ss+zz`.
pub fn network_minutes_from_cclk_line(line: &str) -> Option<u64> {
    let s = line.trim();
    let inner = s
        .strip_prefix('"')
        .and_then(|t| t.strip_suffix('"'))
        .unwrap_or(s);
    let (date, rest1) = inner.split_once(',')?;
    let time_part = rest1.split('+').next()?.trim();
    let mut dp = date.split('/');
    let yy: u64 = dp.next()?.parse().ok()?;
    let mm: u64 = dp.next()?.parse().ok()?;
    let dd: u64 = dp.next()?.parse().ok()?;
    let mut tp = time_part.split(':');
    let hh: u64 = tp.next()?.parse().ok()?;
    let mi: u64 = tp.next()?.parse().ok()?;
    Some(gsm_clock_minutes(yy, mm, dd, hh, mi))
}

#[repr(C)]
#[derive(Clone, Copy)]
struct FirmwareNv {
    magic: u32,
    valid_until_network_minutes: u64,
    len: u32,
    version: [u8; 64],
}

unsafe impl Persistable for FirmwareNv {}

#[esp_hal::ram(unstable(rtc_slow, persistent))]
static mut FIRMWARE_NV: FirmwareNv = FirmwareNv {
    magic: 0,
    valid_until_network_minutes: 0,
    len: 0,
    version: [0u8; 64],
};

const MAGIC: u32 = 0x6649_724D;

/// Returns cached UTF-8 version if TTL not expired (`now` from [`network_minutes_from_cclk_line`]).
pub(crate) fn load_if_valid(network_minutes: Option<u64>) -> Option<&'static str> {
    let now = network_minutes?;
    let nv = unsafe { &*core::ptr::addr_of!(FIRMWARE_NV) };
    let len = nv.len as usize;
    if nv.magic != MAGIC || len == 0 || len > nv.version.len() {
        return None;
    }
    if now >= nv.valid_until_network_minutes {
        return None;
    }
    core::str::from_utf8(&nv.version[..len]).ok()
}

pub(crate) unsafe fn store_version(version: &[u8], network_minutes: u64, ttl_minutes: u64) {
    unsafe {
        let nv = &mut *core::ptr::addr_of_mut!(FIRMWARE_NV);
        let take = version.len().min(nv.version.len());
        nv.version[..take].copy_from_slice(&version[..take]);
        nv.len = take as u32;
        nv.valid_until_network_minutes = network_minutes.saturating_add(ttl_minutes);
        nv.magic = MAGIC;
    }
}
