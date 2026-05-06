//! JPEG SOI/EOI checks — port of `cam_verify_jpeg_soi` / `cam_verify_jpeg_eoi` from
//! [`cam_hal.c`](https://github.com/espressif/esp32-camera/blob/master/driver/cam_hal.c).

pub const JPEG_SOI: &[u8] = &[0xff, 0xd8, 0xff];
pub const JPEG_EOI: &[u8] = &[0xff, 0xd9];

/// `true` if `buf` contains SOS (`FF DA`). Every decodable baseline JPEG has SOS before EOI; rejecting
/// SOI+EOI slices without SOS avoids accepting truncated / ring-stale garbage (see `cam_hal.c` JPEG EOI handling).
pub fn jpeg_has_start_of_scan(buf: &[u8]) -> bool {
    buf.windows(2).any(|w| w[0] == 0xff && w[1] == 0xda)
}

/// Finds SOI (`FF D8 FF`), returns offset or `-1`.
pub fn verify_jpeg_soi(buf: &[u8]) -> isize {
    if buf.len() < JPEG_SOI.len() {
        return -1;
    }
    let lim = buf.len() - JPEG_SOI.len();
    for i in 0..=lim {
        if buf[i..i + JPEG_SOI.len()] == *JPEG_SOI {
            return i as isize;
        }
    }
    -1
}

/// Last SOI (`FF D8 FF`) in `buf`, or `-1`. DMA ring garbage often precedes the real frame; the **first**
/// triplet can be a false positive, while the **last** SOI before a complete `SOS…EOI` span matches the
/// tail assembly behaviour described for PSRAM in `cam_hal.c` (`cam_verify_jpeg_eoi` / probe window).
pub fn verify_jpeg_soi_last(buf: &[u8]) -> isize {
    if buf.len() < JPEG_SOI.len() {
        return -1;
    }
    let mut i = buf.len() - JPEG_SOI.len();
    loop {
        if buf[i..i + JPEG_SOI.len()] == *JPEG_SOI {
            return i as isize;
        }
        if i == 0 {
            break;
        }
        i -= 1;
    }
    -1
}

/// Finds EOI (`FF D9`). If `search_forward == true`, search from the start; else from the end (last match).
pub fn verify_jpeg_eoi(buf: &[u8], search_forward: bool) -> isize {
    if buf.len() < JPEG_EOI.len() {
        return -1;
    }
    if search_forward {
        for i in 0..=buf.len() - JPEG_EOI.len() {
            if buf[i..i + JPEG_EOI.len()] == *JPEG_EOI {
                return i as isize;
            }
        }
        -1
    } else {
        let mut i = buf.len() - JPEG_EOI.len();
        loop {
            if buf[i..i + JPEG_EOI.len()] == *JPEG_EOI {
                return i as isize;
            }
            if i == 0 {
                break;
            }
            i -= 1;
        }
        -1
    }
}

/// First end offset `end` with `buf[soi..end]` ending on `FF D9` and passing [`jpeg_has_start_of_scan`] +
/// [`jpeg_sof0_dimensions`].
///
/// `verify_jpeg_eoi(.., true)` alone is unsafe: a **spurious** `FF D9` can appear in DQT/APP payload bytes before
/// `FF DA`, producing a short prefix with no SOS — assembly then rejects every EOF iteration (`sos_rejects` ≫ 0).
/// Scanning every `FF D9` from `soi` forward picks the **first** end-of-image marker that closes one baseline frame,
/// and ignores glued **second** frames (`FF D8` … after the first valid `FF D9`).
pub fn jpeg_first_valid_raster_end(buf: &[u8], soi: usize) -> Option<usize> {
    if soi >= buf.len() {
        return None;
    }
    let tail = &buf[soi..];
    if tail.len() < JPEG_EOI.len() {
        return None;
    }
    // Until `FF DA` exists, no slice can be a complete baseline image — skip the O(n) `FF D9` scan every EOF.
    // Large night JPEGs spend many EOFs in the header; scanning the growing prefix each time stalls the CPU long
    // enough for **multiple** DMA halves to complete, coalescing `in_suc_eof` and desynchronizing half order.
    if !jpeg_has_start_of_scan(tail) {
        return None;
    }
    for i in 0..=tail.len() - JPEG_EOI.len() {
        if tail[i..i + JPEG_EOI.len()] != *JPEG_EOI {
            continue;
        }
        let end = soi + i + JPEG_EOI.len();
        let frame = &buf[soi..end];
        if jpeg_has_start_of_scan(frame) && jpeg_sof0_dimensions(frame).is_some() {
            // Two JPEGs glued in one DMA assembly still expose the **first** SOS/SOF0 when sliced to the **last**
            // `FF D9` — `jpeg_sof0_dimensions` does not detect a second raster. Reject any candidate whose body (after
            // the opening `FF D8 FF`) contains another SOI triplet before `end` (see glued captures with two SOIs).
            let probe_lo = soi.saturating_add(JPEG_SOI.len()).min(buf.len());
            let probe_hi = end.min(buf.len());
            if probe_lo < probe_hi && verify_jpeg_soi(&buf[probe_lo..probe_hi]) >= 0 {
                continue;
            }
            return Some(end);
        }
    }
    None
}

/// Width and height from the first baseline/progressive SOF segment (`FF C0` / `FF C1` / `FF C2`) after SOI.
pub fn jpeg_sof0_dimensions(buf: &[u8]) -> Option<(u16, u16)> {
    let soi = verify_jpeg_soi(buf);
    if soi < 0 {
        return None;
    }
    let mut i = (soi as usize) + 2;
    while i + 1 < buf.len() {
        if buf[i] != 0xFF {
            i += 1;
            continue;
        }
        i += 1;
        while i < buf.len() && buf[i] == 0xFF {
            i += 1;
        }
        if i >= buf.len() {
            break;
        }
        let m = buf[i];
        i += 1;
        match m {
            0xD8 | 0xD9 => continue,
            0x00 => continue,
            _ if (0xD0..=0xD7).contains(&m) => continue,
            _ => {}
        }
        if i + 1 >= buf.len() {
            break;
        }
        let seg_len = u16::from_be_bytes([buf[i], buf[i + 1]]) as usize;
        if seg_len < 2 {
            return None;
        }
        let end = i.checked_add(seg_len)?;
        if end > buf.len() {
            return None;
        }
        if matches!(m, 0xC0 | 0xC1 | 0xC2) {
            if seg_len < 8 {
                return None;
            }
            let nh = u16::from_be_bytes([buf[i + 3], buf[i + 4]]);
            let nw = u16::from_be_bytes([buf[i + 5], buf[i + 6]]);
            return Some((nw, nh));
        }
        i = end;
    }
    None
}
