//! SPDX-License-Identifier: LGPL-3.0-only
//!
//! Partial Rust port of TinyGSM SIM800 client logic.
//!
//! Porting source: `TinyGsmClientSIM800.h` from TinyGSM project (upstream LGPL-3.0).
//! This module intentionally keeps command order and AT flow close to upstream.

use embedded_io_async::{Read, Write};
use heapless::{Deque, String};

const AT_NL: &str = "\r\n";

/// Ingress buffer sized so `+CIPRXGET` URC bursts and modest HTTP fragments fit without losing bytes
/// behind the ESP32 UART hardware RX FIFO (~128 B) while other Embassy tasks run.
const RX_STASH_CAP: usize = 512;

/// Pull from UART in multi-byte bursts to keep RX FIFO draining faster than cellular data/UIRCs arrive.
const UART_READ_CHUNK: usize = 128;

/// SIM800 network registration status values (`+CREG` compatible).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i8)]
pub enum RegStatus {
    NoResult = -1,
    Unregistered = 0,
    OkHome = 1,
    Searching = 2,
    Denied = 3,
    Unknown = 4,
    OkRoaming = 5,
}

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    Io(E),
    Eof,
    BufferOverflow,
    UnexpectedResponse,
}

impl<E> From<E> for Error<E> {
    fn from(value: E) -> Self {
        Self::Io(value)
    }
}

/// Minimal SIM800 modem adapter over async UART-like read/write.
pub struct Sim800<IO> {
    io: IO,
    rx_stash: Deque<u8, RX_STASH_CAP>,
}

impl<IO, E> Sim800<IO>
where
    IO: Read<Error = E> + Write<Error = E>,
{
    pub fn new(io: IO) -> Self {
        Self {
            io,
            rx_stash: Deque::new(),
        }
    }

    pub fn into_inner(self) -> IO {
        self.io
    }

    async fn rx_refill_chunk(&mut self) -> Result<usize, Error<E>> {
        let spare = RX_STASH_CAP - self.rx_stash.len();
        if spare == 0 {
            return Err(Error::BufferOverflow);
        }
        let mut tmp = [0u8; UART_READ_CHUNK];
        let want = spare.min(tmp.len());
        let n = self
            .io
            .read(&mut tmp[..want])
            .await
            .map_err(Error::Io)?;
        for i in 0..n {
            self.rx_stash
                .push_back(tmp[i])
                .map_err(|_| Error::BufferOverflow)?;
        }
        Ok(n)
    }

    /// One hardware UART read (up to [`UART_READ_CHUNK`] bytes) into the internal stash.
    /// Safe to wrap in short `embassy_time::with_timeout` bursts while idle: unlike [`Self::modem_read_line`],
    /// cancellation does not strand a half-parsed CRLF line in the driver.
    pub async fn uart_rx_fill_stash(&mut self) -> Result<usize, Error<E>> {
        self.rx_refill_chunk().await
    }

    fn stash_find_newline(stash: &Deque<u8, RX_STASH_CAP>) -> Option<usize> {
        stash
            .iter()
            .enumerate()
            .find(|(_, b)| **b == b'\n')
            .map(|(i, _)| i)
    }

    /// TinyGSM `initImpl`: `AT`, `ATE0`, and base modem setup.
    pub async fn init(&mut self) -> Result<(), Error<E>> {
        self.test_at().await?;
        self.send_at("E0").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CMEE=0").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CLTS=1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CBATCHK=1").await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    /// TinyGSM `factoryDefaultImpl`.
    pub async fn factory_default(&mut self) -> Result<(), Error<E>> {
        self.send_at("&FZE0&W").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+IPR=0").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+IFC=0,0").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+ICF=3,3").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CSCLK=0").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("&W").await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    /// TinyGSM `gprsConnectImpl`.
    pub async fn gprs_connect(
        &mut self,
        apn: &str,
        user: Option<&str>,
        pwd: Option<&str>,
    ) -> Result<(), Error<E>> {
        self.gprs_disconnect().await.ok();

        self.send_at("+SAPBR=3,1,\"Contype\",\"GPRS\"").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_cmd_with_arg3("+SAPBR=3,1,\"APN\",\"", apn, "\"")
            .await?;
        self.expect_one_of(&["OK"]).await?;

        if let Some(user) = user.filter(|v| !v.is_empty()) {
            self.send_cmd_with_arg3("+SAPBR=3,1,\"USER\",\"", user, "\"")
                .await?;
            self.expect_one_of(&["OK"]).await?;
        }
        if let Some(pwd) = pwd.filter(|v| !v.is_empty()) {
            self.send_cmd_with_arg3("+SAPBR=3,1,\"PWD\",\"", pwd, "\"")
                .await?;
            self.expect_one_of(&["OK"]).await?;
        }

        self.send_cmd_with_arg3("+CGDCONT=1,\"IP\",\"", apn, "\"")
            .await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CGACT=1,1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+SAPBR=1,1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+SAPBR=2,1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CGATT=1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CIPMUX=1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CIPQSEND=1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CIPRXGET=1").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_cmd_with_arg6(
            "+CSTT=\"",
            apn,
            "\",\"",
            user.unwrap_or(""),
            "\",\"",
            pwd.unwrap_or(""),
            "\"",
        )
            .await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CIICR").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CIFSR;E0").await?;
        self.expect_one_of(&["OK"]).await?;

        self.send_at("+CDNSCFG=\"8.8.8.8\",\"8.8.4.4\"").await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    /// TinyGSM `gprsDisconnectImpl`.
    pub async fn gprs_disconnect(&mut self) -> Result<(), Error<E>> {
        self.send_at("+CIPSHUT").await?;
        self.expect_one_of(&["SHUT OK", "OK"]).await?;

        self.send_at("+CGATT=0").await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    /// TinyGSM `powerOffImpl` equivalent.
    pub async fn power_off(&mut self) -> Result<(), Error<E>> {
        self.send_at("+CPOWD=1").await?;
        self.expect_one_of(&["NORMAL POWER DOWN", "OK"]).await?;
        Ok(())
    }

    /// Slow-clock / sleep entry controlled by the **DTR** pin (`AT+CSCLK=1` in SIM800 series manuals).
    ///
    /// With this setting, **`DTR` high** lets the module enter sleep; **`DTR` low** wakes it (UART + AT resume).
    /// Call after traffic is idle (e.g. after `GPRS disconnect`).
    pub async fn sleep_enable_dtr_controlled(&mut self) -> Result<(), Error<E>> {
        self.send_at("+CSCLK=1").await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    /// Disable slow-clock sleep so DTR does not gate power saving (`AT+CSCLK=0`).
    pub async fn sleep_disable(&mut self) -> Result<(), Error<E>> {
        self.send_at("+CSCLK=0").await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    /// TinyGSM `modemConnect`.
    pub async fn modem_connect(
        &mut self,
        host: &str,
        port: u16,
        mux: u8,
        ssl: bool,
    ) -> Result<(), Error<E>> {
        self.send_cmd_with_arg2("+CIPSSL=", if ssl { "1" } else { "0" })
            .await?;
        self.expect_one_of(&["OK"]).await?;

        let mut cmd: String<192> = String::new();
        cmd.push_str("+CIPSTART=").map_err(|_| Error::BufferOverflow)?;
        write_u8(&mut cmd, mux).map_err(|_| Error::BufferOverflow)?;
        cmd.push(',').map_err(|_| Error::BufferOverflow)?;
        cmd.push('"').map_err(|_| Error::BufferOverflow)?;
        cmd.push_str("TCP").map_err(|_| Error::BufferOverflow)?;
        cmd.push_str("\",\"").map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(host).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str("\",").map_err(|_| Error::BufferOverflow)?;
        write_u16(&mut cmd, port).map_err(|_| Error::BufferOverflow)?;

        self.send_at(&cmd).await?;
        self.expect_one_of(&[
            "CONNECT OK",
            "CONNECT FAIL",
            "ALREADY CONNECT",
            "ERROR",
            "CLOSE OK",
        ])
        .await?;
        Ok(())
    }

    /// `AT+CIPCLOSE=<mux>` — closes the TCP link on the given MUX id (SIM800 IP application).
    pub async fn modem_close_mux(&mut self, mux: u8) -> Result<(), Error<E>> {
        let mut cmd: String<32> = String::new();
        cmd.push_str("+CIPCLOSE=").map_err(|_| Error::BufferOverflow)?;
        write_u8(&mut cmd, mux).map_err(|_| Error::BufferOverflow)?;
        self.send_at(&cmd).await?;
        self.expect_one_of(&["CLOSE OK", "OK", "CLOSED"]).await?;
        Ok(())
    }

    /// Network time string from `AT+CCLK?` (requires `+CLTS=1` during [`Self::init`]).
    pub async fn query_cclk(&mut self) -> Result<String<96>, Error<E>> {
        self.send_at("+CCLK?").await?;
        for _ in 0..48 {
            let line: String<256> = self.read_line().await?;
            let t = line.as_str().trim();
            if let Some(rest) = t.strip_prefix("+CCLK:") {
                let mut out: String<96> = String::new();
                for ch in rest.trim().chars().take(80) {
                    out.push(ch).map_err(|_| Error::BufferOverflow)?;
                }
                return Ok(out);
            }
            if t.eq_ignore_ascii_case("ERROR") || t.starts_with("+CME ERROR:") {
                return Err(Error::UnexpectedResponse);
            }
        }
        Err(Error::UnexpectedResponse)
    }

    /// TinyGSM `modemSend`.
    pub async fn modem_send(&mut self, data: &[u8], mux: u8) -> Result<(), Error<E>> {
        let mut cmd: String<64> = String::new();
        cmd.push_str("+CIPSEND=").map_err(|_| Error::BufferOverflow)?;
        write_u8(&mut cmd, mux).map_err(|_| Error::BufferOverflow)?;
        cmd.push(',').map_err(|_| Error::BufferOverflow)?;
        write_usize(&mut cmd, data.len()).map_err(|_| Error::BufferOverflow)?;

        self.send_at(&cmd).await?;
        self.wait_for_char(b'>').await?;

        self.write_raw(data).await?;
        self.expect_one_of(&["DATA ACCEPT:"]).await?;
        log::info!("SIM800 TX: CIPSEND mux={}, {}B OK", mux, data.len());
        Ok(())
    }

    /// TinyGSM `modemRead` (line-oriented simplification).
    pub async fn modem_read_line<const N: usize>(&mut self) -> Result<String<N>, Error<E>> {
        self.read_line().await
    }

    /// TinyGSM `modemRead` equivalent for `+CIPRXGET=2,<mux>,<size>`.
    /// Returns `(copied_into_out, unread_bytes_remain_in_modem_buffer)`.
    /// Port TinyGSM `modemRead` header: `+CIPRXGET: <mode>,<mux>,<len>,<remain>`.
    pub async fn modem_read_chunk(&mut self, mux: u8, out: &mut [u8]) -> Result<(usize, usize), Error<E>> {
        let mut cmd: String<64> = String::new();
        cmd.push_str("+CIPRXGET=2,")
            .map_err(|_| Error::BufferOverflow)?;
        write_u8(&mut cmd, mux).map_err(|_| Error::BufferOverflow)?;
        cmd.push(',').map_err(|_| Error::BufferOverflow)?;
        write_usize(&mut cmd, out.len()).map_err(|_| Error::BufferOverflow)?;

        self.send_at(&cmd).await?;

        // Expected answer to `AT+CIPRXGET=2,...`:
        //   +CIPRXGET: 2,<mux>,<len_requested>,<len_remaining>
        // Do not confuse with URC `+CIPRXGET: 1,<mux>` (data available notification).
        let mut header: String<256> = String::new();
        let mut attempts = 0usize;
        while attempts < 48 {
            let line: String<256> = self.read_line().await?;
            let ls = line.as_str().trim();
            if ciprxget_is_mode2_read_line(ls) {
                header = line;
                break;
            }
            if ls.eq_ignore_ascii_case("ERROR")
                || ls.starts_with("+CME ERROR:")
                || ls.starts_with("+CMS ERROR:")
            {
                return Err(Error::UnexpectedResponse);
            }
            attempts += 1;
        }
        if header.is_empty() {
            log::warn!("SIM800 RX: no +CIPRXGET: 2,... line after CIPRXGET=2");
            return Err(Error::UnexpectedResponse);
        }

        let mut parts = header.split(',').map(str::trim);
        let _mode = parts.next();
        let _mux = parts.next();
        let Some(len_str) = parts.next() else {
            return Err(Error::UnexpectedResponse);
        };
        let n = parse_usize(len_str).ok_or(Error::UnexpectedResponse)?;
        let remainder = parts
            .next()
            .and_then(|s| parse_usize(s))
            .unwrap_or(0);
        let n = n.min(out.len());

        self.read_exact_raw(&mut out[..n]).await?;
        self.absorb_terminal_ok().await?;
        Ok((n, remainder))
    }

    /// TinyGSM `modemGetAvailable` equivalent using `+CIPRXGET=4,<mux>`.
    pub async fn modem_get_available(&mut self, mux: u8) -> Result<usize, Error<E>> {
        let mut cmd: String<32> = String::new();
        cmd.push_str("+CIPRXGET=4,")
            .map_err(|_| Error::BufferOverflow)?;
        write_u8(&mut cmd, mux).map_err(|_| Error::BufferOverflow)?;
        self.send_at(&cmd).await?;

        let mut header: String<256> = String::new();
        let mut attempts = 0usize;
        while attempts < 48 {
            let line: String<256> = self.read_line().await?;
            let ls = line.as_str().trim();
            // Expect +CIPRXGET: 4,<mux>,<avail> — mode must be 4
            if ls.contains("+CIPRXGET:") && ciprxget_line_starts_with_mode(ls, 4) {
                header = line;
                break;
            }
            if ls.eq_ignore_ascii_case("ERROR")
                || ls.starts_with("+CME ERROR:")
                || ls.starts_with("+CMS ERROR:")
            {
                return Err(Error::UnexpectedResponse);
            }
            attempts += 1;
        }
        if header.is_empty() {
            return Err(Error::UnexpectedResponse);
        }
        // Typical: `+CIPRXGET: 4,<mux>,<available>` — some FW omits trailing field when 0 bytes.
        let mut parts = header.split(',').map(str::trim);
        let _mode = parts.next();
        let _mux = parts.next();
        let Some(avail_field) = parts.next() else {
            self.absorb_terminal_ok().await?;
            return Ok(0);
        };
        let available = parse_usize(avail_field).unwrap_or(0);
        self.absorb_terminal_ok().await?;
        Ok(available)
    }

    pub async fn test_at(&mut self) -> Result<(), Error<E>> {
        self.write_raw(b"AT").await?;
        self.write_raw(AT_NL.as_bytes()).await?;
        self.expect_one_of(&["OK"]).await?;
        Ok(())
    }

    async fn send_at(&mut self, cmd: &str) -> Result<(), Error<E>> {
        self.write_raw(b"AT").await?;
        self.write_raw(cmd.as_bytes()).await?;
        self.write_raw(AT_NL.as_bytes()).await?;
        Ok(())
    }

    async fn send_cmd_with_arg2(&mut self, p0: &str, p1: &str) -> Result<(), Error<E>> {
        let mut cmd: String<128> = String::new();
        cmd.push_str(p0).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p1).map_err(|_| Error::BufferOverflow)?;
        self.send_at(&cmd).await
    }

    async fn send_cmd_with_arg3(
        &mut self,
        p0: &str,
        p1: &str,
        p2: &str,
    ) -> Result<(), Error<E>> {
        let mut cmd: String<160> = String::new();
        cmd.push_str(p0).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p1).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p2).map_err(|_| Error::BufferOverflow)?;
        self.send_at(&cmd).await
    }

    async fn send_cmd_with_arg6(
        &mut self,
        p0: &str,
        p1: &str,
        p2: &str,
        p3: &str,
        p4: &str,
        p5: &str,
        p6: &str,
    ) -> Result<(), Error<E>> {
        let mut cmd: String<192> = String::new();
        cmd.push_str(p0).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p1).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p2).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p3).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p4).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p5).map_err(|_| Error::BufferOverflow)?;
        cmd.push_str(p6).map_err(|_| Error::BufferOverflow)?;
        self.send_at(&cmd).await
    }

    async fn expect_one_of(&mut self, expected: &[&str]) -> Result<(), Error<E>> {
        let mut attempts = 0usize;
        while attempts < 32 {
            let line: String<256> = self.read_line().await?;
            if line.is_empty() {
                attempts += 1;
                continue;
            }
            for needle in expected {
                if line.contains(needle) {
                    return Ok(());
                }
            }
            if line.contains("ERROR") {
                return Err(Error::UnexpectedResponse);
            }
            attempts += 1;
        }
        Err(Error::UnexpectedResponse)
    }

    async fn read_line<const N: usize>(&mut self) -> Result<String<N>, Error<E>> {
        let mut zero_refill_reads = 0usize;
        loop {
            if let Some(ix_nl) = Self::stash_find_newline(&self.rx_stash) {
                let mut out: String<N> = String::new();
                for _ in 0..ix_nl {
                    let Some(b) = self.rx_stash.pop_front() else {
                        return Err(Error::UnexpectedResponse);
                    };
                    if b == b'\r' {
                        continue;
                    }
                    out.push(b as char).map_err(|_| Error::BufferOverflow)?;
                }
                let _ = self.rx_stash.pop_front();
                return Ok(out);
            }

            match self.rx_refill_chunk().await {
                Err(e) => return Err(e),
                Ok(0) => {
                    zero_refill_reads += 1;
                    if zero_refill_reads >= 64 {
                        return Err(Error::Eof);
                    }
                }
                Ok(_) => zero_refill_reads = 0,
            }
        }
    }

    async fn write_raw(&mut self, bytes: &[u8]) -> Result<(), Error<E>> {
        self.io.write_all(bytes).await.map_err(Error::Io)?;
        self.io.flush().await.map_err(Error::Io)?;
        Ok(())
    }

    async fn read_exact_raw(&mut self, out: &mut [u8]) -> Result<(), Error<E>> {
        let mut off = 0usize;
        let mut zero_reads = 0usize;
        while off < out.len() {
            while off < out.len() {
                let Some(b) = self.rx_stash.pop_front() else {
                    break;
                };
                out[off] = b;
                off += 1;
                zero_reads = 0;
            }
            if off >= out.len() {
                break;
            }
            let remaining = out.len() - off;
            let want = remaining.min(UART_READ_CHUNK).max(1);
            let n = self
                .io
                .read(&mut out[off..off + want])
                .await
                .map_err(Error::Io)?;
            if n == 0 {
                zero_reads += 1;
                if zero_reads >= 128 {
                    return Err(Error::Eof);
                }
                continue;
            }
            zero_reads = 0;
            off += n;
        }
        Ok(())
    }

    async fn absorb_terminal_ok(&mut self) -> Result<(), Error<E>> {
        for _ in 0..48 {
            let line: String<256> = self.read_line().await?;
            let trimmed = line.as_str().trim();
            if trimmed.is_empty() {
                continue;
            }
            if trimmed.eq_ignore_ascii_case("OK") {
                return Ok(());
            }
            if trimmed.eq_ignore_ascii_case("ERROR")
                || trimmed.starts_with("+CME ERROR:")
                || trimmed.starts_with("+CMS ERROR:")
            {
                return Err(Error::UnexpectedResponse);
            }
        }
        log::warn!("SIM800 RX: no trailing OK within line budget after binary payload");
        Err(Error::UnexpectedResponse)
    }

    async fn wait_for_char(&mut self, target: u8) -> Result<(), Error<E>> {
        let mut zero_reads = 0usize;
        let mut scanned = 0usize;
        while scanned < 1024 {
            while let Some(b) = self.rx_stash.pop_front() {
                scanned += 1;
                if b == target {
                    return Ok(());
                }
                if scanned >= 1024 {
                    return Err(Error::UnexpectedResponse);
                }
            }
            match self.rx_refill_chunk().await {
                Err(e) => return Err(e),
                Ok(0) => {
                    zero_reads += 1;
                    if zero_reads >= 128 {
                        return Err(Error::Eof);
                    }
                }
                Ok(_) => zero_reads = 0,
            }
        }
        Err(Error::UnexpectedResponse)
    }
}

fn write_u8<const N: usize>(dst: &mut String<N>, value: u8) -> Result<(), ()> {
    write_usize(dst, value as usize)
}

fn write_u16<const N: usize>(dst: &mut String<N>, value: u16) -> Result<(), ()> {
    write_usize(dst, value as usize)
}

fn write_usize<const N: usize>(dst: &mut String<N>, mut value: usize) -> Result<(), ()> {
    if value == 0 {
        dst.push('0').map_err(|_| ())?;
        return Ok(());
    }

    let mut buf = [0u8; 20];
    let mut i = 0usize;
    while value > 0 {
        buf[i] = (value % 10) as u8;
        value /= 10;
        i += 1;
    }
    while i > 0 {
        i -= 1;
        dst.push((b'0' + buf[i]) as char).map_err(|_| ())?;
    }
    Ok(())
}

/// True if this is the **response** line for `AT+CIPRXGET=2,...` (mode 2 read), not the URC
/// `+CIPRXGET: 1,<mux>` (data available).
fn ciprxget_is_mode2_read_line(line: &str) -> bool {
    ciprxget_line_starts_with_mode(line.trim(), b'2')
}

fn ciprxget_line_starts_with_mode(line: &str, mode_digit: u8) -> bool {
    let Some(rest) = line.trim().strip_prefix("+CIPRXGET:") else {
        return false;
    };
    let rest = rest.trim_start().as_bytes();
    if mode_digit == b'2' || mode_digit == b'4' {
        rest.first().copied() == Some(mode_digit) && rest.get(1).copied() == Some(b',')
    } else {
        false
    }
}

fn parse_usize(s: &str) -> Option<usize> {
    let mut v = 0usize;
    let mut saw = false;
    for b in s.as_bytes() {
        if b.is_ascii_digit() {
            saw = true;
            v = v.saturating_mul(10).saturating_add((b - b'0') as usize);
        }
    }
    if saw { Some(v) } else { None }
}
