//! SIM800 [`HttpTransport`](crate::network::http::transport::HttpTransport): TCP connect, chunked TX, full response read, mux close.

use embassy_time::{Duration, Timer, with_timeout};
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};
use esp32_gsm_rs::sim800::{Error as SimError, Sim800};
use heapless::Vec as HVec;

use crate::network::http::transport::{
    HttpResponseBuf, HttpTransport, HttpTransportError,
    http_response_message_complete, http_slice_from_start, http_split_headers_body,
};

const GSM_TCP_CONNECT_TIMEOUT: Duration = Duration::from_secs(30);
/// Single short HTTP request header (`AT+CIPSEND` once).
const GSM_HTTP_SEND_TIMEOUT_SHORT: Duration = Duration::from_secs(30);
/// Large POST bodies use many `CIPSEND` segments; `DATA ACCEPT` can exceed 30s per chunk on GPRS.
const GSM_HTTP_SEND_TIMEOUT_BODY: Duration = Duration::from_secs(120);
const GSM_HTTP_RESPONSE_TOTAL_TIMEOUT: Duration = Duration::from_secs(45);
const GSM_HTTP_RX_CHUNK_TIMEOUT: Duration = Duration::from_secs(15);
const GSM_UART_INGRESS_SLICES: usize = 24;
const GSM_UART_INGRESS_SLICE_TIMEOUT: Duration = Duration::from_millis(3);
/// Max bytes per `AT+CIPSEND` payload write (UART block after `>`).
/// Large fixed 1000 B steps often stall around ~9 KiB sent on GPRS; smaller segments track uplink drain.
const HTTP_TX_CHUNK: usize = 512;
/// Gap before each body segment so the modem TCP/IP stack can drain (pairs with UART pump below).
const GSM_BODY_INTER_CHUNK_GAP_MS: u64 = 35;

/// Phase label for [`modem_send_all`] (JPEG POST body uses pump + gap).
const PHASE_JPEG_BODY: &str = "jpeg_body";

/// Default SIM800 multi-connection slot for outbound TCP.
pub const DEFAULT_MUX: u8 = 0;

/// Port of TinyGsmTCP.tpp `GsmClient::write`: `at->maintain()` before `modemSend` — pull UART into the driver stash so URCs and RX traffic do not stall long TCP TX sequences on SIM800.
async fn pump_uart_before_cipsend<IO, E>(modem: &mut Sim800<IO>)
where
    IO: AsyncRead<Error = E> + AsyncWrite<Error = E>,
{
    for _ in 0..GSM_UART_INGRESS_SLICES {
        let _ = with_timeout(
            GSM_UART_INGRESS_SLICE_TIMEOUT,
            modem.uart_rx_fill_stash(),
        )
        .await;
    }
}

async fn drain_http_response<IO, E>(
    modem: &mut Sim800<IO>,
    mux: u8,
    raw: &mut HVec<u8, 8192>,
) where
    IO: AsyncRead<Error = E> + AsyncWrite<Error = E>,
{
    let mut chunk = [0u8; 512];
    let start = embassy_time::Instant::now();
    let mut idle_passes = 0usize;
    while start.elapsed() < GSM_HTTP_RESPONSE_TOTAL_TIMEOUT {
        if http_response_message_complete(raw) {
            break;
        }
        match with_timeout(GSM_HTTP_RX_CHUNK_TIMEOUT, modem.modem_read_chunk(mux, &mut chunk)).await {
            Ok(Ok((n, rem))) => {
                if n > 0 {
                    idle_passes = 0;
                    if raw.extend_from_slice(&chunk[..n]).is_err() {
                        log::warn!("GSM HTTP: response buffer full");
                        break;
                    }
                    if rem == 0 && !http_response_message_complete(raw) {
                        for _ in 0..8 {
                            let _ = with_timeout(
                                GSM_UART_INGRESS_SLICE_TIMEOUT,
                                modem.uart_rx_fill_stash(),
                            )
                            .await;
                        }
                        Timer::after(Duration::from_millis(30)).await;
                    }
                    continue;
                } else if rem > 0 {
                    idle_passes = 0;
                    Timer::after(Duration::from_millis(30)).await;
                } else {
                    idle_passes += 1;
                    for _ in 0..GSM_UART_INGRESS_SLICES {
                        let _ = with_timeout(
                            GSM_UART_INGRESS_SLICE_TIMEOUT,
                            modem.uart_rx_fill_stash(),
                        )
                        .await;
                    }
                    Timer::after(Duration::from_millis(40)).await;
                    if idle_passes >= 35
                        && http_split_headers_body(http_slice_from_start(raw)).is_some()
                        && idle_passes >= 50
                    {
                        break;
                    }
                }
            }
            Ok(Err(SimError::Eof)) => break,
            Ok(Err(_e)) => {
                log::warn!("GSM HTTP: read chunk error");
                break;
            }
            Err(_) => {
                idle_passes += 1;
                if idle_passes >= 3 {
                    break;
                }
                Timer::after(Duration::from_millis(200)).await;
            }
        }
    }
}

async fn modem_send_all<IO, E>(
    modem: &mut Sim800<IO>,
    mux: u8,
    data: &[u8],
    phase: &'static str,
    send_timeout: Duration,
) -> Result<(), SimError<E>>
where
    IO: AsyncRead<Error = E> + AsyncWrite<Error = E>,
{
    for sl in data.chunks(HTTP_TX_CHUNK) {
        if phase == PHASE_JPEG_BODY {
            pump_uart_before_cipsend(modem).await;
            Timer::after(Duration::from_millis(GSM_BODY_INTER_CHUNK_GAP_MS)).await;
        }
        let r = with_timeout(send_timeout, modem.modem_send(sl, mux)).await;
        match r {
            Ok(Ok(())) => {}
            Ok(Err(e)) => return Err(e),
            Err(_timeout) => return Err(SimError::UnexpectedResponse),
        }
    }
    Ok(())
}

/// Borrowed SIM800 modem as cellular HTTP runner (plain TCP port **80** — **no TLS**).
pub struct GsmHttpTransport<'a, IO> {
    modem: &'a mut Sim800<IO>,
    mux: u8,
}

impl<'a, IO> GsmHttpTransport<'a, IO> {
    #[must_use]
    pub fn new(modem: &'a mut Sim800<IO>) -> Self {
        Self {
            modem,
            mux: DEFAULT_MUX,
        }
    }

    #[must_use]
    #[allow(dead_code)]
    pub fn with_mux(modem: &'a mut Sim800<IO>, mux: u8) -> Self {
        Self { modem, mux }
    }
}

impl<IO, E> HttpTransport for GsmHttpTransport<'_, IO>
where
    IO: AsyncRead<Error = E> + AsyncWrite<Error = E>,
{
    async fn roundtrip(
        &mut self,
        host: &str,
        port: u16,
        request_header: &[u8],
        body: Option<&[u8]>,
    ) -> Result<HttpResponseBuf, HttpTransportError> {
        let tcp_ok = matches!(
            with_timeout(
                GSM_TCP_CONNECT_TIMEOUT,
                self.modem.modem_connect(host, port, self.mux, false),
            )
            .await,
            Ok(Ok(())),
        );
        if !tcp_ok {
            log::warn!("GSM: TCP connect failed or timed out");
            return Err(HttpTransportError::TcpConnectFailed);
        }

        modem_send_all(
            self.modem,
            self.mux,
            request_header,
            "request_header",
            GSM_HTTP_SEND_TIMEOUT_SHORT,
        )
            .await
            .map_err(|_| HttpTransportError::SendFailed)?;
        if let Some(b) = body {
            modem_send_all(
                self.modem,
                self.mux,
                b,
                PHASE_JPEG_BODY,
                GSM_HTTP_SEND_TIMEOUT_BODY,
            )
            .await
            .map_err(|_| HttpTransportError::SendFailed)?;
        }

        let mut raw: HttpResponseBuf = HVec::new();
        drain_http_response(self.modem, self.mux, &mut raw).await;
        let _ = self.modem.modem_close_mux(self.mux).await;
        Ok(raw)
    }
}
