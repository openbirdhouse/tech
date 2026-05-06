//! SIM800 **link layer**: UART, GPRS attach, network clock (`+CCLK`), detach, DTR slow-clock sleep.
//! Call [`connect_gsm_uart1`] then [`Sim800Session`] methods; backend HTTP lives in [`crate::network::http::station`].
//!
//! **SIM800 DTR** (after `AT+CSCLK=1`): **LOW** = run/wake, **HIGH** = slow-clock sleep.
//! Do **not** use GPIO16 for DTR on ESP32 + PSRAM boards.

extern crate alloc;

use embassy_time::{Duration, Timer, with_timeout};
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::peripherals::{GPIO13, GPIO14, GPIO15, UART1};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp_hal::Async;
use esp32_gsm_rs::sim800::Sim800;

use crate::network::cellular::gsm_transport::GsmHttpTransport;

/// UART1 + SIM800 with GPRS attached (retries inside [`connect_gsm_uart1`]).
pub struct Sim800Session {
    modem: Sim800<Uart<'static, Async>>,
    dtr: Output<'static>,
}

impl Sim800Session {
    /// HTTP over modem TCP bridge for [`crate::network::http::station`] / [`crate::network::http::device_api::DeviceBackendClient`].
    #[must_use]
    pub fn http_transport(&mut self) -> GsmHttpTransport<'_, Uart<'static, Async>> {
        GsmHttpTransport::new(&mut self.modem)
    }

    /// Network time from `AT+CCLK?` as minute index for NV cache TTL ([`crate::platform::nv_firmware`]).
    pub async fn read_network_minutes(&mut self) -> Option<u64> {
        match with_timeout(Duration::from_secs(4), self.modem.query_cclk()).await {
            Ok(Ok(line)) => {
                let s = line.as_str();
                log::info!("GSM: network clock {}", s);
                crate::platform::nv_firmware::network_minutes_from_cclk_line(s)
            }
            Ok(Err(_e)) => {
                log::warn!("GSM: +CCLK? failed");
                None
            }
            Err(_) => {
                log::warn!("GSM: +CCLK? timeout");
                None
            }
        }
    }

    /// GPRS detach + modem DTR slow-clock sleep (call when cellular work is finished).
    pub async fn shutdown_modem_link(&mut self) {
        match with_timeout(GSM_GPRS_DISCONNECT_TIMEOUT, self.modem.gprs_disconnect()).await {
            Ok(Ok(())) => {}
            Ok(Err(_e)) => log::warn!("GSM: GPRS disconnect error"),
            Err(_) => log::warn!("GSM: GPRS disconnect timed out"),
        }
        modem_enter_dtr_slow_sleep(&mut self.modem, &mut self.dtr).await;
    }

    /// Wake modem from DTR slow-clock sleep and attach GPRS again on the **existing** UART (no new [`connect_gsm_uart1`]).
    ///
    /// Call after [`Self::shutdown_modem_link`] when repeating a station cycle without reboot (`indoor-test`).
    #[cfg_attr(not(feature = "indoor-test"), allow(dead_code))]
    pub async fn wake_and_gprs_reconnect(&mut self) -> Result<(), GsmFlowError> {
        self.dtr.set_low();
        Timer::after(GSM_MODEM_WAKE_DELAY).await;

        let apn = env!("GSM_APN");
        let user = env!("GSM_USER");
        let pass = env!("GSM_PASSWORD");

        for attempt in 1..=GSM_CONNECT_ATTEMPTS {
            log::info!(
                "GSM: wake + GPRS reconnect attempt {}/{}",
                attempt,
                GSM_CONNECT_ATTEMPTS
            );

            match with_timeout(GSM_INIT_TIMEOUT, self.modem.init()).await {
                Ok(Ok(())) => {}
                _ => {
                    log::warn!("GSM: modem re-init after wake failed");
                    Timer::after(GSM_RETRY_GAP).await;
                    continue;
                }
            }

            match with_timeout(
                GSM_GPRS_CONNECT_TIMEOUT,
                self.modem.gprs_connect(
                    apn,
                    if user.is_empty() { None } else { Some(user) },
                    if pass.is_empty() { None } else { Some(pass) },
                ),
            )
            .await
            {
                Ok(Ok(())) => return Ok(()),
                Ok(Err(_e)) => {
                    log::warn!("GSM: GPRS reconnect modem error");
                    let _ = with_timeout(GSM_CLEANUP_TIMEOUT, self.modem.gprs_disconnect()).await;
                    let _ = with_timeout(GSM_POWER_OFF_TIMEOUT, self.modem.power_off()).await;
                    Timer::after(GSM_RETRY_GAP).await;
                }
                Err(_timeout) => {
                    log::warn!("GSM: GPRS reconnect timed out");
                    let _ = with_timeout(GSM_CLEANUP_TIMEOUT, self.modem.gprs_disconnect()).await;
                    let _ = with_timeout(GSM_POWER_OFF_TIMEOUT, self.modem.power_off()).await;
                    Timer::after(GSM_RETRY_GAP).await;
                }
            }
        }

        Err(GsmFlowError::GprsFailed)
    }
}

/// Engineering bring-up (`--features indoor-test`): one try so Wi‑Fi debugging is not blocked by long retries.
#[cfg(feature = "indoor-test")]
const GSM_CONNECT_ATTEMPTS: u32 = 1;
#[cfg(not(feature = "indoor-test"))]
const GSM_CONNECT_ATTEMPTS: u32 = 3;
/// Delay between GPRS attach retries / reconnect attempts (also used by `indoor-test` cycle).
pub const GSM_RETRY_GAP: Duration = Duration::from_secs(3);

const GSM_INIT_TIMEOUT: Duration = Duration::from_millis(1200);
const GSM_GPRS_CONNECT_TIMEOUT: Duration = Duration::from_secs(75);
const GSM_GPRS_DISCONNECT_TIMEOUT: Duration = Duration::from_secs(15);
const GSM_POWER_OFF_TIMEOUT: Duration = Duration::from_millis(800);
const GSM_MODEM_SLEEP_AT_TIMEOUT: Duration = Duration::from_secs(5);
const GSM_MODEM_WAKE_DELAY: Duration = Duration::from_millis(80);
const GSM_CLEANUP_TIMEOUT: Duration = Duration::from_millis(800);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GsmFlowError {
    GprsFailed,
}

async fn modem_enter_dtr_slow_sleep<IO, E>(modem: &mut Sim800<IO>, dtr: &mut Output<'_>)
where
    IO: AsyncRead<Error = E> + AsyncWrite<Error = E>,
{
    match with_timeout(GSM_MODEM_SLEEP_AT_TIMEOUT, modem.sleep_enable_dtr_controlled()).await {
        Ok(Ok(())) => {
            dtr.set_high();
            Timer::after(Duration::from_millis(50)).await;
            log::info!("GSM: DTR HIGH, modem slow-clock sleep");
        }
        Ok(Err(_e)) => log::warn!("GSM: +CSCLK=1 failed"),
        Err(_) => log::warn!("GSM: +CSCLK=1 timeout"),
    }
    Timer::after(Duration::from_millis(1200)).await;
}

/// Init modem and attach GPRS (retries). On failure, modem is powered down / DTR sleep where applicable.
pub async fn connect_gsm_uart1(
    uart1: UART1<'static>,
    rx: GPIO13<'static>,
    tx: GPIO15<'static>,
    dtr_pin: GPIO14<'static>,
) -> Result<Sim800Session, GsmFlowError> {
    let apn = env!("GSM_APN");
    let user = env!("GSM_USER");
    let pass = env!("GSM_PASSWORD");

    let mut dtr = Output::new(dtr_pin, Level::Low, OutputConfig::default());
    Timer::after(GSM_MODEM_WAKE_DELAY).await;

    let uart_cfg = UartConfig::default().with_baudrate(115_200);
    let uart = Uart::new(uart1, uart_cfg)
        .map_err(|_| GsmFlowError::GprsFailed)?
        .with_rx(rx)
        .with_tx(tx)
        .into_async();

    let mut modem = Sim800::new(uart);

    for attempt in 1..=GSM_CONNECT_ATTEMPTS {
        log::info!("GSM: attach attempt {}/{}", attempt, GSM_CONNECT_ATTEMPTS);

        match with_timeout(GSM_INIT_TIMEOUT, modem.init()).await {
            Ok(Ok(())) => {}
            _ => {
                log::warn!("GSM: modem init failed");
                let _ = with_timeout(GSM_POWER_OFF_TIMEOUT, modem.power_off()).await;
                Timer::after(GSM_RETRY_GAP).await;
                continue;
            }
        }

        match with_timeout(
            GSM_GPRS_CONNECT_TIMEOUT,
            modem.gprs_connect(
                apn,
                if user.is_empty() { None } else { Some(user) },
                if pass.is_empty() { None } else { Some(pass) },
            ),
        )
        .await
        {
            Ok(Ok(())) => {
                return Ok(Sim800Session { modem, dtr });
            }
            Ok(Err(_e)) => {
                log::warn!("GSM: GPRS connect modem error");
                let _ = with_timeout(GSM_CLEANUP_TIMEOUT, modem.gprs_disconnect()).await;
                let _ = with_timeout(GSM_POWER_OFF_TIMEOUT, modem.power_off()).await;
                Timer::after(GSM_RETRY_GAP).await;
                continue;
            }
            Err(_timeout) => {
                log::warn!("GSM: GPRS connect timed out");
                let _ = with_timeout(GSM_CLEANUP_TIMEOUT, modem.gprs_disconnect()).await;
                let _ = with_timeout(GSM_POWER_OFF_TIMEOUT, modem.power_off()).await;
                Timer::after(GSM_RETRY_GAP).await;
                continue;
            }
        }
    }

    let _ = with_timeout(GSM_GPRS_DISCONNECT_TIMEOUT, modem.gprs_disconnect()).await;
    let _ = with_timeout(GSM_POWER_OFF_TIMEOUT, modem.power_off()).await;
    modem_enter_dtr_slow_sleep(&mut modem, &mut dtr).await;
    Err(GsmFlowError::GprsFailed)
}
