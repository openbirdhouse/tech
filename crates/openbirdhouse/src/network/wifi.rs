//! Station mode + DHCP over [`embassy-net`](https://docs.embassy.dev/embassy-net/), using [`esp_radio::wifi`](https://github.com/esp-rs/esp-hal).
//! Credentials are injected at compile time from `.env` via `build.rs` (`WIFI_SSID`, `WIFI_PASSWORD`).
//! Flow is similar to [embassy_dhcp](https://github.com/esp-rs/esp-hal/blob/main/examples/wifi/embassy_dhcp/src/main.rs), with two important details:
//! - [`WifiController`](esp_radio::wifi::WifiController) must stay alive (spawned task); dropping it deinitializes Wi‑Fi (`esp_radio` docs).
//! - Join the AP before starting the DHCP client so the first DISCOVER goes on a live link.

extern crate alloc;

use alloc::string::String;
use core::future::pending;

use embassy_executor::Spawner;
use embassy_net::{Config, Stack, StackResources};
use esp_hal::peripherals::WIFI;
use esp_hal::rng::Rng;
use esp_radio::wifi::{
    self as ewifi, sta::StationConfig, Config as WifiMode, ControllerConfig, WifiController,
};
macro_rules! mk_static {
    ($t:ty, $val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        STATIC_CELL.init($val)
    }};
}

#[embassy_executor::task]
async fn embassy_net_runner(
    mut runner: embassy_net::Runner<'static, ewifi::Interface<'static>>,
) {
    runner.run().await;
}

/// Keep [`WifiController`] alive for the process lifetime — dropping it stops Wi‑Fi (see `esp_radio::wifi::new` docs).
#[embassy_executor::task]
async fn wifi_controller_keepalive(_controller: WifiController<'static>) {
    pending::<()>().await;
}

/// SSID / password from `env!("WIFI_SSID")` and `env!("WIFI_PASSWORD")` (set in `build.rs` from `.env`).
pub async fn connect_station_dhcp(
    spawner: &Spawner,
    radio: WIFI<'static>,
) -> Result<Stack<'static>, ewifi::WifiError> {
    const SSID: &str = env!("WIFI_SSID");
    const PASSWORD: &str = env!("WIFI_PASSWORD");

    log::info!(
        "WiFi [1/5]: credentials from build (SSID `{}`, password {} chars)",
        SSID,
        PASSWORD.len()
    );

    let station = StationConfig::default()
        .with_ssid(SSID)
        .with_password(String::from(PASSWORD));
    let ctrl_cfg = ControllerConfig::default().with_initial_config(WifiMode::Station(station));

    log::info!("WiFi [2/5]: esp_radio::wifi::new (driver init, station mode)");
    let (mut controller, interfaces) = ewifi::new(radio, ctrl_cfg)?;

    log::info!("WiFi [3/5]: connect_async (join AP before DHCP)");
    let info = controller.connect_async().await?;
    log::info!(
        "WiFi [3/5]: connected — ssid={}, channel={}, bssid={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}, auth={:?}, aid={}",
        info.ssid.as_str(),
        info.channel,
        info.bssid[0],
        info.bssid[1],
        info.bssid[2],
        info.bssid[3],
        info.bssid[4],
        info.bssid[5],
        info.authmode,
        info.aid
    );

    let wifi_iface = interfaces.station;
    let rng = Rng::new();
    log::info!("WiFi [4/5]: embassy-net + DHCPv4, net runner + controller keepalive");
    let net_cfg = Config::dhcpv4(Default::default());
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;
    let (stack, runner) = embassy_net::new(
        wifi_iface,
        net_cfg,
        mk_static!(StackResources<8>, StackResources::<8>::new()),
        seed,
    );

    spawner.spawn(embassy_net_runner(runner).expect("embassy net runner spawn"));
    spawner.spawn(wifi_controller_keepalive(controller).expect("wifi controller keepalive spawn"));

    log::info!("WiFi [5/5]: waiting for DHCP (stack.wait_config_up)");
    stack.wait_config_up().await;

    match stack.config_v4() {
        Some(cfg) => log::info!("WiFi: DHCP done — IPv4 {}", cfg.address),
        None => log::warn!("WiFi: wait_config_up finished but no IPv4 config in stack"),
    }

    Ok(stack)
}
