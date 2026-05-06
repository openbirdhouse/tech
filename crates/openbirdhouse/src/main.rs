#![no_std]
#![no_main]
#![cfg_attr(target_arch = "xtensa", feature(asm_experimental_arch))]

extern crate alloc;

mod camera;
#[cfg(feature = "indoor-test")]
mod dev_http;
mod network;
mod platform;

#[cfg(not(feature = "indoor-test"))]
use core::time::Duration;

use embassy_executor::Spawner;
#[cfg(feature = "indoor-test")]
use embassy_time::{Duration as EmbassyDuration, Timer};
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    delay::Delay,
    interrupt::software::SoftwareInterruptControl,
    ram,
    timer::timg::TimerGroup,
};
#[cfg(not(feature = "indoor-test"))]
use esp_hal::rtc_cntl::{Rtc, sleep::TimerWakeupSource};
use esp_println as _;
use log::LevelFilter;

use camera::AiThinkerCameraHardware;
use crate::network::http::device_api::{DeviceBackendClient, CELLULAR_HTTP_PORT};
use crate::network::http::station;

esp_bootloader_esp_idf::esp_app_desc!();

/// Station cycle interval: production uses RTC deep sleep this long (chip reset); `indoor-test` waits this long without deep sleep.
const STATION_CYCLE_INTERVAL_SECS: u64 = 600;

async fn run_station_upload_cycle(
    session: &mut network::cellular::gsm::Sim800Session,
    api: &DeviceBackendClient,
) {
    let net_minutes = session.read_network_minutes().await;

    {
        let mut http = session.http_transport();
        station::sync_firmware_version_cache(
            api,
            &mut http,
            CELLULAR_HTTP_PORT,
            net_minutes,
        )
        .await;
    }

    match camera::capture::capture_jpeg_for_upload().await {
        Ok(jpeg) => {
            let mut http = session.http_transport();
            let upload_ok = station::submit_photo(api, &mut http, CELLULAR_HTTP_PORT, &jpeg)
                .await
                .is_ok();
            session.shutdown_modem_link().await;
            if upload_ok {
                log::info!("Cellular cycle completed");
            } else {
                log::warn!("Cellular cycle: photo upload failed");
            }
        }
        Err(e) => {
            log::warn!("Camera capture failed: {}", e);
            session.shutdown_modem_link().await;
        }
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    #[cfg(not(feature = "indoor-test"))]
    let lpwr = peripherals.LPWR;
    #[cfg(feature = "indoor-test")]
    let wifi_radio = peripherals.WIFI;

    // Reclaimed internal DRAM heap; size coordinated with static DMA buffers in `camera` (`dram2_seg` budget).
    esp_alloc::heap_allocator!(#[ram(reclaimed)] size: crate::camera::JPEG_RECLAIMED_HEAP_BYTES);

    // Map SPIRAM as the external allocator (JPEG scratch, log ring, etc.).
    unsafe {
        platform::psram_layout::try_init_psram_external_heap(peripherals.PSRAM)
            .expect("PSRAM external heap init");
    }

    platform::log_buffer::init_storage(crate::platform::psram_layout::PSRAM_LOG_RING_CAP)
        .expect("log_buffer capacity");
    platform::log_buffer::init(LevelFilter::Info).expect("log_buffer::init");

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_int = SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    log::info!("Boot: openbirdhouse station cycle");

    let mut delay = Delay::new();
    let cam_hw = AiThinkerCameraHardware {
        ledc: peripherals.LEDC,
        xclk_pin: peripherals.GPIO0,
        i2c0: peripherals.I2C0,
        sda: peripherals.GPIO26,
        scl: peripherals.GPIO27,
        pwdn_pin: peripherals.GPIO32,
        i2s0: peripherals.I2S0,
        p5: peripherals.GPIO5,
        p18: peripherals.GPIO18,
        p19: peripherals.GPIO19,
        p21: peripherals.GPIO21,
        p36: peripherals.GPIO36,
        p39: peripherals.GPIO39,
        p34: peripherals.GPIO34,
        p35: peripherals.GPIO35,
        p22: peripherals.GPIO22,
        p23: peripherals.GPIO23,
        p25: peripherals.GPIO25,
    };
    let cam_hw: AiThinkerCameraHardware<'static> = unsafe { core::mem::transmute(cam_hw) };
    if let Err(e) = unsafe { camera::capture::try_init_camera(&mut delay, cam_hw).await } {
        log::warn!("Camera init: {:?}", e);
    }

    #[cfg(feature = "indoor-test")]
    {
        match network::wifi::connect_station_dhcp(&spawner, wifi_radio).await {
            Ok(stack) => match dev_http::http_server(stack) {
                Ok(token) => {
                    let _ = spawner.spawn(token);
                }
                Err(e) => log::warn!("HTTP test server: {}", e),
            },
            Err(e) => log::warn!("WiFi (test feature): {:?}", e),
        }
    }

    #[cfg(not(feature = "indoor-test"))]
    let _ = spawner;

    let api = DeviceBackendClient::from_env();
    api.warn_if_https_on_cellular();

    match network::cellular::gsm::connect_gsm_uart1(
        peripherals.UART1,
        peripherals.GPIO13,
        peripherals.GPIO15,
        peripherals.GPIO14,
    )
    .await
    {
        Ok(mut session) => {
            #[cfg(feature = "indoor-test")]
            {
                log::info!(
                    "indoor-test: repeating cellular upload every {} s (no deep sleep)",
                    STATION_CYCLE_INTERVAL_SECS
                );
                loop {
                    run_station_upload_cycle(&mut session, &api).await;
                    log::info!(
                        "indoor-test: next cellular cycle in {} s",
                        STATION_CYCLE_INTERVAL_SECS
                    );
                    Timer::after(EmbassyDuration::from_secs(STATION_CYCLE_INTERVAL_SECS)).await;
                    loop {
                        match session.wake_and_gprs_reconnect().await {
                            Ok(()) => break,
                            Err(_) => {
                                log::warn!("indoor-test: GPRS reconnect failed; retrying");
                                Timer::after(network::cellular::gsm::GSM_RETRY_GAP).await;
                            }
                        }
                    }
                }
            }
            #[cfg(not(feature = "indoor-test"))]
            {
                run_station_upload_cycle(&mut session, &api).await;
            }
        }
        Err(e) => log::warn!("Cellular attach: {:?}", e),
    }

    #[cfg(not(feature = "indoor-test"))]
    {
        log::info!(
            "ESP32 deep sleep {} s (RTC timer wake)",
            STATION_CYCLE_INTERVAL_SECS
        );
        let wake = TimerWakeupSource::new(Duration::from_secs(STATION_CYCLE_INTERVAL_SECS));
        let mut rtc = Rtc::new(lpwr);
        rtc.sleep_deep(&[&wake]);
    }

    #[cfg(feature = "indoor-test")]
    {
        log::info!("indoor-test: GSM unavailable; staying awake for Wi-Fi logs only");
        loop {
            Timer::after(EmbassyDuration::from_secs(3600)).await;
        }
    }
}
