use std::path::Path;

fn main() {
    // Repo-root `.env` (two levels up from `crates/openbirdhouse`).
    let workspace_env = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../.env");
    let _ = dotenvy::from_path(&workspace_env)
        .map(|_| ())
        .or_else(|_| dotenvy::dotenv().map(|_| ()));
    println!("cargo:rerun-if-changed={}", workspace_env.display());

    if std::env::var("CARGO_FEATURE_INDOOR_TEST").is_ok() {
        for (rustc_key, env_key) in [("WIFI_SSID", "WIFI_SSID"), ("WIFI_PASSWORD", "WIFI_PASSWORD")] {
            let value = std::env::var(env_key).unwrap_or_else(|_| {
                panic!(
                    "{env_key} is not set: required when building with `--features indoor-test` (define in `.env` at the workspace root)"
                )
            });
            println!("cargo:rustc-env={rustc_key}={value}");
        }
    }

    let gsm_apn = std::env::var("GSM_APN").unwrap_or_else(|_| String::from("internet"));
    let gsm_user = std::env::var("GSM_USER").unwrap_or_default();
    let gsm_password = std::env::var("GSM_PASSWORD").unwrap_or_default();
    println!("cargo:rustc-env=GSM_APN={gsm_apn}");
    println!("cargo:rustc-env=GSM_USER={gsm_user}");
    println!("cargo:rustc-env=GSM_PASSWORD={gsm_password}");

    for (rustc_key, env_key) in [
        ("DEVICE_API_BASE_URL", "DEVICE_API_BASE_URL"),
        ("DEVICE_TOKEN", "DEVICE_TOKEN"),
    ] {
        let value = std::env::var(env_key).unwrap_or_else(|_| {
            panic!(
                "{env_key} is not set: define it in `.env` at the workspace root (see dotenvy in build.rs)"
            )
        });
        println!("cargo:rustc-env={rustc_key}={value}");
    }
}
