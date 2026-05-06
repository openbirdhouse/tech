//! TCP accept and per-connection picoserve [`Router`].

use embassy_net::tcp::TcpSocket;
use embassy_net::Stack;
use picoserve::routing::get;
use picoserve::time::Duration;
use picoserve::{Config, Router, Server, Timeouts};

use super::logs;
use super::photo;

const HTTP_PORT: u16 = 80;

#[embassy_executor::task]
pub async fn http_server(stack: Stack<'static>) {
    // Must cover full handler time including streaming a large JPEG body.
    let config = Config::new(Timeouts {
        start_read_request: Duration::from_secs(30),
        persistent_start_read_request: Duration::from_secs(30),
        read_request: Duration::from_secs(180),
        write: Duration::from_secs(180),
    })
    .close_connection_after_response();

    log::info!(
        "HTTP: picoserve on port {} — GET /logs, GET /photo?…",
        HTTP_PORT
    );

    loop {
        let mut rx = [0u8; 16384];
        let mut tx = [0u8; 16384];
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);

        if socket.accept(HTTP_PORT).await.is_err() {
            continue;
        }

        socket.set_keep_alive(Some(embassy_time::Duration::from_secs(30)));
        socket.set_timeout(None);
        socket.set_nagle_enabled(false);

        let app = Router::new()
            .route("/logs", get(logs::get_logs))
            .route("/photo", get(photo::get_photo));
        let mut http_buf = [0u8; 8192];
        let server = Server::new(&app, &config, &mut http_buf);

        match server.serve(socket).await {
            Ok(_info) => {}
            Err(e) => {
                log::warn!("HTTP serve: {:?}", e);
            }
        }
    }
}
