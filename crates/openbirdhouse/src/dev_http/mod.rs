//! Local picoserve HTTP server for engineering (`indoor-test` feature): `/logs`, `/photo`.

pub mod logs;
pub mod photo;
mod server;

pub use server::http_server;
