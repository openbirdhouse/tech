//! `GET /photo` — one JPEG. Query `var`/`val` matches CameraWebServer controls.

#![cfg(feature = "indoor-test")]

extern crate alloc;

use alloc::string::String;
use alloc::vec::Vec;

use picoserve::extract::Query;
use picoserve::io::Write;
use picoserve::response::{Content, Response, StatusCode};

use crate::camera::capture::{self, PhotoQuery};

enum PhotoBody {
    Plain(String),
    Jpeg(Vec<u8>),
}

impl Content for PhotoBody {
    fn content_type(&self) -> &'static str {
        match self {
            Self::Plain(_) => "text/plain; charset=utf-8",
            Self::Jpeg(_) => "image/jpeg",
        }
    }

    fn content_length(&self) -> usize {
        match self {
            Self::Plain(s) => s.len(),
            Self::Jpeg(v) => v.len(),
        }
    }

    async fn write_content<W: Write>(self, mut writer: W) -> Result<(), W::Error> {
        match self {
            Self::Plain(s) => writer.write_all(s.as_bytes()).await,
            Self::Jpeg(v) => {
                use embassy_time::{Duration, Timer};
                const CHUNK: usize = 2048;
                const BYTES_PER_YIELD: usize = 8192;
                let mut off = 0usize;
                let mut since_yield = 0usize;
                while off < v.len() {
                    let end = (off + CHUNK).min(v.len());
                    writer.write_all(&v[off..end]).await?;
                    let step = end - off;
                    off = end;
                    since_yield += step;
                    if since_yield >= BYTES_PER_YIELD {
                        since_yield = 0;
                        Timer::after(Duration::from_millis(1)).await;
                    }
                }
                Ok(())
            }
        }
    }
}

pub async fn get_photo(Query(q): Query<PhotoQuery>) -> impl picoserve::response::IntoResponse {
    match capture::capture_jpeg_for_query(&q).await {
        Ok(jpeg) => Response::new(StatusCode::OK, PhotoBody::Jpeg(jpeg)),
        Err(msg) => {
            let code = if msg.contains("not initialized") {
                StatusCode::SERVICE_UNAVAILABLE
            } else {
                StatusCode::INTERNAL_SERVER_ERROR
            };
            Response::new(code, PhotoBody::Plain(msg))
        }
    }
}
