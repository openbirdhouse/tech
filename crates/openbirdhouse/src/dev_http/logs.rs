//! `GET /logs` — streaming `text/plain` (chunked).

extern crate alloc;

use alloc::vec::Vec;

use picoserve::response::chunked::{ChunkWriter, ChunkedResponse, Chunks, ChunksWritten};

use crate::platform::log_buffer;

const CHUNK_READ: usize = 1024;

pub(crate) struct LogsChunked;

impl Chunks for LogsChunked {
    fn content_type(&self) -> &'static str {
        "text/plain; charset=utf-8"
    }

    async fn write_chunks<W: picoserve::io::Write>(
        self,
        mut chunk_writer: ChunkWriter<W>,
    ) -> Result<ChunksWritten, W::Error> {
        let buf: Vec<u8> = log_buffer::snapshot();
        let mut offset = 0usize;
        while offset < buf.len() {
            let end = (offset + CHUNK_READ).min(buf.len());
            chunk_writer.write_chunk(&buf[offset..end]).await?;
            offset = end;
        }
        chunk_writer.finalize().await
    }
}

pub async fn get_logs() -> ChunkedResponse<LogsChunked> {
    ChunkedResponse::new(LogsChunked)
}
