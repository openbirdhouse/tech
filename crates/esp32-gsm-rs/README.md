# esp32-gsm-rs

`#![no_std]` helpers for a **SIM800-class** cellular modem over **async UART** (`embedded-io-async`), with optional **[`embassy-net`](https://github.com/embassy-rs/embassy)** integration via **[`embassy-net-ppp`](https://github.com/embassy-rs/embassy)**.

AT command flows for GPRS attach, SAPBR/CIP multiplexer, and TCP helpers follow **[TinyGSM](https://github.com/vshymanskyy/TinyGSM)** (`TinyGsmClientSIM800.h`) — port references live in module-level comments in [`src/sim800.rs`](src/sim800.rs).

## Dependency

```toml
[dependencies]
esp32-gsm-rs = { path = "../esp32-gsm-rs" }
embassy-net = { version = "0.9.1", default-features = false, features = ["dhcpv4", "medium-ip", "proto-ipv4", "tcp"] }
embassy-net-ppp = { version = "0.3.0", default-features = false }
embedded-io-async = "0.7"
```

## Quick start (`Sim800` over UART)

Wrap any async byte stream that implements **`Read` + `Write`** from [`embedded_io_async`](https://docs.rs/embedded-io-async/) (for example an Embassy UART split). The driver buffers ingress in a fixed-size stash so **URCs** and **HTTP/TCP** fragments do not overflow the hardware RX FIFO while other tasks run.

```rust
use esp32_gsm_rs::sim800::Sim800;

let mut modem = Sim800::new(uart_io);

modem.init().await?;
modem.gprs_connect("internet", None, None).await?;

// TCP on MUX 0 (after +CIPMUX=1 in gprs_connect).
modem.modem_connect("example.com", 443, 0, true).await?;
modem.modem_send(b"GET / HTTP/1.0\r\n\r\n", 0).await?;

let mut buf = [0u8; 256];
let (n, _remain) = modem.modem_read_chunk(0, &mut buf).await?;
```

Other entry points mirror TinyGSM naming where applicable: **`gprs_disconnect`**, **`modem_close_mux`**, **`modem_get_available`**, **`power_off`**, **`factory_default`**, and DTR-related **`sleep_enable_dtr_controlled`** / **`sleep_disable`**. Network registration status is exposed as [`sim800::RegStatus`](src/sim800.rs).

Use **`uart_rx_fill_stash`** in a tight poll or short-timeout loop when you need to drain the UART without blocking on a full AT line.

## PPP + `embassy-net`

For **PPP** over the same serial link (modem in PPP/data mode per your firmware), [`ppp`](src/ppp.rs) wires **`embassy-net-ppp`**’s **`Runner`** to update a static IPv4 **`Stack`** when IPCP completes:

```rust
use embassy_net_ppp::State;
use esp32_gsm_rs::ppp::{create_ppp_device, pap_config, run_ppp_with_stack};

// `N_RX` / `N_TX` are packet queue depths for the driver channel (see embassy-net-ppp).
let mut ppp_state = State::<8, 8>::new();
let (ppp_device, mut runner) = create_ppp_device(&mut ppp_state);
// Pass `ppp_device` into `embassy_net::Stack::new` when building the stack.

let cfg = pap_config(b"user", b"pass");
run_ppp_with_stack(stack, &mut runner, serial_rw, cfg).await?;
```

The PPP path expects **`BufRead` + `Write`** on the serial side; the **`Sim800`** adapter uses **`Read` + `Write`** for AT mode. Your firmware chooses when to switch the modem from AT (**`Sim800`**) to PPP and provides the matching I/O wrapper.

## Layout (vs TinyGSM)

| Upstream (TinyGSM) | This crate (Rust) |
|--------------------|-------------------|
| `TinyGsmClientSIM800.h` — `initImpl`, `gprsConnectImpl`, `modemSend`, `modemRead`, … | [`src/sim800.rs`](src/sim800.rs) (`Sim800`) |
| PPP / stream helpers (board-specific in Arduino) | [`src/ppp.rs`](src/ppp.rs) (`create_ppp_device`, `run_ppp_with_stack`, `pap_config`) |

## Implemented (high level)

- **`Sim800`**: AT init (`ATE0`, `+CMEE`, `+CLTS`, `+CBATCHK`), GPRS connect/disconnect (SAPBR, `CGDCONT`, `CGACT`, `CSTT`, `CIICR`, `CIFSR`, mux + `CIPRXGET`), TCP connect/send/read helpers, clock query (`+CCLK?`), sleep/power hooks.
- **`ppp`**: thin helpers around **`embassy-net-ppp`** **`Device`/`Runner`** and IPCP → **`Stack`** IPv4 configuration.

## Firmware responsibilities

- UART or other transport: baud rate, pins, flow control, reset/power pins.
- Moving the modem between **AT command mode** and **PPP data mode** (script or proprietary `AT+***` entry to PPP) before calling **`run_ppp_with_stack`**.
- Timeouts, retries, and application-level TCP/HTTP policy above these primitives.

## License

This crate is licensed under **GNU LGPL v3** ([`LICENSE-LGPL-3.0.txt`](../../LICENSE-LGPL-3.0.txt) at the repository root) because it ports logic from [TinyGSM](https://github.com/vshymanskyy/TinyGSM), which is LGPL-3.0.

Original Rust contributions in this crate are by Artemiy Davydov; see repository [`NOTICE`](../../NOTICE) for attribution details.
