//! SPDX-License-Identifier: LGPL-3.0-only
//!
//! embassy-net-ppp integration helpers for SIM800-like UART links.
//!
//! The serial side must provide `embedded_io_async::BufRead + Write`.

use embassy_net::Stack;
use embassy_net::{ConfigV4, Ipv4Cidr};
use embassy_net_ppp::{Config, Device, Runner, State};
use core::convert::Infallible;
use embedded_io_async::{BufRead, Write};
use heapless::Vec;

/// Creates an `embassy-net-ppp` device + runner pair.
pub fn create_ppp_device<'a, const N_RX: usize, const N_TX: usize>(
    state: &'a mut State<N_RX, N_TX>,
) -> (Device<'a>, Runner<'a>) {
    embassy_net_ppp::new(state)
}

/// Default SIM800 PAP config used by many mobile operators.
pub fn pap_config<'a>(username: &'a [u8], password: &'a [u8]) -> Config<'a> {
    Config { username, password }
}

/// Runs PPP and configures `embassy-net` IPv4 from negotiated IPCP values.
pub async fn run_ppp_with_stack<RW, E>(
    stack: Stack<'static>,
    runner: &mut Runner<'static>,
    rw: RW,
    config: Config<'_>,
) -> Result<Infallible, embassy_net_ppp::RunError<E>>
where
    RW: BufRead<Error = E> + Write<Error = E>,
{
    runner
        .run(rw, config, |ipv4| {
            let Some(address) = ipv4.address else {
                return;
            };

            let mut dns_servers = Vec::new();
            for server in ipv4.dns_servers.iter().flatten() {
                let _ = dns_servers.push(*server);
            }

            stack.set_config_v4(ConfigV4::Static(embassy_net::StaticConfigV4 {
                address: Ipv4Cidr::new(address, 0),
                gateway: None,
                dns_servers,
            }));
        })
        .await
}
