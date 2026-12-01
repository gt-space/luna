pub mod adc;
pub mod command;
pub mod communication;
pub mod data;
pub mod pins;
pub mod state;
pub mod tmp112;
pub mod max6675;

use std::net::SocketAddr;

use clap::{Arg, Command};
use once_cell::sync::OnceCell;

// Flight Computer hostname, set once from CLI args before the state machine runs.
pub static FC_ADDR: OnceCell<String> = OnceCell::new();

// Resolved FC socket address, cached after the first successful DNS lookup.
pub static CACHED_FC_ADDRESS: OnceCell<SocketAddr> = OnceCell::new();

fn main() {
    let matches = Command::new("sslep")
        .about("SSLEP controller — hostname of flight computer")
        .arg(Arg::new("target").long("target").required(false))
        .get_matches();

    // Default to "flight" if no --target is provided, matching SAM convention.
    let default_address = "flight".to_owned();
    let target = matches
        .get_one::<String>("target")
        .cloned()
        .unwrap_or(default_address);

    FC_ADDR.set(target).unwrap();

    // Drive the SSLEP state machine: Init → Connect → MainLoop → Abort.
    let mut state = state::State::Init;

    loop {
        state = state.next();
    }
}
