use std::net::ToSocketAddrs;

use anyhow::anyhow;
use clap::ArgMatches;
use jeflog::{fail, pass, warn};

/// Tool function which locates all known hostnames on the network.
pub fn locate(args: &ArgMatches) -> anyhow::Result<()> {
    let mut prefixes = vec![
        ("server", 3),
        ("flight", 2),
        ("ground", 2),
        ("gui", 6),
        ("sam", 6),
    ];

    if let Some(subsystem) = args.get_one::<String>("subsystem") {
        let chosen = prefixes.iter().position(|(prefix, _)| subsystem == prefix);

        if let Some(chosen) = chosen {
            prefixes = vec![prefixes[chosen]];
        } else {
            return Err(anyhow!(
                "Invalid subsystem / device hostname prefix '{subsystem}'."
            ));
        }
    }

    for (prefix, count) in prefixes {
        for i in 1..=count {
            let hostname = format!("{prefix}-{i:0>2}.local");
            let addresses = (hostname.as_str(), 1).to_socket_addrs();

            if let Ok(mut socket_addresses) = addresses {
                let ip = socket_addresses
                    .find(|address| address.is_ipv4())
                    .map(|ipv4| ipv4.ip());

                if let Some(ip) = ip {
                    pass!("Located \x1b[1m{hostname}\x1b[0m at \x1b[1m{ip}\x1b[0m.");
                } else {
                    warn!("Located \x1b[1m{hostname}\x1b[0m at an IPv6 address.");
                }
            } else {
                fail!("Failed to locate \x1b[1m{hostname}\x1b[0m.");
            }
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arg_matches(args: &[&str]) -> clap::ArgMatches {
        clap::Command::new("locate")
            .arg(clap::Arg::new("subsystem").required(false))
            .try_get_matches_from(args)
            .expect("test arguments should be valid")
    }

    #[test]
    fn locate_rejects_an_unknown_subsystem() {
        let args = arg_matches(&["locate", "router"]);

        let error = locate(&args).expect_err("an unknown subsystem must be rejected");
        assert!(error.to_string().contains("router"));
    }

    #[test]
    fn locate_rejects_an_unrecognized_prefix() {
        let args = arg_matches(&["locate", "telemetry"]);

        let error = locate(&args).expect_err("a prefix without a configured matcher must fail");
        assert!(error.to_string().contains("Invalid subsystem"));
    }
}
