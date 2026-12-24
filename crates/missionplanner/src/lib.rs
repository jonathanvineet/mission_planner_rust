//! Live backend: adapts mp-core/mp-mavlink/mp-logs/mp-geo (and later mp-sim/mp-gnssdenied/mp-hw) to mp_app::backend::Backend.
#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]
