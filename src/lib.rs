// SPDX-License-Identifier: MIT

mod algorithm;
mod datastructures;
pub mod encoder;
mod metrics;
mod mlp;
mod precalculation;

pub use algorithm::*;
pub use datastructures::*;
pub use metrics::*;
pub use mlp::*;
pub use precalculation::*;

pub type Index = usize;
pub type Weight = u32;
pub type Count = usize;
pub type PV = u64;
pub type TurnOrder = u8;

pub const MAX_WEIGHT: Weight = 1_431_655_765u32;
pub const INVALID_ID: u32 = u32::MAX;
