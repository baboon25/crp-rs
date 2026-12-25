mod algorithm;
mod datastructures;
mod io;
mod metrics;
mod partitioner;
mod precalculation;
pub(crate) mod utils;

pub use algorithm::*;
pub use datastructures::*;
pub use io::*;
pub use metrics::*;
pub use partitioner::*;
pub use precalculation::*;

pub type Index = usize;
pub type Weight = u32;
pub type Count = usize;
pub type PV = u64;
pub type TurnOrder = u8;

pub const MAX_WEIGHT: Weight = 1_431_655_765u32;
pub const INVALID_ID: u32 = u32::MAX;
