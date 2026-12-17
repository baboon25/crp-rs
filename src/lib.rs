mod algorithm;
mod datastructures;

pub use datastructures::*;

pub use algorithm::{Query, QueryResult};

pub type Index = usize;
pub type Weight = u32;
pub type Count = usize;
pub type PV = u64;
pub type TurnOrder = u8;

pub const MAX_WEIGHT: Weight = 1_431_655_765u32;
pub const INVALID_ID: usize = 4294967295;
