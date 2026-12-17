mod algorithm;

pub use algorithm::{Query, QueryResult};

pub type Index = usize;
pub type Weight = u32;

pub const MAX_WEIGHT: Weight = 1_431_655_765u32;