// SPDX-License-Identifier: MIT

pub mod encoder;
pub mod graph;
pub mod metric;
mod min_id_queue;
pub mod mlp;
pub mod overlay;
pub mod query;

pub type Index = usize;
pub type Weight = u32;
pub type Count = usize;
pub type PV = u64;
pub type TurnOrder = u8;

pub const MAX_WEIGHT: Weight = 1_431_655_765u32;
pub const INVALID_ID: u32 = u32::MAX;
