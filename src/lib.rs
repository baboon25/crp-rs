// The crate is still being built: allow items that are not used yet.
// Remove this once the public API is in place.
#![allow(dead_code)]

pub mod datastructures;

pub(crate) const INVALID_ID: usize = 4294967295;

pub(crate) type Index = usize;
pub(crate) type Count = usize;
pub(crate) type PV = u64;
pub(crate) type TurnOrder = u8;
