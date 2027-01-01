//! Reading and writing a [`MultiLevelPartition`] in external file formats.
//!
//! A format plugs in by implementing [`PartitionReader`], [`PartitionWriter`] or both.
//! [`MetisReader`] and [`MetisWriter`] do so for the files of METIS and KaHIP.

mod metis;

pub use metis::*;

use crate::MultiLevelPartition;

/// Builds a partition from some external format. The implementer owns its source.
pub trait PartitionReader {
    type Error;

    fn read(self) -> Result<MultiLevelPartition, Self::Error>;
}

/// Writes a partition in some external format. The implementer owns its target.
pub trait PartitionWriter {
    type Error;

    fn write(self, partition: &MultiLevelPartition) -> Result<(), Self::Error>;
}
