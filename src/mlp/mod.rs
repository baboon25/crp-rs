// SPDX-License-Identifier: MIT

//! Reading and writing a [`MultiLevelPartition`] in external file formats.
//!
//! A format plugs in by implementing [`PartitionReader`], [`PartitionWriter`] or both.
//! [`MetisReader`] and [`MetisWriter`] do so for the files of METIS and KaHIP.

mod metis;

use std::collections::HashMap;
use std::io;

use crate::{Count, Index, PV};
pub use metis::*;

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

/// For every vertex, the cell it lies in on every level of the overlay graph.
///
/// The cells of a vertex are packed into one [`PV`]: level `l` occupies the bits
/// `pv_offsets[l]..pv_offsets[l + 1]`, which are just enough for that level's cell count.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MultiLevelPartition {
    /// Number of cells on each level.
    cell_counts: Vec<Count>,
    /// Bit offset of each level in a cell number, plus the total width at the end.
    pv_offsets: Vec<u8>,
    /// Packed cells of each vertex.
    cell_numbers: Vec<PV>,
}

impl MultiLevelPartition {
    /// A partition with `cell_counts[l]` cells on level `l`, all vertices in cell 0
    /// on every level.
    ///
    /// Panics if a level has no cells or the levels need more than 64 bits together.
    pub fn new(cell_counts: Vec<Count>, vertex_count: Count) -> Self {
        let pv_offsets = pv_offsets(&cell_counts);
        Self {
            cell_counts,
            pv_offsets,
            cell_numbers: vec![0; vertex_count],
        }
    }

    /// Combines one layer per level into a partition, finest first. The opposite of
    /// [`layers`](Self::layers).
    ///
    /// Layers don't know their cell count, so each level gets as many cells as its highest
    /// cell number requires.
    ///
    /// Fails if there are no layers, they differ in their number of vertices, they need more
    /// than 64 bits together, or a cell is not contained in a single cell of the next level.
    pub fn from_layers(layers: impl IntoIterator<Item = Layer>) -> io::Result<Self> {
        let layers: Vec<Layer> = layers.into_iter().collect();
        let Some(finest) = layers.first() else {
            return Err(invalid_data("a partition needs at least one level".into()));
        };

        let vertex_count = finest.cells.len();
        for (level, layer) in layers.iter().enumerate() {
            if layer.cells.len() != vertex_count {
                return Err(invalid_data(format!(
                    "level {level} has {} vertices, level 0 has {vertex_count}",
                    layer.cells.len()
                )));
            }
        }

        let cell_counts = layers
            .iter()
            .map(|layer| {
                layer
                    .cells
                    .iter()
                    .max()
                    .map_or(Some(1), |cell| cell.checked_add(1))
            })
            .collect::<Option<Vec<Count>>>()
            .filter(|cell_counts| total_bits(cell_counts) <= PV::BITS)
            .ok_or_else(|| invalid_data("the levels need more than 64 bits".into()))?;
        for (level, pair) in layers.windows(2).enumerate() {
            check_nesting(level, &pair[0].cells, &pair[1].cells)?;
        }

        let mut partition = Self::new(cell_counts, vertex_count);
        for (level, layer) in layers.iter().enumerate() {
            for (vertex, &cell) in layer.cells.iter().enumerate() {
                partition.set_cell(level, vertex, cell);
            }
        }
        Ok(partition)
    }

    #[inline]
    pub fn level_count(&self) -> Count {
        self.cell_counts.len()
    }

    #[inline]
    pub fn cell_count(&self, level: Index) -> Count {
        self.cell_counts[level]
    }

    #[inline]
    pub fn vertex_count(&self) -> Count {
        self.cell_numbers.len()
    }

    /// Bit offset of each level in a cell number, plus the total width at the end.
    #[inline]
    pub fn pv_offsets(&self) -> &[u8] {
        &self.pv_offsets
    }

    /// All cells of `vertex`, packed.
    #[inline]
    pub fn cell_number(&self, vertex: Index) -> PV {
        self.cell_numbers[vertex]
    }

    /// The cell of `vertex` on `level`.
    #[inline]
    pub fn cell(&self, level: Index, vertex: Index) -> Index {
        let (shift, mask) = self.field(level);
        ((self.cell_numbers[vertex] >> shift) & mask) as Index
    }

    /// Puts `vertex` into `cell` on `level`, replacing its previous cell there.
    pub fn set_cell(&mut self, level: Index, vertex: Index, cell: Index) {
        assert!(
            cell < self.cell_counts[level],
            "cell {cell} does not exist on level {level}"
        );
        let (shift, mask) = self.field(level);
        let cell_number = &mut self.cell_numbers[vertex];
        *cell_number = (*cell_number & !(mask << shift)) | ((cell as PV) << shift);
    }

    /// Splits the partition into its layers, one per level, finest first.
    pub fn layers(&self) -> impl Iterator<Item = Layer> + '_ {
        (0..self.level_count()).map(|level| Layer {
            cells: (0..self.vertex_count())
                .map(|vertex| self.cell(level, vertex))
                .collect(),
        })
    }

    /// Shift and (unshifted) mask of `level`'s bits in a cell number.
    #[inline]
    fn field(&self, level: Index) -> (u32, PV) {
        let shift = self.pv_offsets[level] as u32;
        let width = self.pv_offsets[level + 1] as u32 - shift;
        if width == 0 {
            // one cell: no bits, so the cell is always 0 (and shift could be 64)
            return (0, 0);
        }
        let mask = 1u64.checked_shl(width).map_or(PV::MAX, |bit| bit - 1);
        (shift, mask)
    }
}

/// A single level of a [`MultiLevelPartition`]: the cell each vertex lies in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Layer {
    cells: Vec<Index>,
}

impl Layer {
    /// A layer with vertex `v` in cell `cells[v]`.
    pub fn new(cells: Vec<Index>) -> Self {
        Self { cells }
    }

    /// The cell of each vertex, in vertex order.
    #[inline]
    pub fn cells(&self) -> &[Index] {
        &self.cells
    }
}

/// Checks that every cell of `level` lies in a single cell of the next level.
fn check_nesting(level: Index, cells: &[Index], parents: &[Index]) -> io::Result<()> {
    let mut parent_of = HashMap::new();
    for (&cell, &parent) in cells.iter().zip(parents) {
        let expected = *parent_of.entry(cell).or_insert(parent);
        if parent != expected {
            return Err(invalid_data(format!(
                "cell {cell} on level {level} lies in cells {expected} and {parent} on level {}",
                level + 1
            )));
        }
    }
    Ok(())
}

fn invalid_data(message: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

/// Bits needed to tell `cell_count` cells apart: `ceil(log2(cell_count))`.
fn bits_for(cell_count: Count) -> u32 {
    assert!(cell_count > 0, "a level has no cells");
    (cell_count - 1).checked_ilog2().map_or(0, |log| log + 1)
}

fn total_bits(cell_counts: &[Count]) -> u32 {
    cell_counts.iter().map(|&count| bits_for(count)).sum()
}

fn pv_offsets(cell_counts: &[Count]) -> Vec<u8> {
    assert!(
        total_bits(cell_counts) <= PV::BITS,
        "the levels need more than 64 bits"
    );
    std::iter::once(0)
        .chain(cell_counts.iter().scan(0, |offset, &count| {
            *offset += bits_for(count) as u8;
            Some(*offset)
        }))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Levels of 3, 1 and 2 bits, so a mask of the wrong width picks up a
    /// neighbouring level.
    fn fixture() -> MultiLevelPartition {
        let mut partition = MultiLevelPartition::new(vec![5, 2, 3], 4);
        let cells = [[4, 1, 2], [0, 0, 0], [3, 1, 0], [1, 0, 2]];
        for (vertex, vertex_cells) in cells.iter().enumerate() {
            for (level, &cell) in vertex_cells.iter().enumerate() {
                partition.set_cell(level, vertex, cell);
            }
        }
        partition
    }

    #[test]
    fn each_level_returns_the_cell_it_was_given() {
        let partition = fixture();
        let cells: Vec<Vec<Index>> = (0..4)
            .map(|v| (0..3).map(|l| partition.cell(l, v)).collect())
            .collect();
        assert_eq!(cells, [[4, 1, 2], [0, 0, 0], [3, 1, 0], [1, 0, 2]]);
    }

    #[test]
    fn each_layer_holds_the_cells_of_its_level() {
        let partition = fixture();
        let layers: Vec<Layer> = partition.layers().collect();

        let cells: Vec<&[Index]> = layers.iter().map(Layer::cells).collect();
        assert_eq!(cells, [[4, 0, 3, 1], [1, 0, 1, 0], [2, 0, 0, 2]]);
    }

    fn from_layers(layers: &[&[Index]]) -> io::Result<MultiLevelPartition> {
        MultiLevelPartition::from_layers(layers.iter().map(|cells| Layer::new(cells.to_vec())))
    }

    #[test]
    fn layers_combine_to_the_same_partition() {
        // cells 0 and 1 lie in cell 0 of the next level, cells 2 and 3 in cell 1
        let layers: [&[Index]; 3] = [&[3, 0, 1, 2], &[1, 0, 0, 1], &[0, 0, 0, 0]];
        let partition = from_layers(&layers).unwrap();

        assert_eq!(
            [0, 1, 2].map(|level| partition.cell_count(level)),
            [4, 2, 1]
        );
        let split: Vec<Layer> = partition.layers().collect();
        assert_eq!(split, layers.map(|cells| Layer::new(cells.to_vec())));
    }

    #[test]
    fn rejects_layers_that_do_not_fit_together() {
        const MAX: Index = Index::MAX;
        let cases: [(&[&[Index]], &str); 5] = [
            (&[], "at least one level"),
            (&[&[0, 1], &[0]], "level 1 has 1 vertices, level 0 has 2"),
            (
                &[&[0, 0], &[0, 1]],
                "cell 0 on level 0 lies in cells 0 and 1",
            ),
            (&[&[MAX - 1], &[1]], "more than 64 bits"),
            (&[&[MAX]], "more than 64 bits"),
        ];
        for (layers, message) in cases {
            let error = from_layers(layers).unwrap_err();
            assert_eq!(error.kind(), io::ErrorKind::InvalidData, "{layers:?}");
            assert!(error.to_string().contains(message), "{layers:?}: {error}");
        }
    }

    #[test]
    fn setting_a_cell_again_replaces_it() {
        let mut partition = fixture();

        partition.set_cell(0, 0, 3);

        assert_eq!(partition.cell(0, 0), 3);
        assert_eq!(partition.cell(1, 0), 1, "the next level was changed");
    }

    #[test]
    fn a_level_with_one_cell_takes_no_bits() {
        let mut partition = MultiLevelPartition::new(vec![1, 4], 1);
        partition.set_cell(1, 0, 3);

        assert_eq!(partition.pv_offsets(), [0, 0, 2]);
        assert_eq!(partition.cell(0, 0), 0);
        assert_eq!(partition.cell(1, 0), 3);
    }

    #[test]
    fn a_level_can_use_all_64_bits() {
        let mut partition = MultiLevelPartition::new(vec![usize::MAX], 1);
        partition.set_cell(0, 0, usize::MAX - 1);
        assert_eq!(partition.cell(0, 0), usize::MAX - 1);
    }
}
