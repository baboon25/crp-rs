use std::fs::File;
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::path::Path;

use crate::{Count, Index, PV};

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

    /// Reads a partition from a `.mlp` file.
    pub fn read(path: impl AsRef<Path>) -> io::Result<Self> {
        Self::read_from(BufReader::new(File::open(path)?))
    }

    /// Writes the partition as a `.mlp` file.
    pub fn write(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let mut writer = BufWriter::new(File::create(path)?);
        self.write_to(&mut writer)?;
        writer.flush()
    }

    /// Reads the `.mlp` text format: the number of levels, the cell count of each
    /// level, the number of vertices and the cell number of each vertex, one per line.
    pub fn read_from(reader: impl BufRead) -> io::Result<Self> {
        let mut lines = reader.lines();
        let mut next = |what: &str| -> io::Result<u64> {
            let line = lines
                .next()
                .ok_or_else(|| invalid_data(format!("missing {what}")))??;
            line.trim()
                .parse()
                .map_err(|e| invalid_data(format!("invalid {what} {line:?}: {e}")))
        };

        let level_count = next("number of levels")? as usize;
        let cell_counts = (0..level_count)
            .map(|_| next("cell count").map(|n| n as Count))
            .collect::<io::Result<Vec<_>>>()?;
        if cell_counts.contains(&0) {
            return Err(invalid_data("a level has no cells".into()));
        }
        if total_bits(&cell_counts) > PV::BITS {
            return Err(invalid_data("the levels need more than 64 bits".into()));
        }

        let vertex_count = next("number of vertices")? as usize;
        let mut partition = Self::new(cell_counts, vertex_count);
        for vertex in 0..vertex_count {
            let cell_number = next("cell number")?;
            partition.check_cell_number(vertex, cell_number)?;
            partition.cell_numbers[vertex] = cell_number;
        }
        Ok(partition)
    }

    /// Checks that `cell_number` names an existing cell on every level and sets
    /// no bits above the last level, the invariant [`set_cell`](Self::set_cell) keeps.
    fn check_cell_number(&self, vertex: Index, cell_number: PV) -> io::Result<()> {
        let width = *self.pv_offsets.last().unwrap() as u32;
        if cell_number.checked_shr(width).unwrap_or(0) != 0 {
            return Err(invalid_data(format!(
                "vertex {vertex}: cell number {cell_number} sets bits above the last level"
            )));
        }
        for level in 0..self.level_count() {
            let (shift, mask) = self.field(level);
            let cell = (cell_number >> shift) & mask;
            if cell >= self.cell_counts[level] as PV {
                return Err(invalid_data(format!(
                    "vertex {vertex}: cell {cell} does not exist on level {level}"
                )));
            }
        }
        Ok(())
    }

    /// Writes the format [`read_from`](Self::read_from) reads.
    pub fn write_to(&self, mut writer: impl Write) -> io::Result<()> {
        writeln!(writer, "{}", self.cell_counts.len())?;
        for count in &self.cell_counts {
            writeln!(writer, "{count}")?;
        }
        writeln!(writer, "{}", self.cell_numbers.len())?;
        for cell_number in &self.cell_numbers {
            writeln!(writer, "{cell_number}")?;
        }
        Ok(())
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

fn invalid_data(message: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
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

    #[test]
    fn a_one_cell_level_above_all_64_bits_is_always_cell_0() {
        let mut partition = MultiLevelPartition::new(vec![usize::MAX, 1], 1);
        partition.set_cell(0, 0, usize::MAX - 1);
        partition.set_cell(1, 0, 0);

        assert_eq!(partition.cell(0, 0), usize::MAX - 1);
        assert_eq!(partition.cell(1, 0), 0);

        let mut text = Vec::new();
        partition.write_to(&mut text).unwrap();
        let read = MultiLevelPartition::read_from(text.as_slice()).unwrap();
        assert_eq!(read.cell(1, 0), 0);
    }

    #[test]
    fn written_partition_reads_back_unchanged() {
        let partition = fixture();
        let mut text = Vec::new();
        partition.write_to(&mut text).unwrap();

        let read = MultiLevelPartition::read_from(text.as_slice()).unwrap();

        assert_eq!(read, partition);
    }

    #[test]
    fn karlsruhe_partition_has_every_vertex_in_an_existing_cell() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/examples/karlsruhe/karlsruhe.mlp"
        );
        let partition = MultiLevelPartition::read(path).unwrap();

        assert_eq!(partition.level_count(), 3);
        assert_eq!(partition.vertex_count(), 63_978);
        for level in 0..partition.level_count() {
            for vertex in 0..partition.vertex_count() {
                assert!(partition.cell(level, vertex) < partition.cell_count(level));
            }
        }
        // 21402 = 0b10_10011_10011010: cells 154, 19 and 2 on levels 0, 1 and 2
        assert_eq!(partition.cell_number(0), 21402);
        assert_eq!([0, 1, 2].map(|l| partition.cell(l, 0)), [154, 19, 2]);
    }

    #[test]
    fn rejects_malformed_input() {
        let cases = [
            ("", "missing number of levels"),
            ("2\n4\n", "missing cell count"),
            ("1\n4\n2\n0\n", "missing cell number"),
            ("1\nfour\n", "invalid cell count"),
            ("1\n0\n0\n", "a level has no cells"),
            ("2\n8589934592\n8589934592\n0\n", "more than 64 bits"),
            // levels of 2 and 1 bits: level 0 holds 3 in a field that fits 0..=3
            ("2\n3\n2\n1\n3\n", "cell 3 does not exist on level 0"),
            ("2\n3\n2\n1\n8\n", "sets bits above the last level"),
        ];
        for (input, message) in cases {
            let error = MultiLevelPartition::read_from(input.as_bytes()).unwrap_err();
            assert_eq!(error.kind(), io::ErrorKind::InvalidData, "{input:?}");
            assert!(error.to_string().contains(message), "{input:?}: {error}");
        }
    }

    #[test]
    fn missing_file_is_an_error() {
        let error = MultiLevelPartition::read("does/not/exist.mlp").unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::NotFound);
    }
}
