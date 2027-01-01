use std::fs::File;
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::path::Path;

use crate::datastructures::total_bits;
use crate::{Count, Index, MultiLevelPartition, PV, PartitionReader, PartitionWriter};

/// Reads the partition files of METIS and KaHIP: line `v` holds the cell of vertex `v`.
///
/// Such a file describes a single level, so this wraps one source per level, finest
/// level first.
#[derive(Debug)]
pub struct MetisReader<R>(pub Vec<R>);

impl MetisReader<BufReader<File>> {
    /// Opens one file per level, finest level first.
    pub fn from_paths(paths: impl IntoIterator<Item = impl AsRef<Path>>) -> io::Result<Self> {
        paths
            .into_iter()
            .map(|path| File::open(path).map(BufReader::new))
            .collect::<io::Result<_>>()
            .map(Self)
    }
}

impl<R: BufRead> PartitionReader for MetisReader<R> {
    type Error = io::Error;

    /// The files don't store cell counts, so each level gets as many cells as its highest
    /// cell number requires.
    ///
    /// Fails if a line is not a cell number, the levels differ in their number of vertices,
    /// or a cell is not contained in a single cell of the next level.
    fn read(self) -> io::Result<MultiLevelPartition> {
        let levels = self
            .0
            .into_iter()
            .map(read_level)
            .collect::<io::Result<Vec<_>>>()?;
        let Some(finest) = levels.first() else {
            return Err(invalid_data("a partition needs at least one level".into()));
        };

        let vertex_count = finest.len();
        for (level, cells) in levels.iter().enumerate() {
            if cells.len() != vertex_count {
                return Err(invalid_data(format!(
                    "level {level} has {} vertices, level 0 has {vertex_count}",
                    cells.len()
                )));
            }
        }

        let cell_counts: Vec<Count> = levels
            .iter()
            .map(|cells| cells.iter().max().map_or(1, |&highest| highest + 1))
            .collect();
        if total_bits(&cell_counts) > PV::BITS {
            return Err(invalid_data("the levels need more than 64 bits".into()));
        }
        for (level, pair) in levels.windows(2).enumerate() {
            check_nesting(level, &pair[0], &pair[1])?;
        }

        let mut partition = MultiLevelPartition::new(cell_counts, vertex_count);
        for (level, cells) in levels.iter().enumerate() {
            for (vertex, &cell) in cells.iter().enumerate() {
                partition.set_cell(level, vertex, cell);
            }
        }
        Ok(partition)
    }
}

/// Writes the files [`MetisReader`] reads, to one target per level, finest level first.
#[derive(Debug)]
pub struct MetisWriter<W>(pub Vec<W>);

impl MetisWriter<BufWriter<File>> {
    /// Creates one file per level, finest level first, replacing existing files.
    pub fn from_paths(paths: impl IntoIterator<Item = impl AsRef<Path>>) -> io::Result<Self> {
        paths
            .into_iter()
            .map(|path| File::create(path).map(BufWriter::new))
            .collect::<io::Result<_>>()
            .map(Self)
    }
}

impl<W: Write> PartitionWriter for MetisWriter<W> {
    type Error = io::Error;

    /// Fails if the number of targets differs from the number of levels.
    fn write(self, partition: &MultiLevelPartition) -> io::Result<()> {
        if self.0.len() != partition.level_count() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "{} targets for {} levels",
                    self.0.len(),
                    partition.level_count()
                ),
            ));
        }
        for (level, mut target) in self.0.into_iter().enumerate() {
            for vertex in 0..partition.vertex_count() {
                writeln!(target, "{}", partition.cell(level, vertex))?;
            }
            target.flush()?;
        }
        Ok(())
    }
}

/// The cell of each vertex on one level.
fn read_level(source: impl BufRead) -> io::Result<Vec<Index>> {
    source
        .lines()
        .enumerate()
        .map(|(i, line)| {
            let line = line?;
            let cell: u32 = line
                .trim()
                .parse()
                .map_err(|e| invalid_data(format!("line {}: invalid cell {line:?}: {e}", i + 1)))?;
            Ok(cell as Index)
        })
        .collect()
}

/// Checks that every cell of `level` lies in a single cell of the next level.
fn check_nesting(level: Index, cells: &[Index], parents: &[Index]) -> io::Result<()> {
    let mut parent_of = std::collections::HashMap::new();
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

#[cfg(test)]
mod tests {
    use super::*;

    fn read(levels: &[&str]) -> io::Result<MultiLevelPartition> {
        MetisReader(levels.iter().map(|text| text.as_bytes()).collect()).read()
    }

    #[test]
    fn reads_one_file_per_level() {
        let partition = read(&["2\n0\n1\n2\n", "1\n0\n0\n1\n"]).unwrap();

        assert_eq!(partition.level_count(), 2);
        assert_eq!([0, 1].map(|level| partition.cell_count(level)), [3, 2]);
        assert_eq!([0, 1, 2, 3].map(|v| partition.cell(0, v)), [2, 0, 1, 2]);
        assert_eq!([0, 1, 2, 3].map(|v| partition.cell(1, v)), [1, 0, 0, 1]);
    }

    #[test]
    fn writes_one_file_per_level() {
        let mut partition = MultiLevelPartition::new(vec![3, 2], 3);
        for (vertex, [cell, parent]) in [[2, 1], [0, 0], [1, 0]].into_iter().enumerate() {
            partition.set_cell(0, vertex, cell);
            partition.set_cell(1, vertex, parent);
        }
        let mut files = [Vec::new(), Vec::new()];

        MetisWriter(files.iter_mut().collect())
            .write(&partition)
            .unwrap();

        assert_eq!(files, [b"2\n0\n1\n", b"1\n0\n0\n"]);
    }

    #[test]
    fn rejects_a_wrong_number_of_targets() {
        let partition = MultiLevelPartition::new(vec![3, 2], 3);
        let error = MetisWriter(vec![Vec::new()]).write(&partition).unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::InvalidInput);
    }

    #[test]
    fn rejects_malformed_input() {
        let cases: [(&[&str], &str); 6] = [
            (&[], "at least one level"),
            (&["0\nx\n"], "line 2: invalid cell"),
            (&["0\n-1\n"], "line 2: invalid cell"),
            (&["0\n1\n", "0\n"], "level 1 has 1 vertices, level 0 has 2"),
            (
                &["0\n0\n", "0\n1\n"],
                "cell 0 on level 0 lies in cells 0 and 1",
            ),
            (
                &["4294967295\n", "4294967295\n", "1\n"],
                "more than 64 bits",
            ),
        ];
        for (levels, message) in cases {
            let error = read(levels).unwrap_err();
            assert_eq!(error.kind(), io::ErrorKind::InvalidData, "{levels:?}");
            assert!(error.to_string().contains(message), "{levels:?}: {error}");
        }
    }
}
