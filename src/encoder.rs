// SPDX-License-Identifier: MIT

//! Turning values into the bytes of a file format and back.
//!
//! Neither trait reads or writes anything itself: the caller moves the bytes, so any file
//! or stream works, sync or async.

use std::io::{self, Write};

use crate::{Index, mlp::Layer};

/// Turns a value into the bytes of a file.
pub trait Encoder {
    /// The value a file holds.
    type Item;
    /// Returns the bytes of the file for `item`, in chunks to be written one after the other.
    fn encode(&self, item: &Self::Item) -> impl Iterator<Item = Vec<u8>>;
}

/// Builds a value from the bytes of a file, fed piece by piece.
pub trait Decoder {
    /// The value a file holds.
    type Item;
    /// Why the bytes are not a valid file.
    type Error;

    /// Takes the next bytes of the file. They may end anywhere, even within a line.
    fn feed(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;

    /// Returns the value. Call it once the whole file has been fed; it fails if the file is
    /// incomplete.
    fn finish(self) -> Result<Self::Item, Self::Error>;
}

/// Writes the partition files of METIS and KaHIP: line `v` holds the cell of vertex `v`.
///
/// A file describes a single level, so a partition takes one file per [`Layer`].
#[derive(Debug, Default, Clone, Copy)]
pub struct MetisEncoder;

impl MetisEncoder {
    const CELLS_PER_CHUNK: usize = 4096;
}

impl Encoder for MetisEncoder {
    type Item = Layer;

    fn encode(&self, layer: &Layer) -> impl Iterator<Item = Vec<u8>> {
        layer.cells().chunks(Self::CELLS_PER_CHUNK).map(|cells| {
            let mut chunk = Vec::new();
            for cell in cells {
                writeln!(chunk, "{cell}").expect("writing to a Vec never fails");
            }
            chunk
        })
    }
}

/// Reads the files [`MetisEncoder`] writes. Each file needs a new decoder.
#[derive(Debug, Default)]
pub struct MetisDecoder {
    /// Cells decoded so far.
    cells: Vec<Index>,
    /// Start of a line whose end has not been fed yet.
    line: Vec<u8>,
}

impl MetisDecoder {
    /// Decodes the buffered line.
    fn finish_line(&mut self) -> io::Result<()> {
        let line = String::from_utf8_lossy(&self.line);
        let cell = line.trim().parse().map_err(|e| {
            let number = self.cells.len() + 1;
            let message = format!("line {number}: invalid cell {line:?}: {e}");
            io::Error::new(io::ErrorKind::InvalidData, message)
        })?;
        self.cells.push(cell);
        self.line.clear();
        Ok(())
    }
}

impl Decoder for MetisDecoder {
    type Item = Layer;
    type Error = io::Error;

    fn feed(&mut self, bytes: &[u8]) -> io::Result<()> {
        for part in bytes.split_inclusive(|&byte| byte == b'\n') {
            self.line.extend_from_slice(part);
            if part.ends_with(b"\n") {
                self.finish_line()?;
            }
        }
        Ok(())
    }

    fn finish(mut self) -> io::Result<Layer> {
        // the last line may lack a line break
        if !self.line.is_empty() {
            self.finish_line()?;
        }
        Ok(Layer::new(self.cells))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(pieces: &[&[u8]]) -> io::Result<Vec<Index>> {
        let mut decoder = MetisDecoder::default();
        for piece in pieces {
            decoder.feed(piece)?;
        }
        Ok(decoder.finish()?.cells().to_vec())
    }

    #[test]
    fn encodes_one_cell_per_line() {
        let file: Vec<u8> = MetisEncoder
            .encode(&Layer::new(vec![12, 0, 3]))
            .flatten()
            .collect();
        assert_eq!(file, b"12\n0\n3\n");
    }

    #[test]
    fn layer_of_several_chunks_decodes_unchanged() {
        let layer = Layer::new((0..10_000).collect());
        let mut decoder = MetisDecoder::default();
        for chunk in MetisEncoder.encode(&layer) {
            decoder.feed(&chunk).unwrap();
        }
        assert_eq!(decoder.finish().unwrap(), layer);
    }

    #[test]
    fn file_can_be_split_anywhere() {
        let file = b"12\r\n0\n345";
        for split in 0..=file.len() {
            let (start, end) = file.split_at(split);
            assert_eq!(decode(&[start, end]).unwrap(), [12, 0, 345], "at {split}");
        }
    }

    #[test]
    fn rejects_lines_that_are_not_a_cell() {
        for file in ["0\nx\n", "0\n-1\n", "0\n\n1\n", "0\n1 2\n", "0\nx"] {
            let error = decode(&[file.as_bytes()]).unwrap_err();
            assert_eq!(error.kind(), io::ErrorKind::InvalidData, "{file:?}");
            assert!(
                error.to_string().starts_with("line 2:"),
                "{file:?}: {error}"
            );
        }
    }
}
