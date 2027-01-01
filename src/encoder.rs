//! Turning values into the bytes of a file format and back.
//!
//! Neither trait reads or writes anything itself: the caller moves the bytes, so any file
//! or stream works, sync or async.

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
