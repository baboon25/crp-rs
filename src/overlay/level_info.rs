// SPDX-License-Identifier: MIT

use crate::{Count, Index, PV};

/// Where each level of the overlay graph lies in a cell number. Levels are counted
/// from 1; level 0 is the graph itself and has no cells, so it is not a valid
/// argument for the methods that take a level. Level `l` occupies the bits
/// `offset[l - 1]..offset[l]` of a cell number.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LevelInfo {
    offset: Vec<u8>,
}

impl LevelInfo {
    /// Creates the layout from the bit offsets of the levels, as
    /// [`MultiLevelPartition::pv_offsets`](crate::mlp::MultiLevelPartition::pv_offsets)
    /// gives them. The offsets are trusted, not checked: they start at 0, never
    /// decrease, and end at most at 64.
    pub fn new(offset: Vec<u8>) -> Self {
        Self { offset }
    }

    /// The level on which a query from the vertex with `s_cell_number` to the vertex
    /// with `t_cell_number` searches at a vertex with `v_cell_number`.
    #[inline]
    pub fn query_level(&self, s_cell_number: PV, t_cell_number: PV, v_cell_number: PV) -> Index {
        let l_sv = self.highest_differing_level(s_cell_number, v_cell_number);
        let l_tv = self.highest_differing_level(v_cell_number, t_cell_number);
        l_sv.min(l_tv)
    }

    /// The cell on level `l` in `cell_number`.
    #[inline]
    pub fn cell_number_on_level(&self, l: Index, cell_number: PV) -> Index {
        debug_assert!(0 < l && l < self.offset.len());
        let mask = PV::MAX
            .checked_shl(self.offset[l] as u32)
            .map_or(PV::MAX, |high_bits| !high_bits);
        checked_shr(cell_number & mask, self.offset[l - 1]) as Index
    }

    /// Returns the highest level on which the cell numbers `c1` and `c2` name
    /// different cells. If no such level exists, returns 0.
    #[inline]
    pub fn highest_differing_level(&self, c1: PV, c2: PV) -> Index {
        let diff = c1 ^ c2;
        if diff == 0 {
            return 0;
        }

        (1..self.offset.len())
            .rev()
            .find(|&l| checked_shr(diff, self.offset[l - 1]) > 0)
            .unwrap_or(0)
    }

    /// The bits of `cell_number` from level `l` upwards, which name its cell on `l`.
    #[inline]
    pub fn truncate_to_level(&self, cell_number: PV, l: Index) -> PV {
        debug_assert!(0 < l && l <= self.level_count());
        checked_shr(cell_number, self.offset[l - 1])
    }

    #[inline]
    pub fn level_count(&self) -> Count {
        self.offset.len() - 1
    }

    #[inline]
    pub fn offsets(&self) -> &[u8] {
        &self.offset
    }
}

/// `value >> bits`, but 0 when `bits` is 64. A one-cell level above a full 64 bits
/// starts at offset 64, where a plain shift would overflow.
#[inline]
fn checked_shr(value: PV, bits: u8) -> PV {
    value.checked_shr(bits as u32).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Levels of 3, 1 and 2 bits, so a shift or mask of the wrong width picks up a
    /// neighboring level.
    fn level_info() -> LevelInfo {
        LevelInfo::new(vec![0, 3, 4, 6])
    }

    /// Packs `cells[l - 1]` into level `l` of a cell number.
    fn cell_number(cells: [PV; 3]) -> PV {
        cells[0] | (cells[1] << 3) | (cells[2] << 4)
    }

    #[test]
    fn cell_number_on_level_extracts_only_that_level() {
        let info = level_info();
        let c = cell_number([0b101, 0b1, 0b10]);

        assert_eq!(
            [1, 2, 3].map(|l| info.cell_number_on_level(l, c)),
            [0b101, 0b1, 0b10]
        );
    }

    #[test]
    fn a_level_can_use_all_64_bits() {
        let info = LevelInfo::new(vec![0, 64]);
        assert_eq!(
            info.cell_number_on_level(1, PV::MAX - 1),
            (PV::MAX - 1) as Index
        );
    }

    #[test]
    fn highest_differing_level_is_the_top_level_with_different_cells() {
        let info = level_info();
        let c = cell_number([1, 0, 2]);

        assert_eq!(info.highest_differing_level(c, c), 0, "identical");
        assert_eq!(info.highest_differing_level(c, cell_number([2, 0, 2])), 1);
        assert_eq!(info.highest_differing_level(c, cell_number([1, 1, 2])), 2);
        assert_eq!(info.highest_differing_level(c, cell_number([2, 1, 1])), 3);
    }

    #[test]
    fn a_level_with_one_cell_never_differs() {
        // level 2 has one cell and takes no bits
        let info = LevelInfo::new(vec![0, 2, 2, 3]);

        assert_eq!(info.highest_differing_level(0b000, 0b001), 1);
        assert_eq!(info.highest_differing_level(0b000, 0b100), 3);
    }

    #[test]
    fn a_one_cell_level_above_all_64_bits_never_differs() {
        // level 1 uses all 64 bits, so level 2 starts at offset 64
        let info = LevelInfo::new(vec![0, 64, 64]);

        assert_eq!(info.highest_differing_level(0, PV::MAX), 1);
        assert_eq!(info.truncate_to_level(PV::MAX, 2), 0);
        assert_eq!(info.cell_number_on_level(2, PV::MAX), 0);
    }

    #[test]
    fn truncated_cell_numbers_are_equal_exactly_from_the_shared_levels_up() {
        let info = level_info();
        let (a, b) = (cell_number([1, 1, 2]), cell_number([5, 1, 2]));

        assert_ne!(info.truncate_to_level(a, 1), info.truncate_to_level(b, 1));
        assert_eq!(info.truncate_to_level(a, 2), info.truncate_to_level(b, 2));
        assert_eq!(info.truncate_to_level(a, 3), info.truncate_to_level(b, 3));
    }

    #[test]
    fn query_level_is_the_lowest_level_that_leaves_both_endpoint_cells() {
        let info = level_info();
        let s = cell_number([0, 0, 0]);
        let t = cell_number([0, 1, 1]);

        assert_eq!(info.query_level(s, t, s), 0, "in the cell of s");
        assert_eq!(info.query_level(s, t, t), 0, "in the cell of t");
        assert_eq!(
            info.query_level(s, t, cell_number([1, 0, 0])),
            1,
            "next to s"
        );
        assert_eq!(
            info.query_level(s, t, cell_number([0, 0, 1])),
            2,
            "between both"
        );
        assert_eq!(
            info.query_level(s, s, cell_number([0, 0, 1])),
            3,
            "far from s"
        );
    }
}
