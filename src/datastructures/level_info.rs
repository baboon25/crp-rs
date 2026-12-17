use crate::datastructures::{Index, PV};

use super::Level;

#[derive(Debug, Default)]
pub struct LevelInfo{
    offset: Vec<Level>
}

impl LevelInfo{
    pub fn new(offset: Vec<Level>) -> Self{
        Self { offset }
    }

    pub fn get_query_level(&self, s_cell_num: Level, t_cell_num: Level, v_cell_num: Level) -> Level{
        let l_sv = self.get_cell_number_on_level(s_cell_num, v_cell_num);
        let l_tv = self.get_cell_number_on_level(v_cell_num, t_cell_num);
        todo!()
    }

    pub fn get_cell_number_on_level(&self, l: Index, cell_num: PV) -> Index{
        debug_assert!(0 < l && (l as usize) < self.offset.len());
        (cell_num & !(!0 << self.offset[l]) >> self.offset[l-1]) as Index
    }
}