use crate::{Index, Weight};

pub struct QueryResult {
    pub path: Vec<Index>,
    pub path_weight: Weight,
}

pub trait Query {
    fn edge_query(&mut self, source_id: Index, target_id: Index, metric_id: Index) -> QueryResult;
    fn vertex_query(&mut self, source_id: Index, target_id: Index, metric_id: Index)
    -> QueryResult;
}
