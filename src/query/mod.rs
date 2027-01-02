// SPDX-License-Identifier: MIT

//! Shortest-path queries, with CRP or plain Dijkstra.

use crate::{Index, Weight};

mod crp_query;
mod dijkstra;
mod path_unpacker;

pub use crp_query::CrpQuery;
pub use dijkstra::Dijkstra;
pub(crate) use path_unpacker::PathUnpacker;

/// The result of a [`Query`].
pub struct QueryResult {
    /// The vertices of the shortest path, from source to target; empty if there is none.
    pub path: Vec<Index>,
    /// The weight of the path, or [`MAX_WEIGHT`](crate::MAX_WEIGHT) if there is none.
    pub path_weight: Weight,
}

/// A way to compute shortest paths, such as [`CrpQuery`] or [`Dijkstra`].
pub trait Query {
    /// Computes the shortest path from the edge `source_id` to the edge `target_id`,
    /// using the metric `metric_id` as cost function.
    fn edge_query(&mut self, source_id: Index, target_id: Index, metric_id: Index) -> QueryResult;
    /// Computes the shortest path from the vertex `source_id` to the vertex `target_id`,
    /// using the metric `metric_id` as cost function.
    fn vertex_query(&mut self, source_id: Index, target_id: Index, metric_id: Index)
    -> QueryResult;
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) struct VertexIdPair {
    pub original_vertex: Index,
    pub id: Index,
}
