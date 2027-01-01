// SPDX-License-Identifier: MIT

mod graph;
mod level_info;
mod min_id_queue;
mod multi_level_partition;
mod overlay_graph;
mod overlay_weights;

pub use graph::*;
pub use level_info::*;
pub(crate) use min_id_queue::{Entry, MinIdQueue};
pub use multi_level_partition::*;
pub use overlay_graph::*;
pub use overlay_weights::*;

use std::hash::Hash;

use crate::{Index, TurnOrder};
pub trait EdgeType {}

pub trait EdgeWeight {
    fn calculate_weight(&self) -> f32;
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Coordinate {
    pub lat: f32,
    pub lon: f32,
}

/// A vertex in the adjacency-array representation. Outgoing edges of vertex `u` are
/// `forward_edges[first_out(u)..first_out(u + 1)]`, incoming edges are
/// `backward_edges[first_in(u)..first_in(u + 1)]`. The last vertex is a sentinel.
#[derive(Debug, Default, Clone, Copy)]
pub struct Vertex {
    pub(crate) turn_table_ptr: Index,
    pub(crate) first_out: Index,
    pub(crate) first_in: Index,
    pub(crate) pv_ptr: Index,
    pub coord: Coordinate,
}

#[derive(Debug, Default, Clone)]
pub struct EdgeAttributes<W: EdgeWeight> {
    pub length: u32,
    pub weight: W,
    #[allow(dead_code, reason = "no caller yet; see #18")]
    pub(crate) max_height: f32,
}

/// An edge of the given length, with default values for everything else.
impl<W: EdgeWeight + Default> From<u32> for EdgeAttributes<W> {
    fn from(length: u32) -> Self {
        Self {
            length,
            ..Default::default()
        }
    }
}

#[derive(Debug, Default)]
pub(crate) struct Edge<W: EdgeWeight> {
    #[allow(dead_code, reason = "no caller yet; see #18")]
    pub(crate) index: Index,
    pub(crate) attributes: EdgeAttributes<W>,
}

/// Model an outgoing edge of a vertex. The edge enters vertex @a head at @a entryPoint.
#[derive(Debug, Default)]
pub struct ForwardEdge<W: EdgeWeight> {
    pub(crate) edge: Edge<W>,
    pub(crate) head: Index,
    pub(crate) entry_point: TurnOrder,
}

/// Model an incoming edge of a vertex. The edge exits vertex @a tail at @a exitPoint.
#[derive(Debug, Default)]
pub struct BackwardEdge<W: EdgeWeight> {
    pub(crate) edge: Edge<W>,
    pub(crate) tail: Index,
    pub(crate) exit_point: TurnOrder,
}

/// Models an entry or exit point in the graph.
#[derive(Debug, Default, Clone, Copy, PartialEq, Hash, Eq)]
pub struct SubVertex {
    original_id: Index,
    turn_order: TurnOrder,
    exit: bool,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct VertexIdPair {
    pub original_vertex: Index,
    pub id: Index,
}
