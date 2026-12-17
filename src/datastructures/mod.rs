mod graph;

pub use graph::*;

use std::hash::{Hash, Hasher};

pub(crate) const INVALID_ID: usize = 4294967295;

pub(crate) type Index = usize;
pub(crate) type Count = usize;
pub(crate) type PV = u64;
pub(crate) type TurnOrder = u8;

pub trait EdgeType {}

pub trait Weight {
    fn calculate_weight(&self) -> f32;
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Coordinate {
    lat: f32,
    lon: f32,
}

/// A vertex in the adjacency-array representation. Outgoing edges of vertex `u` are
/// `forward_edges[first_out(u)..first_out(u + 1)]`, incoming edges are
/// `backward_edges[first_in(u)..first_in(u + 1)]`. The last vertex is a sentinel.
#[derive(Debug, Default, Clone, Copy)]
pub struct Vertex {
    turn_table_ptr: Index,
    first_out: Index,
    first_in: Index,
    pv_ptr: Index,
    coord: Coordinate,
}

#[derive(Debug, Default)]
pub struct EdgeAttributes<W: Weight> {
    pub length: u32,
    pub weight: W,
    max_height: f32,
}

#[derive(Debug, Default)]
struct Edge<W: Weight> {
    index: Index,
    attributes: EdgeAttributes<W>,
}

/// Model an outgoing edge of a vertex. The edge enters vertex @a head at @a entryPoint.
#[derive(Debug, Default)]
pub struct ForwardEdge<W: Weight> {
    edge: Edge<W>,
    head: Index,
    entry_point: TurnOrder,
}

/// Model an incoming edge of a vertex. The edge exits vertex @a tail at @a exitPoint.
#[derive(Debug, Default)]
pub struct BackwardEdge<W: Weight> {
    edge: Edge<W>,
    tail: Index,
    exit_point: TurnOrder,
}

/// Models an entry or exit point in the graph.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SubVertex {
    original_id: Index,
    turn_order: TurnOrder,
    exit: bool,
}

impl Hash for SubVertex {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.hash_const().hash(state);
    }
}

impl SubVertex {
    pub const fn hash_const(&self) -> Index {
        (self.original_id << 8) | ((self.turn_order as usize) << 1) | self.exit as usize
    }
}

pub struct VertexIdPair {
    original_vertex: Index,
    id: Index,
}
