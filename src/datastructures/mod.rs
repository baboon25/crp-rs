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

use crate::metrics::TurnCost;
use crate::{Index, MAX_WEIGHT, TurnOrder, Weight};
pub trait EdgeType {}

pub trait EdgeWeight {
    fn calculate_weight(&self) -> f32;
}

/// No weight beyond the edge's [`EdgeAttributes`], as for graphs parsed from OSM.
impl EdgeWeight for () {
    fn calculate_weight(&self) -> f32 {
        0.0
    }
}

/// The OSM `highway` class of a road. Roads of any other class are not parsed.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StreetType {
    Motorway,
    Trunk,
    Primary,
    Secondary,
    Tertiary,
    Unclassified,
    Residential,
    Service,
    MotorwayLink,
    TrunkLink,
    PrimaryLink,
    SecondaryLink,
    TertiaryLink,
    LivingStreet,
    Road,
    #[default]
    Invalid,
}

/// What a turn from an entry point to an exit point of a vertex is.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TurnType {
    LeftTurn,
    RightTurn,
    StraightOn,
    UTurn,
    NoEntry,
    #[default]
    None,
}

/// U-turns and turns into no-entry roads are forbidden; every other turn is free.
impl TurnCost for TurnType {
    fn turn_costs(&self) -> Weight {
        match self {
            Self::UTurn | Self::NoEntry => MAX_WEIGHT,
            _ => 0,
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Coordinate {
    lat: f32,
    lon: f32,
}

impl Coordinate {
    pub(crate) const fn new(lat: f32, lon: f32) -> Self {
        Self { lat, lon }
    }

    pub const fn lat(&self) -> f32 {
        self.lat
    }

    pub const fn lon(&self) -> f32 {
        self.lon
    }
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
    pub(crate) coord: Coordinate,
}

#[derive(Debug, Default, Clone)]
pub struct EdgeAttributes<W: EdgeWeight> {
    /// In meters.
    pub length: u32,
    pub weight: W,
    pub(crate) max_height: f32,
    /// The speed limit in km/h, or 0 if unknown.
    pub speed: u8,
    pub street_type: StreetType,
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
