use std::{
    collections::HashMap,
    ops::{Deref, DerefMut},
};

use crate::{Count, Index, PV, TurnOrder, datastructures::*};

#[derive(Debug, Default)]
pub struct Graph<W: Weight, T> {
    vertices: Vec<Vertex>,

    // edges
    forward_edges: Vec<ForwardEdge<W>>,
    backward_edges: Vec<BackwardEdge<W>>,

    // turn tables
    turn_types: Vec<T>,

    // PV
    cell_numbers: Vec<PV>,
    max_edges_in_cell: Index,
    forward_edge_cell_offset: Vec<Index>,
    backward_edge_cell_offset: Vec<Index>,
    overlay_vertices: HashMap<SubVertex, Index>,
}

impl<W: Weight + Default, T: Default> Graph<W, T> {
    pub fn builder() -> GraphBuilder<W, T> {
        GraphBuilder::new()
    }
}

// `Vec` indexing goes through the (non-const) `Index` trait, so the const fns below
// index through `as_slice()` instead.
impl<W: Weight, T> Graph<W, T> {
    #[inline]
    pub const fn count_vertices(&self) -> Count {
        // the last vertex is a sentinel
        self.vertices.len().saturating_sub(1)
    }

    #[inline]
    pub const fn count_edges(&self) -> Count {
        self.forward_edges.len()
    }

    #[inline]
    pub const fn out_degree(&self, u: Index) -> Count {
        debug_assert!(u < self.count_vertices());
        let vertices = self.vertices.as_slice();
        vertices[u + 1].first_out - vertices[u].first_out
    }

    #[inline]
    pub const fn in_degree(&self, u: Index) -> Count {
        debug_assert!(u < self.count_vertices());
        let vertices = self.vertices.as_slice();
        vertices[u + 1].first_in - vertices[u].first_in
    }

    #[inline]
    pub const fn exit_offset(&self, u: Index) -> Index {
        debug_assert!(u < self.count_vertices());
        self.vertices.as_slice()[u].first_out
    }

    #[inline]
    pub const fn entry_offset(&self, u: Index) -> Index {
        debug_assert!(u < self.count_vertices());
        self.vertices.as_slice()[u].first_in
    }

    #[inline]
    pub const fn head_of_backward_edge(&self, e: Index) -> Index {
        debug_assert!(e < self.count_edges());
        let backward_edge = self.backward_edge(e);
        let tail = &self.vertices.as_slice()[backward_edge.tail];
        self.forward_edge(tail.first_out + backward_edge.exit_point as Index)
            .head
    }

    #[inline]
    pub const fn tail_of_forward_edge(&self, e: Index) -> Index {
        debug_assert!(e < self.count_edges());
        let forward_edge = self.forward_edge(e);
        let head = &self.vertices.as_slice()[forward_edge.head];
        self.backward_edge(head.first_in + forward_edge.entry_point as Index)
            .tail
    }

    /// Returns the index of the exit point of a forward edge (u, v) at vertex `u`.
    #[inline]
    pub const fn exit_order(&self, u: Index, forward_edge: Index) -> TurnOrder {
        debug_assert!(u < self.count_vertices());
        let vertices = self.vertices.as_slice();
        debug_assert!(
            vertices[u].first_out <= forward_edge && forward_edge < vertices[u + 1].first_out
        );
        (forward_edge - vertices[u].first_out) as TurnOrder
    }

    /// Returns the index of the entry point of a backward edge (u, v) at vertex `v`.
    #[inline]
    pub const fn entry_order(&self, v: Index, backward_edge: Index) -> TurnOrder {
        debug_assert!(v < self.count_vertices());
        let vertices = self.vertices.as_slice();
        debug_assert!(
            vertices[v].first_in <= backward_edge && backward_edge < vertices[v + 1].first_in
        );
        (backward_edge - vertices[v].first_in) as TurnOrder
    }

    /// Returns the turn type for turning at `u` from `entry_point` to `exit_point`.
    #[inline]
    pub const fn turn_type(&self, u: Index, entry_point: TurnOrder, exit_point: TurnOrder) -> &T {
        debug_assert!(u < self.count_vertices());
        let out_degree = self.out_degree(u);
        let (entry_point, exit_point) = (entry_point as Index, exit_point as Index);
        debug_assert!(entry_point < self.in_degree(u));
        debug_assert!(exit_point < out_degree);
        let offset =
            self.vertices.as_slice()[u].turn_table_ptr + entry_point * out_degree + exit_point;
        &self.turn_types.as_slice()[offset]
    }

    #[inline]
    pub const fn turn_tables(&self) -> &[T] {
        self.turn_types.as_slice()
    }

    pub fn set_cell_numbers(&mut self, cell_numbers: Vec<PV>) {
        self.cell_numbers = cell_numbers;
    }

    pub fn set_overlay_mapping(&mut self, overlay_vertices: HashMap<SubVertex, Index>) {
        self.overlay_vertices = overlay_vertices;
    }

    /// Returns the overlay vertex of the entry (`exit == false`) or exit (`exit == true`)
    /// point `turn_order` of `u`, or `None` if it has none.
    #[inline]
    pub fn overlay_vertex(&self, u: Index, turn_order: TurnOrder, exit: bool) -> Option<Index> {
        debug_assert!(u < self.count_vertices());
        let key = SubVertex {
            original_id: u,
            turn_order,
            exit,
        };
        self.overlay_vertices.get(&key).copied()
    }

    #[inline]
    pub const fn cell_number(&self, u: Index) -> PV {
        debug_assert!(u < self.count_vertices());
        let pv_ptr = self.vertices.as_slice()[u].pv_ptr;
        debug_assert!(pv_ptr < self.cell_numbers.len());
        self.cell_numbers.as_slice()[pv_ptr]
    }

    #[inline]
    pub const fn forward_edge(&self, e: Index) -> &ForwardEdge<W> {
        debug_assert!(e < self.forward_edges.len());
        &self.forward_edges.as_slice()[e]
    }

    #[inline]
    pub const fn backward_edge(&self, e: Index) -> &BackwardEdge<W> {
        debug_assert!(e < self.backward_edges.len());
        &self.backward_edges.as_slice()[e]
    }

    /// Finds the index of the backward edge that corresponds to the edge (u, v).
    /// Traverses all incoming edges of `v`, so this might be slow.
    pub fn find_backward_edge(&self, u: Index, v: Index) -> Option<Index> {
        debug_assert!(u < self.count_vertices());
        debug_assert!(v < self.count_vertices());
        let first = self.vertices[v].first_in;
        let last = self.vertices[v + 1].first_in;
        (first..last).find(|&e| self.backward_edges[e].tail == u)
    }

    /// Returns whether there is an edge (u, v). Traverses all outgoing edges of `u`.
    pub fn has_edge(&self, u: Index, v: Index) -> bool {
        debug_assert!(u < self.count_vertices());
        debug_assert!(v < self.count_vertices());
        let first = self.vertices[u].first_out;
        let last = self.vertices[u + 1].first_out;
        self.forward_edges[first..last]
            .iter()
            .any(|edge| edge.head == v)
    }

    #[inline]
    pub const fn count_cell_numbers(&self) -> Count {
        self.cell_numbers.len()
    }

    #[inline]
    pub fn count_overlay_vertex_mappings(&self) -> Count {
        self.overlay_vertices.len()
    }

    #[inline]
    pub const fn coordinate(&self, v: Index) -> Coordinate {
        debug_assert!(v < self.count_vertices());
        self.vertices.as_slice()[v].coord
    }

    #[inline]
    pub const fn max_edges_in_cell(&self) -> Index {
        self.max_edges_in_cell
    }

    #[inline]
    pub const fn forward_edge_cell_offset(&self, v: Index) -> Index {
        debug_assert!(v < self.count_vertices());
        self.forward_edge_cell_offset.as_slice()[self.vertices.as_slice()[v].pv_ptr]
    }

    #[inline]
    pub const fn backward_edge_cell_offset(&self, v: Index) -> Index {
        debug_assert!(v < self.count_vertices());
        self.backward_edge_cell_offset.as_slice()[self.vertices.as_slice()[v].pv_ptr]
    }

    #[inline]
    pub const fn forward_edge_cell_offsets(&self) -> &[Index] {
        self.forward_edge_cell_offset.as_slice()
    }

    #[inline]
    pub const fn backward_edge_cell_offsets(&self) -> &[Index] {
        self.backward_edge_cell_offset.as_slice()
    }
}

#[derive(Debug, Default)]
pub struct GraphBuilder<W: Weight, T> {
    data: Graph<W, T>,
}

impl<W: Weight, T> Deref for GraphBuilder<W, T> {
    type Target = Graph<W, T>;

    fn deref(&self) -> &Self::Target {
        &self.data
    }
}

impl<W: Weight, T> DerefMut for GraphBuilder<W, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.data
    }
}

impl<W: Weight + Default, T: Default> GraphBuilder<W, T> {
    pub fn new() -> Self {
        Default::default()
    }

    // vertices
    pub fn vertices(&mut self, vertices: Vec<Vertex>) -> &mut Self {
        self.vertices = vertices;
        self
    }

    // edges
    pub fn forward_edges(&mut self, edges: Vec<ForwardEdge<W>>) -> &mut Self {
        self.forward_edges = edges;
        self
    }

    pub fn backward_edges(&mut self, edges: Vec<BackwardEdge<W>>) -> &mut Self {
        self.backward_edges = edges;
        self
    }

    // turn tables
    pub fn turn_types(&mut self, turn_types: Vec<T>) -> &mut Self {
        self.turn_types = turn_types;
        self
    }

    // PV
    pub fn cell_numbers(&mut self, cell_numbers: Vec<PV>) -> &mut Self {
        self.cell_numbers = cell_numbers;
        self
    }

    pub fn max_edges_in_cell(&mut self, max_edges_in_cell: Index) -> &mut Self {
        self.max_edges_in_cell = max_edges_in_cell;
        self
    }

    pub fn forward_edge_cell_offset(&mut self, offsets: Vec<Index>) -> &mut Self {
        self.forward_edge_cell_offset = offsets;
        self
    }

    pub fn backward_edge_cell_offset(&mut self, offsets: Vec<Index>) -> &mut Self {
        self.backward_edge_cell_offset = offsets;
        self
    }

    pub fn overlay_vertices(&mut self, overlay_vertices: HashMap<SubVertex, Index>) -> &mut Self {
        self.overlay_vertices = overlay_vertices;
        self
    }

    pub fn build(self) -> Graph<W, T> {
        self.data
    }
}
