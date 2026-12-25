use std::collections::HashMap;

use crate::{Count, PV};

use super::*;

#[derive(Debug)]
pub struct Graph<W: EdgeWeight, T> {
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

// hand-written: the derive would require `W: Default, T: Default` for an empty graph
impl<W: EdgeWeight, T> Default for Graph<W, T> {
    fn default() -> Self {
        Self {
            vertices: Vec::new(),
            forward_edges: Vec::new(),
            backward_edges: Vec::new(),
            turn_types: Vec::new(),
            cell_numbers: Vec::new(),
            max_edges_in_cell: 0,
            forward_edge_cell_offset: Vec::new(),
            backward_edge_cell_offset: Vec::new(),
            overlay_vertices: HashMap::new(),
        }
    }
}

// `Vec` indexing goes through the (non-const) `Index` trait, so the const fns below
// index through `as_slice()` instead.
impl<W: EdgeWeight, T> Graph<W, T> {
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
        let order = forward_edge - vertices[u].first_out;
        debug_assert!(
            order <= TurnOrder::MAX as Index,
            "more than 256 edges at a vertex"
        );
        order as TurnOrder
    }

    /// Returns the index of the entry point of a backward edge (u, v) at vertex `v`.
    #[inline]
    pub const fn entry_order(&self, v: Index, backward_edge: Index) -> TurnOrder {
        debug_assert!(v < self.count_vertices());
        let vertices = self.vertices.as_slice();
        debug_assert!(
            vertices[v].first_in <= backward_edge && backward_edge < vertices[v + 1].first_in
        );
        let order = backward_edge - vertices[v].first_in;
        debug_assert!(
            order <= TurnOrder::MAX as Index,
            "more than 256 edges at a vertex"
        );
        order as TurnOrder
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

    /// Renumbers the vertices so that the vertices of each cell are consecutive, with the
    /// cells in the order of [`set_cell_numbers`](Self::set_cell_numbers), and records
    /// where each cell's edges start. Within a cell, vertices keep their order, and every
    /// vertex keeps its edges, turn table and cell. Returns the new id of every vertex,
    /// by old id.
    ///
    /// Needs the cell numbers, but must run before the overlay mapping is set.
    pub fn sort_vertices_by_cell_number(&mut self) -> Vec<Index> {
        debug_assert!(
            self.overlay_vertices.is_empty(),
            "the overlay mapping names vertices by their old ids"
        );
        let n = self.count_vertices();
        let mut cells: Vec<Vec<Index>> = vec![Vec::new(); self.cell_numbers.len()];
        for v in 0..n {
            cells[self.vertices[v].pv_ptr].push(v);
        }
        let mut new_id = vec![0; n];
        for (new, &old) in cells.iter().flatten().enumerate() {
            new_id[old] = new;
        }

        let mut old_forward: Vec<Option<ForwardEdge<W>>> = std::mem::take(&mut self.forward_edges)
            .into_iter()
            .map(Some)
            .collect();
        let mut old_backward: Vec<Option<BackwardEdge<W>>> =
            std::mem::take(&mut self.backward_edges)
                .into_iter()
                .map(Some)
                .collect();
        let sentinel = self.vertices[n];
        let mut vertices = Vec::with_capacity(n + 1);
        self.forward_edge_cell_offset = Vec::with_capacity(cells.len());
        self.backward_edge_cell_offset = Vec::with_capacity(cells.len());
        self.max_edges_in_cell = 0;
        for cell in &cells {
            let (first_forward, first_backward) =
                (self.forward_edges.len(), self.backward_edges.len());
            self.forward_edge_cell_offset.push(first_forward);
            self.backward_edge_cell_offset.push(first_backward);
            for &old in cell {
                let (out_edges, in_edges) = (
                    self.vertices[old].first_out..self.vertices[old + 1].first_out,
                    self.vertices[old].first_in..self.vertices[old + 1].first_in,
                );
                vertices.push(Vertex {
                    first_out: self.forward_edges.len(),
                    first_in: self.backward_edges.len(),
                    ..self.vertices[old]
                });
                for e in out_edges {
                    let mut edge = old_forward[e].take().unwrap();
                    edge.head = new_id[edge.head];
                    self.forward_edges.push(edge);
                }
                for e in in_edges {
                    let mut edge = old_backward[e].take().unwrap();
                    edge.tail = new_id[edge.tail];
                    self.backward_edges.push(edge);
                }
            }
            self.max_edges_in_cell = self
                .max_edges_in_cell
                .max(self.forward_edges.len() - first_forward)
                .max(self.backward_edges.len() - first_backward);
        }
        vertices.push(sentinel);
        self.vertices = vertices;
        new_id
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

    // ---------------------------------------------------------------------------------------
    // Iterators
    // ---------------------------------------------------------------------------------------

    /// Iterates over all cell numbers.
    #[inline]
    pub fn cell_numbers(&self) -> impl Iterator<Item = PV> + '_ {
        self.cell_numbers.iter().copied()
    }

    /// Iterates over the overlay vertex mapping as `(sub-vertex, overlay vertex)` pairs,
    /// in arbitrary order.
    #[inline]
    pub fn overlay_mappings(&self) -> impl Iterator<Item = (&SubVertex, Index)> + '_ {
        self.overlay_vertices
            .iter()
            .map(|(sub_vertex, &index)| (sub_vertex, index))
    }

    /// Iterates over all vertices (excluding the sentinel) as `(index, vertex)` pairs.
    #[inline]
    pub fn vertices(&self) -> impl Iterator<Item = (Index, &Vertex)> + '_ {
        self.vertices[..self.count_vertices()].iter().enumerate()
    }

    /// Iterates mutably over all vertices (excluding the sentinel) as `(index, vertex)` pairs.
    #[inline]
    pub fn vertices_mut(&mut self) -> impl Iterator<Item = (Index, &mut Vertex)> + '_ {
        let count = self.count_vertices();
        self.vertices[..count].iter_mut().enumerate()
    }

    /// Iterates over all forward (outgoing) edges as `(index, edge)` pairs.
    #[inline]
    pub fn forward_edges(&self) -> impl Iterator<Item = (Index, &ForwardEdge<W>)> + '_ {
        self.forward_edges.iter().enumerate()
    }

    /// Iterates over all backward (incoming) edges as `(index, edge)` pairs.
    #[inline]
    pub fn backward_edges(&self) -> impl Iterator<Item = (Index, &BackwardEdge<W>)> + '_ {
        self.backward_edges.iter().enumerate()
    }

    /// Iterates over all edges in the graph as `(tail, head, forward edge index)` triples.
    pub fn edges(&self) -> impl Iterator<Item = (Index, Index, Index)> + '_ {
        self.vertices
            .windows(2)
            .enumerate()
            .flat_map(move |(tail, pair)| {
                (pair[0].first_out..pair[1].first_out)
                    .map(move |e| (tail, self.forward_edges[e].head, e))
            })
    }

    /// Iterates over all outgoing edges of `u` when entering `u` at `entry_point`, as
    /// `(edge, exit point, turn type)` triples.
    pub fn out_edges_of(
        &self,
        u: Index,
        entry_point: TurnOrder,
    ) -> impl Iterator<Item = (&ForwardEdge<W>, TurnOrder, &T)> + '_ {
        debug_assert!(u < self.count_vertices());
        debug_assert!((entry_point as Index) < self.in_degree(u));
        let vertex = &self.vertices[u];
        let out_degree = self.out_degree(u);
        let edges = &self.forward_edges[vertex.first_out..vertex.first_out + out_degree];
        // the turn table row of `entry_point` holds the turn types to every exit point
        let row_start = vertex.turn_table_ptr + entry_point as Index * out_degree;
        let turn_types = &self.turn_types[row_start..row_start + out_degree];
        edges
            .iter()
            .zip(turn_types)
            .enumerate()
            .map(|(exit_point, (edge, turn_type))| (edge, exit_point as TurnOrder, turn_type))
    }

    /// Iterates over all incoming edges of `v` when leaving `v` at `exit_point`, as
    /// `(edge, entry point, turn type)` triples.
    pub fn in_edges_of(
        &self,
        v: Index,
        exit_point: TurnOrder,
    ) -> impl Iterator<Item = (&BackwardEdge<W>, TurnOrder, &T)> + '_ {
        debug_assert!(v < self.count_vertices());
        debug_assert!((exit_point as Index) < self.out_degree(v));
        let vertex = &self.vertices[v];
        let out_degree = self.out_degree(v);
        let edges = &self.backward_edges[vertex.first_in..vertex.first_in + self.in_degree(v)];
        // the turn table column of `exit_point` holds the turn types from every entry point
        edges.iter().enumerate().map(move |(entry_point, edge)| {
            let offset = vertex.turn_table_ptr + entry_point * out_degree + exit_point as Index;
            (edge, entry_point as TurnOrder, &self.turn_types[offset])
        })
    }
}

#[derive(Debug)]
pub struct GraphBuilder<W: EdgeWeight, T> {
    pub vertices: Vec<Vertex>,

    // edges
    pub forward_edges: Vec<ForwardEdge<W>>,
    pub backward_edges: Vec<BackwardEdge<W>>,

    // turn tables
    pub turn_types: Vec<T>,

    // PV
    pub cell_numbers: Vec<PV>,
    pub max_edges_in_cell: Index,
    pub forward_edge_cell_offset: Vec<Index>,
    pub backward_edge_cell_offset: Vec<Index>,
    pub overlay_vertices: HashMap<SubVertex, Index>,
}

// hand-written: the derive would require `W: Default, T: Default` for an empty builder
impl<W: EdgeWeight, T> Default for GraphBuilder<W, T> {
    fn default() -> Self {
        Graph::default().into()
    }
}

impl<W: EdgeWeight, T> GraphBuilder<W, T> {
    pub fn build(self) -> Graph<W, T> {
        Graph {
            vertices: self.vertices,
            forward_edges: self.forward_edges,
            backward_edges: self.backward_edges,
            turn_types: self.turn_types,
            cell_numbers: self.cell_numbers,
            max_edges_in_cell: self.max_edges_in_cell,
            forward_edge_cell_offset: self.forward_edge_cell_offset,
            backward_edge_cell_offset: self.backward_edge_cell_offset,
            overlay_vertices: self.overlay_vertices,
        }
    }
}

impl<W: EdgeWeight, T> From<Graph<W, T>> for GraphBuilder<W, T> {
    fn from(value: Graph<W, T>) -> Self {
        GraphBuilder {
            vertices: value.vertices,
            forward_edges: value.forward_edges,
            backward_edges: value.backward_edges,
            turn_types: value.turn_types,
            cell_numbers: value.cell_numbers,
            max_edges_in_cell: value.max_edges_in_cell,
            forward_edge_cell_offset: value.forward_edge_cell_offset,
            backward_edge_cell_offset: value.backward_edge_cell_offset,
            overlay_vertices: value.overlay_vertices,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Default)]
    struct Unit;

    impl EdgeWeight for Unit {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    /// The turn type at `vertex` from `entry` to `exit` is `(vertex, entry, exit)`, so a
    /// lookup in the wrong table, row or column returns a visibly wrong value.
    type Turn = (Index, TurnOrder, TurnOrder);
    type TestGraph = Graph<Unit, Turn>;

    const N: usize = 5;

    /// Vertices 0 and 2 have in-degree 2 and out-degree 3, vertex 1 has in-degree 3 and
    /// out-degree 2, 3 has a self-loop, 0 -> 1 is a parallel edge and 4 is isolated.
    /// The list is deliberately not sorted by tail or head.
    const EDGES: [(Index, Index); 9] = [
        (2, 0),
        (0, 2),
        (1, 2),
        (0, 1),
        (2, 1),
        (3, 3),
        (1, 0),
        (2, 3),
        (0, 1),
    ];

    /// The cell of each vertex: vertices share cells and the cell differs from the index.
    const CELLS: [Index; N] = [1, 0, 1, 2, 0];
    const CELL_NUMBERS: [PV; 3] = [100, 101, 102];
    const FORWARD_CELL_OFFSETS: [Index; 3] = [10, 11, 12];
    const BACKWARD_CELL_OFFSETS: [Index; 3] = [20, 21, 22];

    /// Builds the adjacency arrays for `n` vertices from an edge list. Within a vertex,
    /// edges keep their list order, so exit and entry points are list positions.
    fn from_edges(n: usize, edges: &[(Index, Index)], cells: &[Index]) -> TestGraph {
        let mut out_degree = vec![0; n];
        let mut in_degree = vec![0; n];
        let mut exit_point = Vec::new();
        let mut entry_point = Vec::new();
        for &(tail, head) in edges {
            exit_point.push(out_degree[tail]);
            entry_point.push(in_degree[head]);
            out_degree[tail] += 1;
            in_degree[head] += 1;
        }

        let prefix_sums = |values: &[Index]| {
            let mut sums = vec![0];
            for value in values {
                sums.push(sums.last().unwrap() + value);
            }
            sums
        };
        let first_out = prefix_sums(&out_degree);
        let first_in = prefix_sums(&in_degree);
        let table_sizes: Vec<_> = (0..n).map(|v| in_degree[v] * out_degree[v]).collect();
        let turn_table_ptr = prefix_sums(&table_sizes);

        let vertices = (0..=n)
            .map(|v| Vertex {
                first_out: first_out[v],
                first_in: first_in[v],
                turn_table_ptr: turn_table_ptr[v],
                pv_ptr: cells.get(v).copied().unwrap_or_default(),
                ..Default::default()
            })
            .collect();

        let mut forward_edges: Vec<ForwardEdge<Unit>> =
            edges.iter().map(|_| Default::default()).collect();
        let mut backward_edges: Vec<BackwardEdge<Unit>> =
            edges.iter().map(|_| Default::default()).collect();
        for (i, &(tail, head)) in edges.iter().enumerate() {
            forward_edges[first_out[tail] + exit_point[i]] = ForwardEdge {
                head,
                entry_point: entry_point[i] as TurnOrder,
                ..Default::default()
            };
            backward_edges[first_in[head] + entry_point[i]] = BackwardEdge {
                tail,
                exit_point: exit_point[i] as TurnOrder,
                ..Default::default()
            };
        }

        let mut turn_types = Vec::new();
        for v in 0..n {
            for entry in 0..in_degree[v] {
                for exit in 0..out_degree[v] {
                    turn_types.push((v, entry as TurnOrder, exit as TurnOrder));
                }
            }
        }

        let builder = GraphBuilder {
            vertices,
            forward_edges,
            backward_edges,
            turn_types,
            ..Default::default()
        };
        builder.build()
    }

    fn fixture() -> TestGraph {
        let builder = GraphBuilder {
            cell_numbers: CELL_NUMBERS.to_vec(),
            forward_edge_cell_offset: FORWARD_CELL_OFFSETS.to_vec(),
            backward_edge_cell_offset: BACKWARD_CELL_OFFSETS.to_vec(),
            ..GraphBuilder::from(from_edges(N, &EDGES, &CELLS))
        };
        builder.build()
    }

    #[test]
    fn graph_without_vertices_is_empty() {
        // without any vertex, and with only the sentinel
        for graph in [TestGraph::default(), from_edges(0, &[], &[])] {
            assert_eq!(graph.count_vertices(), 0);
            assert_eq!(graph.count_edges(), 0);
            assert_eq!(graph.vertices().count(), 0);
            assert_eq!(graph.edges().count(), 0);
        }
    }

    #[test]
    #[should_panic]
    fn sentinel_is_not_a_vertex() {
        let _ = fixture().out_degree(N);
    }

    #[test]
    fn vertices_exclude_the_sentinel() {
        let graph = fixture();
        let vertices: Vec<_> = graph.vertices().map(|(v, _)| v).collect();
        assert_eq!(vertices, (0..N).collect::<Vec<_>>());
    }

    #[test]
    fn degrees_count_incident_edges() {
        let graph = fixture();
        for v in 0..N {
            let out_degree = EDGES.iter().filter(|&&(tail, _)| tail == v).count();
            let in_degree = EDGES.iter().filter(|&&(_, head)| head == v).count();
            assert_eq!(graph.out_degree(v), out_degree, "out-degree of {v}");
            assert_eq!(graph.in_degree(v), in_degree, "in-degree of {v}");
        }
    }

    #[test]
    fn edges_are_the_listed_edges() {
        let graph = fixture();
        let mut actual: Vec<_> = graph.edges().map(|(tail, head, _)| (tail, head)).collect();
        let mut expected = EDGES.to_vec();
        actual.sort();
        expected.sort();
        assert_eq!(actual, expected);
    }

    #[test]
    fn forward_edges_lead_back_to_their_tail() {
        let graph = fixture();
        for (tail, _, e) in graph.edges() {
            assert_eq!(
                graph.tail_of_forward_edge(e),
                tail,
                "tail of forward edge {e}"
            );
        }
    }

    #[test]
    fn backward_edges_lead_back_to_their_head() {
        let graph = fixture();
        for v in 0..N {
            let first = graph.entry_offset(v);
            for b in first..first + graph.in_degree(v) {
                assert_eq!(
                    graph.head_of_backward_edge(b),
                    v,
                    "head of backward edge {b}"
                );
            }
        }
    }

    #[test]
    fn edge_lookup_finds_exactly_the_listed_edges() {
        let graph = fixture();
        for v in 0..N {
            let in_edges = graph.entry_offset(v)..graph.entry_offset(v) + graph.in_degree(v);
            let mut found = Vec::new();
            for u in 0..N {
                let listed = EDGES.contains(&(u, v));
                assert_eq!(graph.has_edge(u, v), listed, "has_edge({u}, {v})");
                match graph.find_backward_edge(u, v) {
                    Some(b) => {
                        assert!(listed, "found unlisted edge ({u}, {v})");
                        assert!(
                            in_edges.contains(&b),
                            "edge ({u}, {v}) is not incoming to {v}"
                        );
                        found.push(b);
                    }
                    None => assert!(!listed, "missed edge ({u}, {v})"),
                }
            }
            // different tails must not resolve to the same backward edge
            let count = found.len();
            found.sort();
            found.dedup();
            assert_eq!(found.len(), count, "tails of {v} share a backward edge");
        }
    }

    #[test]
    fn turn_type_is_looked_up_by_entry_and_exit_point() {
        let graph = fixture();
        for v in 0..N {
            for entry in 0..graph.in_degree(v) as TurnOrder {
                for exit in 0..graph.out_degree(v) as TurnOrder {
                    assert_eq!(*graph.turn_type(v, entry, exit), (v, entry, exit));
                }
            }
        }
    }

    #[test]
    fn out_edges_of_pair_each_exit_with_its_edge_and_turn() {
        let graph = fixture();
        for v in 0..N {
            for entry in 0..graph.in_degree(v) as TurnOrder {
                let mut exits = Vec::new();
                for (edge, exit, &turn) in graph.out_edges_of(v, entry) {
                    let expected_edge = graph.forward_edge(graph.exit_offset(v) + exit as Index);
                    assert!(
                        std::ptr::eq(edge, expected_edge),
                        "edge at exit {exit} of {v}"
                    );
                    assert_eq!(turn, (v, entry, exit));
                    exits.push(exit);
                }
                let expected: Vec<_> = (0..graph.out_degree(v) as TurnOrder).collect();
                assert_eq!(exits, expected, "exits of {v} entered at {entry}");
            }
        }
    }

    #[test]
    fn in_edges_of_pair_each_entry_with_its_edge_and_turn() {
        let graph = fixture();
        for v in 0..N {
            for exit in 0..graph.out_degree(v) as TurnOrder {
                let mut entries = Vec::new();
                for (edge, entry, &turn) in graph.in_edges_of(v, exit) {
                    let expected_edge = graph.backward_edge(graph.entry_offset(v) + entry as Index);
                    assert!(
                        std::ptr::eq(edge, expected_edge),
                        "edge at entry {entry} of {v}"
                    );
                    assert_eq!(turn, (v, entry, exit));
                    entries.push(entry);
                }
                let expected: Vec<_> = (0..graph.in_degree(v) as TurnOrder).collect();
                assert_eq!(entries, expected, "entries of {v} left at {exit}");
            }
        }
    }

    #[test]
    fn cell_data_is_looked_up_through_the_vertex_cell() {
        let graph = fixture();
        for (v, &cell) in CELLS.iter().enumerate() {
            assert_eq!(
                graph.cell_number(v),
                CELL_NUMBERS[cell],
                "cell number of {v}"
            );
            assert_eq!(
                graph.forward_edge_cell_offset(v),
                FORWARD_CELL_OFFSETS[cell]
            );
            assert_eq!(
                graph.backward_edge_cell_offset(v),
                BACKWARD_CELL_OFFSETS[cell]
            );
        }
    }

    #[test]
    fn overlay_vertex_is_found_only_for_its_exact_sub_vertex() {
        let mut graph = fixture();
        let sub_vertex = SubVertex {
            original_id: 2,
            turn_order: 1,
            exit: true,
        };
        graph.set_overlay_mapping(HashMap::from([(sub_vertex, 7)]));
        assert_eq!(graph.overlay_vertex(2, 1, true), Some(7));
        assert_eq!(graph.overlay_vertex(2, 1, false), None);
        assert_eq!(graph.overlay_vertex(2, 0, true), None);
        assert_eq!(graph.overlay_vertex(0, 1, true), None);
    }

    #[test]
    fn sorting_by_cell_keeps_every_edge_turn_and_cell() {
        let mut graph = fixture();
        let new_id = graph.sort_vertices_by_cell_number();

        // cell 0 holds vertices 1 and 4, cell 1 holds 0 and 2, cell 2 holds 3
        assert_eq!(new_id, [2, 0, 3, 4, 1]);
        let mut expected: Vec<_> = EDGES.iter().map(|&(u, v)| (new_id[u], new_id[v])).collect();
        let mut edges: Vec<_> = graph.edges().map(|(u, v, _)| (u, v)).collect();
        expected.sort();
        edges.sort();
        assert_eq!(edges, expected);
        for (u, v, e) in graph.edges() {
            assert_eq!(
                graph.tail_of_forward_edge(e),
                u,
                "entry point of {u} -> {v}"
            );
        }
        for old in 0..N {
            let v = new_id[old];
            assert_eq!(graph.cell_number(v), CELL_NUMBERS[CELLS[old]]);
            for entry in 0..graph.in_degree(v) as TurnOrder {
                for exit in 0..graph.out_degree(v) as TurnOrder {
                    assert_eq!(*graph.turn_type(v, entry, exit), (old, entry, exit));
                }
            }
        }
    }

    #[test]
    fn sorting_by_cell_records_where_each_cell_starts() {
        let mut graph = fixture();
        graph.sort_vertices_by_cell_number();

        // out-degrees 3, 2, 3, 1, 0 and in-degrees 2, 3, 2, 2, 0 of vertices 0..5
        assert_eq!(graph.forward_edge_cell_offsets(), [0, 2, 8]);
        assert_eq!(graph.backward_edge_cell_offsets(), [0, 3, 7]);
        assert_eq!(graph.max_edges_in_cell(), 6, "cell 1 has 6 outgoing edges");
    }
}
