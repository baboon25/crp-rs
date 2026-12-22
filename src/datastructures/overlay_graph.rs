use std::collections::HashMap;

use crate::{Count, PV};

use super::*;

/// An overlay vertex. `neighbor_overlay_vertex` is the neighboring overlay vertex
/// incident to `original_edge`, which is the index of a [`ForwardEdge`] for an exit
/// vertex and the index of a [`BackwardEdge`] for an entry vertex.
/// `entry_exit_point[l - 1]` is the vertex's entry or exit point index in its cell on
/// every level `l` on which it is an overlay vertex.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct OverlayVertex {
    pub original_vertex: Index,
    pub neighbor_overlay_vertex: Index,
    pub cell_number: PV,
    pub original_edge: Index,
    pub entry_exit_point: Vec<Index>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Cell {
    /// p_C
    pub num_entry_points: Index,
    /// q_C
    pub num_exit_points: Index,
    /// f_C
    pub cell_offset: Index,
    /// f_C~, maps the entry and exit points of the cell to overlay vertices.
    pub overlay_id_offset: Index,
}

/// The overlay graph of a [`Graph`] for a [`MultiLevelPartition`]. Levels are counted
/// from 1; level 0 is the graph itself. The overlay vertices on level `l` are
/// `0..count_vertices_in_level(l)`, so the vertices of higher levels come first.
#[derive(Debug, Clone, Default)]
pub struct OverlayGraph {
    overlay_vertices: Vec<OverlayVertex>,
    vertex_count_in_level: Vec<Count>,
    cell_mapping: Vec<HashMap<PV, Cell>>,
    overlay_id_mapping: Vec<Index>,
    level_info: LevelInfo,
    weight_vector_size: Count,
}

impl OverlayGraph {
    pub fn from_parts(
        overlay_vertices: Vec<OverlayVertex>,
        vertex_count_in_level: Vec<Count>,
        cell_mapping: Vec<HashMap<PV, Cell>>,
        overlay_id_mapping: Vec<Index>,
        level_info: LevelInfo,
        weight_vector_size: Count,
    ) -> Self {
        Self {
            overlay_vertices,
            vertex_count_in_level,
            cell_mapping,
            overlay_id_mapping,
            level_info,
            weight_vector_size,
        }
    }

    /// Builds the overlay graph of `graph`, whose cell numbers must already be set,
    /// and stores the mapping from sub-vertices to overlay vertices in `graph`.
    pub fn new<W: EdgeWeight + Default, T: Default>(
        graph: &mut Graph<W, T>,
        mlp: &MultiLevelPartition,
    ) -> Self {
        let mut overlay_graph = Self {
            level_info: LevelInfo::new(mlp.pv_offsets().to_vec()),
            ..Default::default()
        };
        overlay_graph.build(graph, mlp.level_count());
        overlay_graph
    }

    fn build<W: EdgeWeight + Default, T: Default>(
        &mut self,
        graph: &mut Graph<W, T>,
        number_of_levels: Count,
    ) {
        let exit_flags = self.build_overlay_vertices(graph, number_of_levels);
        self.build_cells(number_of_levels, &exit_flags);
    }

    /// Builds the overlay vertices, but not their `entry_exit_point`s, which are still
    /// unknown. Reserves room for them, though. Returns for every overlay vertex whether
    /// it is an exit vertex.
    fn build_overlay_vertices<W: EdgeWeight + Default, T: Default>(
        &mut self,
        graph: &mut Graph<W, T>,
        number_of_levels: Count,
    ) -> Vec<bool> {
        // the overlay vertices of every edge, by the highest level on which it is a
        // boundary edge
        let mut overlay_vertices_by_level: Vec<Vec<OverlayVertex>> =
            vec![Vec::new(); number_of_levels];
        for (start, target, forward_edge) in graph.edges() {
            let start_pv = graph.cell_number(start);
            let target_pv = graph.cell_number(target);
            let overlay_level = self.level_info.highest_differing_level(start_pv, target_pv);
            if overlay_level > 0 {
                let vertices = &mut overlay_vertices_by_level[overlay_level - 1];
                let start_vertex = OverlayVertex {
                    original_vertex: start,
                    neighbor_overlay_vertex: vertices.len() + 1,
                    cell_number: start_pv,
                    original_edge: forward_edge,
                    entry_exit_point: vec![0; overlay_level],
                };
                vertices.push(start_vertex);

                let target_vertex = OverlayVertex {
                    original_vertex: target,
                    neighbor_overlay_vertex: vertices.len() - 1,
                    cell_number: target_pv,
                    original_edge: graph
                        .find_backward_edge(start, target)
                        .expect("every forward edge has a backward edge"),
                    entry_exit_point: vec![0; overlay_level],
                };
                vertices.push(target_vertex);
            }
        }

        // the number of overlay vertices on each level: those of that level and above
        self.vertex_count_in_level = overlay_vertices_by_level.iter().map(Vec::len).collect();
        for l in (0..number_of_levels.saturating_sub(1)).rev() {
            self.vertex_count_in_level[l] += self.vertex_count_in_level[l + 1];
        }
        let overlay_vertex_count = self.vertex_count_in_level.first().copied().unwrap_or(0);

        // Sorts the overlay vertices of each level by their cell numbers, sets the
        // neighboring overlay vertex to its new position and builds the map from
        // sub-vertices of the graph to overlay vertices.
        let mut original_to_overlay_vertex_map = HashMap::with_capacity(overlay_vertex_count);
        let mut exit_flags = vec![false; overlay_vertex_count];
        for (j, vertices) in overlay_vertices_by_level.iter_mut().enumerate() {
            let vertex_offset = self.vertex_count_in_level[j] - vertices.len();
            let mut new_to_old_position: Vec<Index> = (0..vertices.len()).collect();
            new_to_old_position.sort_by_key(|&i| vertices[i].cell_number);
            let mut old_to_new_position = vec![0; new_to_old_position.len()];
            for (new, &old) in new_to_old_position.iter().enumerate() {
                old_to_new_position[old] = new;
            }

            let mut sorted_vertices = Vec::with_capacity(vertices.len());
            for (i, &old) in new_to_old_position.iter().enumerate() {
                let mut vertex = std::mem::take(&mut vertices[old]);
                vertex.neighbor_overlay_vertex =
                    old_to_new_position[vertex.neighbor_overlay_vertex] + vertex_offset;

                let is_exit_point = old % 2 == 0;
                exit_flags[i + vertex_offset] = is_exit_point;
                let turn_order = if is_exit_point {
                    graph.exit_order(vertex.original_vertex, vertex.original_edge)
                } else {
                    graph.entry_order(vertex.original_vertex, vertex.original_edge)
                };
                let sub_vertex = SubVertex {
                    original_id: vertex.original_vertex,
                    turn_order,
                    exit: is_exit_point,
                };
                original_to_overlay_vertex_map.insert(sub_vertex, i + vertex_offset);
                sorted_vertices.push(vertex);
            }
            *vertices = sorted_vertices;
        }

        // merges the overlay vertices into one list, starting with the highest level
        self.overlay_vertices = overlay_vertices_by_level
            .into_iter()
            .rev()
            .flatten()
            .collect();
        debug_assert_eq!(self.overlay_vertices.len(), overlay_vertex_count);
        debug_assert_eq!(original_to_overlay_vertex_map.len(), overlay_vertex_count);
        graph.set_overlay_mapping(original_to_overlay_vertex_map);
        exit_flags
    }

    /// Builds the cells and sets the `entry_exit_point`s of all overlay vertices.
    fn build_cells(&mut self, number_of_levels: Count, exit_flags: &[bool]) {
        self.cell_mapping = vec![HashMap::new(); number_of_levels];
        let mut cell_offset = 0;
        let mut overlay_id_offset = 0;
        // `l` is the index of level `l + 1`
        for l in (0..number_of_levels).rev() {
            for v in 0..self.vertex_count_in_level[l] {
                let vertex = &mut self.overlay_vertices[v];
                let cell_number_in_level =
                    self.level_info.truncate_to_level(vertex.cell_number, l + 1);
                let cell = self.cell_mapping[l]
                    .entry(cell_number_in_level)
                    .or_default();
                let points = if exit_flags[v] {
                    &mut cell.num_exit_points
                } else {
                    &mut cell.num_entry_points
                };
                vertex.entry_exit_point[l] = *points;
                *points += 1;
            }

            // offsets, in cell number order so they do not depend on hashing
            let mut cell_numbers: Vec<PV> = self.cell_mapping[l].keys().copied().collect();
            cell_numbers.sort_unstable();
            for cell_number in cell_numbers {
                let cell = self.cell_mapping[l].get_mut(&cell_number).unwrap();
                cell.overlay_id_offset = overlay_id_offset;
                cell.cell_offset = cell_offset;
                overlay_id_offset += cell.num_entry_points + cell.num_exit_points;
                cell_offset += cell.num_entry_points * cell.num_exit_points;
            }
        }

        self.overlay_id_mapping = vec![0; overlay_id_offset];
        for l in (0..number_of_levels).rev() {
            for v in 0..self.vertex_count_in_level[l] {
                let vertex = &self.overlay_vertices[v];
                let cell_number_in_level =
                    self.level_info.truncate_to_level(vertex.cell_number, l + 1);
                let cell = &self.cell_mapping[l][&cell_number_in_level];
                let mut mapping_index = cell.overlay_id_offset + vertex.entry_exit_point[l];
                if exit_flags[v] {
                    mapping_index += cell.num_entry_points;
                }
                self.overlay_id_mapping[mapping_index] = v;
            }
        }

        self.weight_vector_size = cell_offset;
    }

    #[inline]
    pub fn vertex(&self, u: Index) -> &OverlayVertex {
        debug_assert!(u < self.overlay_vertices.len());
        &self.overlay_vertices[u]
    }

    /// The cell on level `l` that contains the vertices with `cell_number`.
    pub fn cell(&self, cell_number: PV, l: Index) -> &Cell {
        debug_assert!(0 < l && l <= self.level_info.level_count());
        let truncated_cell_number = self.level_info.truncate_to_level(cell_number, l);
        let mapping_for_level = &self.cell_mapping[l - 1];
        debug_assert!(mapping_for_level.contains_key(&truncated_cell_number));
        &mapping_for_level[&truncated_cell_number]
    }

    /// Iterates over all overlay vertices.
    #[inline]
    pub fn vertices(&self) -> impl Iterator<Item = &OverlayVertex> + '_ {
        self.overlay_vertices.iter()
    }

    /// Iterates over all outgoing neighbors of the entry vertex `u` on level `l`, as
    /// `(exit vertex, index into the weight vector)` pairs.
    pub fn out_neighbors_of(
        &self,
        u: Index,
        l: Index,
    ) -> impl Iterator<Item = (Index, Index)> + '_ {
        let vertex = self.vertex(u);
        debug_assert!(0 < l && l <= vertex.entry_exit_point.len());
        let entry_point = vertex.entry_exit_point[l - 1];
        let cell = self.cell(vertex.cell_number, l);
        let weight_offset = cell.cell_offset + entry_point * cell.num_exit_points;
        let overlay_id_offset = cell.overlay_id_offset + cell.num_entry_points;
        (0..cell.num_exit_points).map(move |i| {
            (
                self.overlay_id_mapping[overlay_id_offset + i],
                weight_offset + i,
            )
        })
    }

    /// Iterates over all incoming neighbors of the exit vertex `v` on level `l`, as
    /// `(entry vertex, index into the weight vector)` pairs.
    pub fn in_neighbors_of(&self, v: Index, l: Index) -> impl Iterator<Item = (Index, Index)> + '_ {
        let vertex = self.vertex(v);
        debug_assert!(0 < l && l <= vertex.entry_exit_point.len());
        let exit_point = vertex.entry_exit_point[l - 1];
        let cell = *self.cell(vertex.cell_number, l);
        let weight_offset = cell.cell_offset + exit_point;
        (0..cell.num_entry_points).map(move |i| {
            (
                self.overlay_id_mapping[cell.overlay_id_offset + i],
                weight_offset + cell.num_exit_points * i,
            )
        })
    }

    /// Iterates over all cells on level `l`, as `(cell, truncated cell number)` pairs.
    pub fn cells(&self, l: Index) -> impl Iterator<Item = (&Cell, PV)> + '_ {
        debug_assert!(0 < l && l <= self.level_info.level_count());
        self.cell_mapping[l - 1]
            .iter()
            .map(|(&cell_number, cell)| (cell, cell_number))
    }

    #[inline]
    pub fn count_vertices(&self) -> Count {
        self.overlay_vertices.len()
    }

    #[inline]
    pub fn count_vertices_in_level(&self, l: Index) -> Count {
        debug_assert!(0 < l && l <= self.vertex_count_in_level.len());
        self.vertex_count_in_level[l - 1]
    }

    #[inline]
    pub fn count_cells_in_level(&self, l: Index) -> Count {
        debug_assert!(0 < l && l <= self.cell_mapping.len());
        self.cell_mapping[l - 1].len()
    }

    /// The overlay vertex that is the entry point of `cell` with index `entry_point_index`.
    #[inline]
    pub fn entry_point(&self, cell: &Cell, entry_point_index: Index) -> Index {
        debug_assert!(entry_point_index < cell.num_entry_points);
        self.overlay_id_mapping[cell.overlay_id_offset + entry_point_index]
    }

    /// The overlay vertex that is the exit point of `cell` with index `exit_point_index`.
    #[inline]
    pub fn exit_point(&self, cell: &Cell, exit_point_index: Index) -> Index {
        debug_assert!(exit_point_index < cell.num_exit_points);
        self.overlay_id_mapping[cell.overlay_id_offset + cell.num_entry_points + exit_point_index]
    }

    #[inline]
    pub fn level_info(&self) -> &LevelInfo {
        &self.level_info
    }

    #[inline]
    pub fn query_level(&self, s_cell_number: PV, t_cell_number: PV, v_cell_number: PV) -> Index {
        self.level_info
            .query_level(s_cell_number, t_cell_number, v_cell_number)
    }

    #[inline]
    pub fn weight_vector_size(&self) -> Count {
        self.weight_vector_size
    }

    #[inline]
    pub fn overlay_id_mapping(&self) -> &[Index] {
        &self.overlay_id_mapping
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::utils::graph_from_edges;

    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl Weight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    type TestGraph = Graph<NoWeight, ()>;
    type Edge = (Index, Index, u32);

    /// Two levels: level 1 has cells {0, 1}, {2}, {3, 4} and {5}; level 2 joins them
    /// into {0, 1, 2} and {3, 4, 5}.
    const CELLS: [[Index; 2]; 6] = [[0, 0], [0, 0], [1, 0], [2, 1], [2, 1], [3, 1]];

    /// 1 -> 2, 2 -> 1 and 4 -> 5 are boundary edges on level 1 only, 2 -> 3 and 5 -> 0
    /// on both levels, 0 -> 1 and 3 -> 4 are not.
    const EDGES: [Edge; 7] = [
        (0, 1, 1),
        (1, 2, 1),
        (2, 3, 1),
        (3, 4, 1),
        (4, 5, 1),
        (5, 0, 1),
        (2, 1, 1),
    ];

    /// Builds the overlay graph for `cell_counts[l]` cells on level `l + 1`, where
    /// `cells[v][l]` is the cell of vertex `v` on level `l + 1`.
    fn overlay_of<C: AsRef<[Index]>>(
        cell_counts: Vec<Count>,
        cells: &[C],
        edges: &[Edge],
    ) -> (TestGraph, MultiLevelPartition, OverlayGraph) {
        let mut mlp = MultiLevelPartition::new(cell_counts, cells.len());
        for (v, vertex_cells) in cells.iter().enumerate() {
            for (level, &cell) in vertex_cells.as_ref().iter().enumerate() {
                mlp.set_cell(level, v, cell);
            }
        }
        let mut graph: TestGraph = graph_from_edges(cells.len(), edges, |_, _, _| ());
        // the precalculation sets the cell numbers before building the overlay graph
        for (v, vertex) in graph.vertices_mut() {
            vertex.pv_ptr = v;
        }
        graph.set_cell_numbers((0..cells.len()).map(|v| mlp.cell_number(v)).collect());

        let overlay_graph = OverlayGraph::new(&mut graph, &mlp);
        (graph, mlp, overlay_graph)
    }

    fn fixture() -> (TestGraph, MultiLevelPartition, OverlayGraph) {
        overlay_of(vec![4, 2], &CELLS, &EDGES)
    }

    /// Whether each overlay vertex is an exit vertex, from the graph's mapping.
    fn exit_flags(graph: &TestGraph, overlay_graph: &OverlayGraph) -> Vec<bool> {
        let mut exit = vec![false; overlay_graph.count_vertices()];
        for (sub_vertex, id) in graph.overlay_mappings() {
            exit[id] = sub_vertex.exit;
        }
        exit
    }

    /// The `(tail, head)` of the edge of overlay vertex `u`.
    fn edge_of(
        graph: &TestGraph,
        overlay_graph: &OverlayGraph,
        u: Index,
        exit: bool,
    ) -> (Index, Index) {
        let vertex = overlay_graph.vertex(u);
        if exit {
            (
                vertex.original_vertex,
                graph.forward_edge(vertex.original_edge).head,
            )
        } else {
            (
                graph.backward_edge(vertex.original_edge).tail,
                vertex.original_vertex,
            )
        }
    }

    /// Checks that the graph maps the exit point at the tail and the entry point at the
    /// head of every boundary edge to the two overlay vertices of that edge, and nothing
    /// else. Exit and entry points follow the order of `edges`, as `graph_from_edges`
    /// assigns them.
    fn assert_maps_boundary_edges(
        graph: &TestGraph,
        mlp: &MultiLevelPartition,
        overlay_graph: &OverlayGraph,
        edges: &[Edge],
    ) {
        let mut out_degree = vec![0; mlp.vertex_count()];
        let mut in_degree = vec![0; mlp.vertex_count()];
        let mut mapped = 0;
        for &(tail, head, _) in edges {
            let exit_point = out_degree[tail] as TurnOrder;
            let entry_point = in_degree[head] as TurnOrder;
            out_degree[tail] += 1;
            in_degree[head] += 1;

            let exit = graph.overlay_vertex(tail, exit_point, true);
            let entry = graph.overlay_vertex(head, entry_point, false);
            if mlp.cell_number(tail) == mlp.cell_number(head) {
                assert_eq!((exit, entry), (None, None), "{tail} -> {head} is not cut");
                continue;
            }
            let exit = exit.unwrap_or_else(|| panic!("no exit vertex for {tail} -> {head}"));
            let entry = entry.unwrap_or_else(|| panic!("no entry vertex for {tail} -> {head}"));
            assert_eq!(overlay_graph.vertex(exit).original_vertex, tail);
            assert_eq!(overlay_graph.vertex(entry).original_vertex, head);
            assert_eq!(overlay_graph.vertex(exit).neighbor_overlay_vertex, entry);
            mapped += 2;
        }
        assert_eq!(graph.count_overlay_vertex_mappings(), mapped);
    }

    #[test]
    fn every_boundary_edge_has_an_exit_at_its_tail_and_an_entry_at_its_head() {
        let (graph, _, overlay_graph) = fixture();
        let exit = exit_flags(&graph, &overlay_graph);

        let mut boundary_edges = Vec::new();
        for u in 0..overlay_graph.count_vertices() {
            let neighbor = overlay_graph.vertex(u).neighbor_overlay_vertex;
            assert_eq!(overlay_graph.vertex(neighbor).neighbor_overlay_vertex, u);
            assert_ne!(exit[neighbor], exit[u]);
            let edge = edge_of(&graph, &overlay_graph, u, exit[u]);
            assert_eq!(
                edge_of(&graph, &overlay_graph, neighbor, exit[neighbor]),
                edge
            );
            boundary_edges.push(edge);
        }
        boundary_edges.sort_unstable();
        boundary_edges.dedup();

        assert_eq!(boundary_edges, [(1, 2), (2, 1), (2, 3), (4, 5), (5, 0)]);
    }

    #[test]
    fn graph_maps_the_turn_points_of_each_boundary_edge_to_its_overlay_vertices() {
        let (graph, mlp, overlay_graph) = fixture();
        assert_maps_boundary_edges(&graph, &mlp, &overlay_graph, &EDGES);
    }

    #[test]
    fn parallel_boundary_edges_get_overlay_vertices_of_their_own() {
        let edges = [(0, 1, 1), (0, 1, 2), (1, 0, 1)];
        let (graph, mlp, overlay_graph) = overlay_of(vec![2], &[[0], [1]], &edges);

        assert_eq!(overlay_graph.count_vertices(), 6);
        assert_maps_boundary_edges(&graph, &mlp, &overlay_graph, &edges);
    }

    #[test]
    fn higher_levels_come_first() {
        let (graph, _, overlay_graph) = fixture();
        let exit = exit_flags(&graph, &overlay_graph);

        assert_eq!(overlay_graph.count_vertices_in_level(1), 10);
        assert_eq!(overlay_graph.count_vertices_in_level(2), 4);
        let mut on_level_2: Vec<_> = (0..4)
            .map(|u| edge_of(&graph, &overlay_graph, u, exit[u]))
            .collect();
        on_level_2.sort_unstable();
        assert_eq!(on_level_2, [(2, 3), (2, 3), (5, 0), (5, 0)]);
    }

    #[test]
    fn neighbors_cover_each_entry_exit_pair_of_a_cell_once() {
        // vertex 0 alone in one cell, 1 to 3 in the other, on both levels: the cell of 0
        // has 2 entries and 3 exits, the other 3 entries and 2 exits, so a stride over
        // the wrong count shows
        let edges = [
            (1, 0, 1),
            (2, 0, 1),
            (0, 1, 1),
            (0, 2, 1),
            (0, 3, 1),
            (1, 2, 1),
        ];
        let cells = [[0, 0], [1, 1], [1, 1], [1, 1]];
        let (graph, _, overlay_graph) = overlay_of(vec![2, 2], &cells, &edges);
        let exit = exit_flags(&graph, &overlay_graph);

        let mut weight_indices = Vec::new();
        for l in 1..=overlay_graph.level_info().level_count() {
            let count = overlay_graph.count_vertices_in_level(l);
            let mut out_pairs = Vec::new();
            for u in (0..count).filter(|&u| !exit[u]) {
                for (v, index) in overlay_graph.out_neighbors_of(u, l) {
                    let cell_of =
                        |w: Index| overlay_graph.cell(overlay_graph.vertex(w).cell_number, l);
                    assert_eq!(cell_of(u), cell_of(v));
                    out_pairs.push((u, v, index));
                }
            }
            let mut in_pairs = Vec::new();
            for v in (0..count).filter(|&v| exit[v]) {
                in_pairs.extend(
                    overlay_graph
                        .in_neighbors_of(v, l)
                        .map(|(u, index)| (u, v, index)),
                );
            }
            out_pairs.sort_unstable();
            in_pairs.sort_unstable();
            assert_eq!(out_pairs, in_pairs, "level {l}");
            assert_eq!(out_pairs.len(), 2 * 3 + 3 * 2, "level {l}");
            weight_indices.extend(out_pairs.iter().map(|&(_, _, index)| index));
        }

        weight_indices.sort_unstable();
        assert_eq!(
            weight_indices,
            (0..overlay_graph.weight_vector_size()).collect::<Vec<_>>()
        );
    }

    #[test]
    fn cells_list_their_entry_and_exit_points() {
        let (graph, _, overlay_graph) = fixture();
        let exit = exit_flags(&graph, &overlay_graph);

        for l in 1..=overlay_graph.level_info().level_count() {
            let count = overlay_graph.count_vertices_in_level(l);
            for (u, &is_exit) in exit.iter().enumerate().take(count) {
                let vertex = overlay_graph.vertex(u);
                let cell = overlay_graph.cell(vertex.cell_number, l);
                let point = vertex.entry_exit_point[l - 1];
                let listed = if is_exit {
                    overlay_graph.exit_point(cell, point)
                } else {
                    overlay_graph.entry_point(cell, point)
                };
                assert_eq!(listed, u, "level {l}");
            }
        }
    }

    #[test]
    fn graph_in_one_cell_has_an_empty_overlay() {
        let edges = [(0, 1, 1), (1, 2, 1), (2, 0, 1)];
        let (graph, _, overlay_graph) = overlay_of(vec![1, 1], &[[0, 0]; 3], &edges);

        assert_eq!(overlay_graph.count_vertices(), 0);
        assert_eq!(overlay_graph.count_vertices_in_level(1), 0);
        assert_eq!(overlay_graph.count_vertices_in_level(2), 0);
        assert_eq!(overlay_graph.weight_vector_size(), 0);
        assert_eq!(graph.count_overlay_vertex_mappings(), 0);
    }

    #[test]
    fn single_level_overlay_has_a_clique_per_cell() {
        let edges = [(0, 1, 1), (1, 0, 1), (1, 2, 1)];
        let (graph, mlp, overlay_graph) = overlay_of(vec![2], &[[0], [1], [1]], &edges);

        assert_eq!(overlay_graph.count_vertices_in_level(1), 4);
        // each cell has one entry and one exit
        assert_eq!(overlay_graph.weight_vector_size(), 2);
        assert_maps_boundary_edges(&graph, &mlp, &overlay_graph, &edges);
    }

    #[test]
    fn query_level_is_the_lowest_level_that_leaves_both_endpoint_cells() {
        let (_, mlp, overlay_graph) = fixture();
        let cell = |v| mlp.cell_number(v);
        let (s, t) = (cell(0), cell(5));

        assert_eq!(
            overlay_graph.query_level(s, t, cell(1)),
            0,
            "in the cell of s"
        );
        assert_eq!(
            overlay_graph.query_level(s, t, cell(5)),
            0,
            "in the cell of t"
        );
        assert_eq!(
            overlay_graph.query_level(s, t, cell(2)),
            1,
            "next to s on level 1"
        );
        assert_eq!(
            overlay_graph.query_level(s, t, cell(3)),
            1,
            "next to t on level 1"
        );
        assert_eq!(
            overlay_graph.query_level(s, s, cell(3)),
            2,
            "outside s on both levels"
        );
    }
}
