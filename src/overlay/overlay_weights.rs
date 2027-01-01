// SPDX-License-Identifier: MIT

use crate::graph::{EdgeWeight, Graph};
use crate::metric::{CostFunction, TurnCost};
use crate::min_id_queue::MinIdQueue;
use crate::{Index, MAX_WEIGHT, TurnOrder, Weight as PathWeight};

use super::{OverlayGraph, OverlayVertex};

/// The weights of the cell cliques of an [`OverlayGraph`] for one cost function: for
/// every cell, the length of a shortest path within the cell from each entry point to
/// each exit point, or [`MAX_WEIGHT`] if there is none. Index the weights with
/// [`OverlayGraph::out_neighbors_of`] or [`OverlayGraph::in_neighbors_of`].
///
/// A weight includes the turn costs at the entry and at the exit vertex, but not the
/// boundary edges that enter and leave the cell.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct OverlayWeights {
    weights: Vec<PathWeight>,
}

impl OverlayWeights {
    /// Computes the weights of all cells, level by level: cells on level 1 by searching
    /// the graph, cells on higher levels by searching the overlay one level below.
    pub fn new<W: EdgeWeight, T: TurnCost>(
        graph: &Graph<W, T>,
        overlay_graph: &OverlayGraph,
        cost_function: &dyn CostFunction<W, T>,
    ) -> Self {
        let mut weights = Self {
            weights: vec![MAX_WEIGHT; overlay_graph.weight_vector_size()],
        };
        let level_count = overlay_graph.level_info().level_count();
        if level_count == 0 {
            return weights;
        }
        weights.build_lowest_level(graph, overlay_graph, cost_function);
        for l in 2..=level_count {
            weights.build_level(l, graph, overlay_graph, cost_function);
        }
        weights
    }

    /// Weight of the cell edge at `offset`.
    #[inline]
    pub fn weight(&self, offset: Index) -> PathWeight {
        self.weights[offset]
    }

    #[inline]
    pub fn weights(&self) -> &[PathWeight] {
        &self.weights
    }

    /// Level 1: a turn-aware search on the graph from every entry point, whose states
    /// are entry points (backward edge ids), restricted to the cell.
    fn build_lowest_level<W: EdgeWeight, T: TurnCost>(
        &mut self,
        graph: &Graph<W, T>,
        overlay_graph: &OverlayGraph,
        cost_function: &dyn CostFunction<W, T>,
    ) {
        let level_info = overlay_graph.level_info();
        let mut search = Search::new(graph.count_edges());

        for (cell, cell_number) in overlay_graph.cells(1) {
            let in_cell =
                |v: Index| level_info.truncate_to_level(graph.cell_number(v), 1) == cell_number;
            for i in 0..cell.num_entry_points {
                let entry = overlay_graph.vertex(overlay_graph.entry_point(cell, i));
                let row = cell.cell_offset + i * cell.num_exit_points;

                search.start(entry.original_edge, entry.original_vertex);
                while let Some((u_id, u, dist_u)) = search.pop() {
                    let entry_point = graph.entry_order(u, u_id);
                    for (edge, exit_point, turn_type) in graph.out_edges_of(u, entry_point) {
                        let dist = dist_u.saturating_add(cost_function.turn_costs(turn_type));
                        let v = edge.head;
                        if in_cell(v) {
                            let v_id = graph.entry_offset(v) + edge.entry_point as Index;
                            let edge_weight = cost_function.weight(&edge.edge.attributes);
                            search.relax(v_id, v, dist.saturating_add(edge_weight));
                        } else {
                            // the edge leaves the cell, so `exit_point` is one of its exits
                            let exit = exit_vertex(graph, overlay_graph, u, exit_point);
                            let weight = &mut self.weights[row + exit.entry_exit_point[0]];
                            *weight = (*weight).min(dist.min(MAX_WEIGHT));
                        }
                    }
                }
            }
        }
    }

    /// Level `l > 1`: a search on the overlay of level `l - 1` from every entry point,
    /// restricted to the cell. It moves through subcells along their (already computed)
    /// cliques, and between subcells along the boundary edges of level `l - 1`.
    fn build_level<W: EdgeWeight, T: TurnCost>(
        &mut self,
        l: Index,
        graph: &Graph<W, T>,
        overlay_graph: &OverlayGraph,
        cost_function: &dyn CostFunction<W, T>,
    ) {
        let vertex_count_in_level = overlay_graph.count_vertices_in_level(l);
        let mut search = Search::new(overlay_graph.count_vertices_in_level(l - 1));

        for (cell, _) in overlay_graph.cells(l) {
            for i in 0..cell.num_entry_points {
                let row = cell.cell_offset + i * cell.num_exit_points;

                search.start(overlay_graph.entry_point(cell, i), ());
                while let Some((u, (), dist_u)) = search.pop() {
                    for (v, offset) in overlay_graph.out_neighbors_of(u, l - 1) {
                        let dist = dist_u.saturating_add(self.weights[offset]);
                        if dist >= MAX_WEIGHT {
                            continue;
                        }
                        let exit = overlay_graph.vertex(v);
                        // the vertices of level `l` come first
                        if v < vertex_count_in_level {
                            let weight = &mut self.weights[row + exit.entry_exit_point[l - 1]];
                            *weight = (*weight).min(dist);
                        } else {
                            // a boundary edge of a lower level, so it stays in the cell
                            let edge = &graph.forward_edge(exit.original_edge).edge;
                            let edge_weight = cost_function.weight(&edge.attributes);
                            search.relax(
                                exit.neighbor_overlay_vertex,
                                (),
                                dist.saturating_add(edge_weight),
                            );
                        }
                    }
                }
            }
        }
    }
}

impl From<Vec<PathWeight>> for OverlayWeights {
    fn from(weights: Vec<PathWeight>) -> Self {
        Self { weights }
    }
}

/// The overlay vertex of exit point `exit_point` of `u`.
fn exit_vertex<'a, W: EdgeWeight, T>(
    graph: &Graph<W, T>,
    overlay_graph: &'a OverlayGraph,
    u: Index,
    exit_point: TurnOrder,
) -> &'a OverlayVertex {
    let id = graph
        .overlay_vertex(u, exit_point, true)
        .expect("every edge between cells has an exit vertex");
    overlay_graph.vertex(id)
}

/// A Dijkstra search over the ids `0..id_count`, each carrying a payload `V`, reused
/// for every source.
struct Search<V> {
    dist: Vec<PathWeight>,
    /// The ids whose `dist` the current search has set.
    reached: Vec<Index>,
    queue: MinIdQueue<V>,
}

impl<V: Copy> Search<V> {
    fn new(id_count: usize) -> Self {
        Self {
            dist: vec![MAX_WEIGHT; id_count],
            reached: Vec::new(),
            queue: MinIdQueue::new(id_count),
        }
    }

    fn start(&mut self, source: Index, value: V) {
        for id in self.reached.drain(..) {
            self.dist[id] = MAX_WEIGHT;
        }
        self.queue.clear();
        self.relax(source, value, 0);
    }

    /// The closest id not settled yet, with its payload and distance.
    fn pop(&mut self) -> Option<(Index, V, PathWeight)> {
        self.queue
            .pop()
            .map(|entry| (entry.id, entry.value, self.dist[entry.id]))
    }

    /// Records a path of length `dist` to `id`, if it is shorter than the known one.
    fn relax(&mut self, id: Index, value: V, dist: PathWeight) {
        if dist < self.dist[id] {
            if self.dist[id] == MAX_WEIGHT {
                self.reached.push(id);
            }
            self.dist[id] = dist;
            self.queue.push_or_decrease(id, dist, value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::EdgeAttributes;
    use crate::{Count, mlp::MultiLevelPartition};

    /// Edge data for tests: the cost function reads `EdgeAttributes::length` instead.
    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl EdgeWeight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    #[derive(Debug, Default, Clone, Copy)]
    struct Turn(PathWeight);

    impl TurnCost for Turn {
        fn turn_costs(&self) -> PathWeight {
            self.0
        }
    }

    struct Length;

    impl CostFunction<NoWeight, Turn> for Length {
        fn weight(&self, attributes: &EdgeAttributes<NoWeight>) -> PathWeight {
            attributes.length
        }
    }

    type TestGraph = Graph<NoWeight, Turn>;
    type Edge = (Index, Index, u32);

    /// Builds the graph and its overlay for `cell_counts[l]` cells on level `l + 1`,
    /// where `cells[v][l]` is the cell of vertex `v` on level `l + 1`.
    fn overlay_of<C: AsRef<[Index]>>(
        cell_counts: Vec<Count>,
        cells: &[C],
        edges: &[Edge],
        turn: impl Fn(Index, TurnOrder, TurnOrder) -> Turn,
    ) -> (TestGraph, OverlayGraph) {
        let mut mlp = MultiLevelPartition::new(cell_counts, cells.len());
        for (v, vertex_cells) in cells.iter().enumerate() {
            for (level, &cell) in vertex_cells.as_ref().iter().enumerate() {
                mlp.set_cell(level, v, cell);
            }
        }
        let mut graph: TestGraph = Graph::from_edges(cells.len(), edges, turn);
        for (v, vertex) in graph.vertices_mut() {
            vertex.pv_ptr = v;
        }
        graph.set_cell_numbers((0..cells.len()).map(|v| mlp.cell_number(v)).collect());
        let overlay_graph = OverlayGraph::new(&mut graph, &mlp);
        (graph, overlay_graph)
    }

    /// The vertex and the entry (`exit == false`) or exit point of overlay vertex `u`.
    fn sub_vertex(
        graph: &TestGraph,
        overlay_graph: &OverlayGraph,
        u: Index,
        exit: bool,
    ) -> (Index, Index) {
        let vertex = overlay_graph.vertex(u);
        let v = vertex.original_vertex;
        let point = if exit {
            graph.exit_order(v, vertex.original_edge)
        } else {
            graph.entry_order(v, vertex.original_edge)
        };
        (v, point as Index)
    }

    /// Oracle: Bellman-Ford over `(vertex, entry point)` states of the graph, restricted
    /// to the vertices `in_cell`, from entry point `entry` of `s` to exit point `exit`
    /// of `t`, including the turns at `s` and `t`.
    fn shortest_path_in_cell(
        graph: &TestGraph,
        in_cell: impl Fn(Index) -> bool,
        (s, entry): (Index, Index),
        (t, exit): (Index, Index),
    ) -> PathWeight {
        let state = |v: Index, entry: Index| graph.entry_offset(v) + entry;
        let mut dist = vec![u64::MAX; graph.count_edges()];
        dist[state(s, entry)] = 0;
        let turn = |v: Index, i: Index, k: Index| {
            graph.turn_type(v, i as TurnOrder, k as TurnOrder).0 as u64
        };
        for _ in 0..graph.count_edges() {
            for u in (0..graph.count_vertices()).filter(|&u| in_cell(u)) {
                for i in 0..graph.in_degree(u) {
                    let d = dist[state(u, i)];
                    if d == u64::MAX {
                        continue;
                    }
                    for k in 0..graph.out_degree(u) {
                        let edge = graph.forward_edge(graph.exit_offset(u) + k);
                        if in_cell(edge.head) {
                            let to = state(edge.head, edge.entry_point as Index);
                            let new = d + turn(u, i, k) + edge.edge.attributes.length as u64;
                            dist[to] = dist[to].min(new);
                        }
                    }
                }
            }
        }
        (0..graph.in_degree(t))
            .filter(|&i| dist[state(t, i)] != u64::MAX)
            .map(|i| dist[state(t, i)] + turn(t, i, exit))
            .min()
            .map_or(MAX_WEIGHT, |d| d.min(MAX_WEIGHT as u64) as PathWeight)
    }

    /// Checks every weight of every cell on every level against the oracle.
    fn assert_weights_match_oracle(
        graph: &TestGraph,
        overlay_graph: &OverlayGraph,
        weights: &OverlayWeights,
    ) {
        let level_info = overlay_graph.level_info();
        let mut checked = vec![false; weights.weights().len()];
        for l in 1..=level_info.level_count() {
            for (cell, cell_number) in overlay_graph.cells(l) {
                let in_cell =
                    |v: Index| level_info.truncate_to_level(graph.cell_number(v), l) == cell_number;
                for i in 0..cell.num_entry_points {
                    let u = overlay_graph.entry_point(cell, i);
                    for (v, offset) in overlay_graph.out_neighbors_of(u, l) {
                        let expected = shortest_path_in_cell(
                            graph,
                            in_cell,
                            sub_vertex(graph, overlay_graph, u, false),
                            sub_vertex(graph, overlay_graph, v, true),
                        );
                        assert_eq!(weights.weight(offset), expected, "level {l}, {u} -> {v}");
                        checked[offset] = true;
                    }
                }
            }
        }
        assert!(
            checked.iter().all(|&c| c),
            "not every weight belongs to a cell"
        );
    }

    /// A deterministic pseudo-random number generator, so the fixture is reproducible.
    struct Lcg(u64);

    impl Lcg {
        fn below(&mut self, n: u64) -> u64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 33) % n
        }
    }

    #[test]
    fn weights_of_every_level_are_shortest_paths_within_the_cell() {
        // three levels: 8, 4 and 2 cells of 24 vertices; dense enough that paths through
        // a cell take several subcells and differ by turn costs
        let mut rng = Lcg(7);
        let cells: Vec<[Index; 3]> = (0..24).map(|v| [v / 3, v / 6, v / 12]).collect();
        let mut edges: Vec<Edge> = (0..24)
            .map(|v| (v, (v + 1) % 24, 1 + rng.below(9) as u32))
            .collect();
        for _ in 0..40 {
            let (u, v) = (rng.below(24) as Index, rng.below(24) as Index);
            // no loops, and no parallel edges, which the overlay graph cannot tell apart yet
            if u != v && !edges.iter().any(|&(a, b, _)| (a, b) == (u, v)) {
                edges.push((u, v, 1 + rng.below(9) as u32));
            }
        }
        let (graph, overlay_graph) = overlay_of(vec![8, 4, 2], &cells, &edges, |v, i, k| {
            Turn(((v * 7 + i as Index * 3 + k as Index * 5) % 6) as PathWeight)
        });

        let weights = OverlayWeights::new(&graph, &overlay_graph, &Length);

        assert_eq!(weights.weights().len(), overlay_graph.weight_vector_size());
        assert_weights_match_oracle(&graph, &overlay_graph, &weights);
    }

    #[test]
    fn an_exit_not_reachable_within_the_cell_has_max_weight() {
        // cell {0, 1}: 2 enters at 0 and 1 leaves to 2, but 0 cannot reach 1 inside
        let edges = [(2, 0, 1), (1, 2, 1), (2, 1, 1)];
        let (graph, overlay_graph) =
            overlay_of(vec![2], &[[0], [0], [1]], &edges, |_, _, _| Turn(0));

        let weights = OverlayWeights::new(&graph, &overlay_graph, &Length);

        assert!(weights.weights().contains(&MAX_WEIGHT));
        assert_weights_match_oracle(&graph, &overlay_graph, &weights);
    }

    #[test]
    fn entry_and_exit_at_the_same_vertex_costs_the_turn() {
        // 0 is alone in its cell: entering from 1 and leaving to 1 is just a turn
        let edges = [(1, 0, 4), (0, 1, 4)];
        let (graph, overlay_graph) = overlay_of(vec![2], &[[0], [1]], &edges, |v, _, _| {
            Turn(if v == 0 { 3 } else { 5 })
        });

        let weights = OverlayWeights::new(&graph, &overlay_graph, &Length);

        let mut sorted = weights.weights().to_vec();
        sorted.sort_unstable();
        assert_eq!(sorted, [3, 5]);
    }

    #[test]
    fn graph_in_one_cell_has_no_weights() {
        let edges = [(0, 1, 1), (1, 0, 1)];
        let (graph, overlay_graph) =
            overlay_of(vec![1, 1], &[[0, 0]; 2], &edges, |_, _, _| Turn(0));

        let weights = OverlayWeights::new(&graph, &overlay_graph, &Length);

        assert!(weights.weights().is_empty());
    }
}
