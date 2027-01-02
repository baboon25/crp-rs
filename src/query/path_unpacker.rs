// SPDX-License-Identifier: MIT

use crate::graph::{EdgeWeight, Graph};
use crate::metric::{Metric, TurnCost};
use crate::min_id_queue::{Entry, MinIdQueue};
use crate::overlay::OverlayGraph;
use crate::{Count, Index, MAX_WEIGHT, PV, Weight};

use super::VertexIdPair;

/// Expands the shortcuts of a path found on the overlay graph into the vertices of the
/// original graph.
///
/// A packed path is a sequence of [`VertexIdPair`]s, each holding a vertex of the graph in
/// `original_vertex`. An `id` below the graph's edge count is the entry point through which
/// the path enters that vertex; any other `id` is the graph's edge count plus an overlay
/// vertex. Overlay vertices come in pairs: an entry vertex, then an exit vertex of the
/// same cell, which a shortest path through that cell connects.
pub(crate) struct PathUnpacker<'a, W: EdgeWeight, T: TurnCost> {
    graph: &'a Graph<W, T>,
    overlay_graph: &'a OverlayGraph,
    metrics: &'a [Metric<W, T>],
    dist: Vec<Weight>,
    /// The search in which `dist` and `parent` were last set.
    round: Vec<Count>,
    parent: Vec<VertexIdPair>,
    cur_round: Count,
    graph_queue: MinIdQueue<Index>,
    overlay_queue: MinIdQueue,
}

impl<'a, W: EdgeWeight, T: TurnCost> PathUnpacker<'a, W, T> {
    pub fn new(
        graph: &'a Graph<W, T>,
        overlay_graph: &'a OverlayGraph,
        metrics: &'a [Metric<W, T>],
    ) -> Self {
        let size = graph.count_edges() + overlay_graph.count_vertices();
        Self {
            graph,
            overlay_graph,
            metrics,
            dist: vec![MAX_WEIGHT; size],
            round: vec![0; size],
            parent: vec![VertexIdPair::default(); size],
            cur_round: 0,
            graph_queue: MinIdQueue::new(graph.count_edges()),
            overlay_queue: MinIdQueue::new(overlay_graph.count_vertices()),
        }
    }

    /// The vertices of `packed_path`, with every pair of overlay vertices replaced by
    /// the vertices of a shortest path between them under the metric `metric_id`. The
    /// path belongs to a query from the cell `source_cell` to the cell `target_cell`,
    /// which decides on which level each pair of overlay vertices lies.
    pub fn unpack_path(
        &mut self,
        packed_path: &[VertexIdPair],
        source_cell: PV,
        target_cell: PV,
        metric_id: Index,
    ) -> Vec<Index> {
        let edge_count = self.graph.count_edges();
        let mut path = Vec::new();
        let mut pairs = packed_path.iter();
        while let Some(pair) = pairs.next() {
            if pair.id < edge_count {
                path.push(pair.original_vertex);
                continue;
            }
            let exit = pairs
                .next()
                .filter(|exit| exit.id >= edge_count)
                .expect("an overlay entry vertex is followed by an overlay exit vertex");
            let (entry, exit) = (pair.id - edge_count, exit.id - edge_count);
            let cell = self.overlay_graph.vertex(entry).cell_number;
            let level = self
                .overlay_graph
                .query_level(source_cell, target_cell, cell);
            self.unpack_in_overlay_cell(entry, exit, level, metric_id, &mut path);
        }
        path
    }

    fn unpack_in_overlay_cell(
        &mut self,
        source: Index,
        target: Index,
        l: Index,
        metric_id: Index,
        path: &mut Vec<Index>,
    ) {
        let (graph, overlay_graph) = (self.graph, self.overlay_graph);
        if l == 1 {
            let target_neighbor = overlay_graph.vertex(target).neighbor_overlay_vertex;
            self.unpack_in_lowest_level_cell(
                overlay_graph.vertex(source).original_edge,
                overlay_graph.vertex(target_neighbor).original_edge,
                metric_id,
                path,
            );
            return;
        }

        // search the cell on level `l` through its sub-cells on level `l - 1`
        let metric = &self.metrics[metric_id];
        let level_info = overlay_graph.level_info();
        let in_cell = |v: Index| {
            level_info.truncate_to_level(overlay_graph.vertex(v).cell_number, l)
                == level_info.truncate_to_level(overlay_graph.vertex(source).cell_number, l)
        };
        let offset = graph.count_edges();
        self.cur_round += 1;
        self.overlay_queue.clear();
        self.label(offset + source, 0, source, offset + source);
        self.overlay_queue.push(source, 0, ());
        while let Some(Entry { id: u, key, .. }) = self.overlay_queue.pop() {
            if u == target {
                break;
            }
            let u_vertex = overlay_graph.vertex(u).original_vertex;
            for (exit, weight_offset) in overlay_graph.out_neighbors_of(u, l - 1) {
                let dist = key.saturating_add(metric.cell_weight(weight_offset));
                if dist >= MAX_WEIGHT || !self.improves(offset + exit, dist) {
                    continue;
                }
                self.label(offset + exit, dist, u_vertex, offset + u);
                if exit == target {
                    self.overlay_queue.push_or_decrease(exit, dist, ());
                }
                let exit_vertex = overlay_graph.vertex(exit);
                let entry = exit_vertex.neighbor_overlay_vertex;
                if !in_cell(entry) {
                    continue;
                }
                let edge = graph.forward_edge(exit_vertex.original_edge);
                let dist = dist.saturating_add(metric.edge_weight(&edge.edge.attributes));
                if dist >= MAX_WEIGHT || !self.improves(offset + entry, dist) {
                    continue;
                }
                self.label(
                    offset + entry,
                    dist,
                    exit_vertex.original_vertex,
                    offset + exit,
                );
                self.overlay_queue.push_or_decrease(entry, dist, ());
            }
        }

        debug_assert_eq!(
            self.round[offset + target],
            self.cur_round,
            "no path through the cell"
        );
        // entry and exit vertices of the sub-cells alternate on the path
        let mut sub_path = vec![target];
        let mut v = target;
        while v != source {
            v = self.parent[offset + v].id - offset;
            sub_path.push(v);
        }
        sub_path.reverse();
        debug_assert!(sub_path.len() % 2 == 0, "unpaired overlay vertex");
        for pair in sub_path.chunks(2) {
            self.unpack_in_overlay_cell(pair[0], pair[1], l - 1, metric_id, path);
        }
    }

    /// Appends the vertices of a shortest path inside a cell on the lowest level, from
    /// the head of the backward edge `source_edge`, which enters the cell, to the tail of
    /// the backward edge `target_edge`, which leaves it.
    fn unpack_in_lowest_level_cell(
        &mut self,
        source_edge: Index,
        target_edge: Index,
        metric_id: Index,
        path: &mut Vec<Index>,
    ) {
        let graph = self.graph;
        let metric = &self.metrics[metric_id];
        let source = graph.head_of_backward_edge(source_edge);
        let cell = graph.cell_number(source);
        self.cur_round += 1;
        self.graph_queue.clear();
        self.label(source_edge, 0, source, source_edge);
        self.graph_queue.push(source_edge, 0, source);
        while let Some(Entry {
            id: u_id,
            key,
            value: u,
        }) = self.graph_queue.pop()
        {
            if u_id == target_edge {
                break;
            }
            for (edge, _, turn_type) in graph.out_edges_of(u, graph.entry_order(u, u_id)) {
                let v = edge.head;
                let v_id = graph.entry_offset(v) + edge.entry_point as Index;
                if graph.cell_number(v) != cell && v_id != target_edge {
                    continue;
                }
                let dist = key
                    .saturating_add(metric.turn_costs(turn_type))
                    .saturating_add(metric.edge_weight(&edge.edge.attributes));
                if dist >= MAX_WEIGHT || !self.improves(v_id, dist) {
                    continue;
                }
                self.label(v_id, dist, u, u_id);
                self.graph_queue.push_or_decrease(v_id, dist, v);
            }
        }

        debug_assert_eq!(
            self.round[target_edge], self.cur_round,
            "no path through the cell"
        );
        // the target edge's head lies outside the cell
        let start = path.len();
        let mut id = target_edge;
        loop {
            let parent = self.parent[id];
            path.push(parent.original_vertex);
            if parent.id == source_edge {
                break;
            }
            id = parent.id;
        }
        path[start..].reverse();
    }

    fn improves(&self, id: Index, dist: Weight) -> bool {
        self.round[id] < self.cur_round || dist < self.dist[id]
    }

    fn label(&mut self, id: Index, dist: Weight, parent_vertex: Index, parent_id: Index) {
        self.dist[id] = dist;
        self.round[id] = self.cur_round;
        self.parent[id] = VertexIdPair {
            original_vertex: parent_vertex,
            id: parent_id,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::EdgeAttributes;
    use crate::metric::CostFunction;
    use crate::{TurnOrder, mlp::MultiLevelPartition};

    /// Edge data for tests: the cost functions read `EdgeAttributes::length` instead.
    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl EdgeWeight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    #[derive(Debug, Default, Clone, Copy)]
    enum TestTurn {
        #[default]
        Free,
        Costs(Weight),
        Forbidden,
    }

    impl TurnCost for TestTurn {
        fn turn_costs(&self) -> Weight {
            match *self {
                TestTurn::Free => 0,
                TestTurn::Costs(costs) => costs,
                TestTurn::Forbidden => MAX_WEIGHT,
            }
        }
    }

    struct Length;

    impl CostFunction<NoWeight, TestTurn> for Length {
        fn weight(&self, attributes: &EdgeAttributes<NoWeight>) -> Weight {
            attributes.length
        }
    }

    type TestGraph = Graph<NoWeight, TestTurn>;

    /// Deterministic pseudo-random numbers in `0..bound`, from `seed`.
    fn hash(seed: u64, bound: u64) -> u64 {
        let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
        x ^= x >> 31;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 29;
        x % bound
    }

    const SIDE: usize = 8;

    /// An 8x8 grid with roads in both directions, random lengths and random turns
    /// (free, with costs or forbidden). Cells on level 1 are 2x2 blocks, nested in 4x4
    /// blocks on level 2.
    fn fixture() -> (TestGraph, OverlayGraph, Vec<Metric<NoWeight, TestTurn>>) {
        let n = SIDE * SIDE;
        let mut edges = Vec::new();
        for r in 0..SIDE {
            for c in 0..SIDE {
                let v = r * SIDE + c;
                for w in [
                    (c + 1 < SIDE).then(|| v + 1),
                    (r + 1 < SIDE).then(|| v + SIDE),
                ]
                .into_iter()
                .flatten()
                {
                    edges.push((v, w, 1 + hash(2 * edges.len() as u64, 20) as u32));
                    edges.push((w, v, 1 + hash(2 * edges.len() as u64 + 1, 20) as u32));
                }
            }
        }
        let turn = |v: Index, entry: TurnOrder, exit: TurnOrder| {
            let seed = 1_000_003 * v as u64 + 101 * entry as u64 + exit as u64;
            match hash(seed, 10) {
                0..5 => TestTurn::Free,
                5..8 => TestTurn::Costs(1 + hash(seed + 7, 10) as Weight),
                _ => TestTurn::Forbidden,
            }
        };
        let mut graph: TestGraph = Graph::from_edges(n, &edges, turn);
        let mut mlp = MultiLevelPartition::new(vec![16, 4], n);
        for v in 0..n {
            let (r, c) = (v / SIDE, v % SIDE);
            mlp.set_cell(0, v, r / 2 * 4 + c / 2);
            mlp.set_cell(1, v, r / 4 * 2 + c / 4);
        }
        for (v, vertex) in graph.vertices_mut() {
            vertex.pv_ptr = v;
        }
        graph.set_cell_numbers((0..n).map(|v| mlp.cell_number(v)).collect());
        let overlay_graph = OverlayGraph::new(&mut graph, &mlp);
        let metrics = vec![Metric::new(&graph, &overlay_graph, Box::new(Length))];
        (graph, overlay_graph, metrics)
    }

    /// Weight of `path` from entry point `entry` of its first vertex to exit point `exit`
    /// of its last vertex, with every turn, or `None` if two consecutive vertices are
    /// not joined by an edge.
    fn path_weight(
        graph: &TestGraph,
        path: &[Index],
        entry: TurnOrder,
        exit: TurnOrder,
    ) -> Option<u64> {
        let mut weight = 0;
        let mut entry = entry;
        for pair in path.windows(2) {
            let (u, v) = (pair[0], pair[1]);
            let e = (graph.exit_offset(u)..graph.exit_offset(u) + graph.out_degree(u))
                .find(|&e| graph.forward_edge(e).head == v)?;
            let edge = graph.forward_edge(e);
            weight += graph
                .turn_type(u, entry, graph.exit_order(u, e))
                .turn_costs() as u64;
            weight += edge.edge.attributes.length as u64;
            entry = edge.entry_point;
        }
        let last = *path.last()?;
        Some(weight + graph.turn_type(last, entry, exit).turn_costs() as u64)
    }

    #[test]
    fn unpacked_cell_paths_have_the_cell_weight() {
        let (graph, overlay_graph, metrics) = fixture();
        let mut unpacker = PathUnpacker::new(&graph, &overlay_graph, &metrics);
        let level_count = overlay_graph.level_info().level_count();
        let mut unpacked = vec![0; level_count + 1];

        for v in 0..graph.count_vertices() {
            for i in 0..graph.in_degree(v) {
                let Some(entry) = graph.overlay_vertex(v, i as TurnOrder, false) else {
                    continue;
                };
                let entry_vertex = overlay_graph.vertex(entry);
                for l in
                    (1..=level_count).filter(|&l| entry < overlay_graph.count_vertices_in_level(l))
                {
                    // a query from and to a cell where the entry lies on level `l`
                    let query_cell = graph
                        .cell_numbers()
                        .find(|&c| overlay_graph.query_level(c, c, entry_vertex.cell_number) == l)
                        .expect("a cell that puts the entry on level l");
                    for (exit, offset) in overlay_graph.out_neighbors_of(entry, l) {
                        let weight = metrics[0].cell_weight(offset);
                        if weight >= MAX_WEIGHT {
                            continue;
                        }
                        let exit_vertex = overlay_graph.vertex(exit);
                        let packed = [entry, exit].map(|u| VertexIdPair {
                            original_vertex: overlay_graph.vertex(u).original_vertex,
                            id: graph.count_edges() + u,
                        });

                        let path = unpacker.unpack_path(&packed, query_cell, query_cell, 0);

                        assert_eq!(path.first(), Some(&entry_vertex.original_vertex));
                        assert_eq!(path.last(), Some(&exit_vertex.original_vertex));
                        let entry_point = graph.entry_order(v, entry_vertex.original_edge);
                        let exit_point = graph
                            .exit_order(exit_vertex.original_vertex, exit_vertex.original_edge);
                        assert_eq!(
                            path_weight(&graph, &path, entry_point, exit_point),
                            Some(weight as u64),
                            "path {path:?} on level {l}"
                        );
                        unpacked[l] += 1;
                    }
                }
            }
        }

        assert!(
            unpacked[1..].iter().all(|&count| count > 10),
            "{unpacked:?}"
        );
    }

    #[test]
    fn vertices_of_the_graph_stay_as_they_are() {
        let (graph, overlay_graph, metrics) = fixture();
        let mut unpacker = PathUnpacker::new(&graph, &overlay_graph, &metrics);
        let packed = [3, 5, 4].map(|v| VertexIdPair {
            original_vertex: v,
            id: graph.entry_offset(v),
        });

        let path = unpacker.unpack_path(&packed, graph.cell_number(3), graph.cell_number(4), 0);

        assert_eq!(path, vec![3, 5, 4]);
    }
}
