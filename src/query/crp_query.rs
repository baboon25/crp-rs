// SPDX-License-Identifier: MIT

use crate::graph::{EdgeWeight, Graph};
use crate::metric::{Metric, TurnCost};
use crate::min_id_queue::{Entry, MinIdQueue};
use crate::overlay::OverlayGraph;
use crate::{Count, Index, MAX_WEIGHT, PV, TurnOrder, Weight};

use super::{PathUnpacker, Query, QueryResult, VertexIdPair};

/// The bidirectional multi-level query of CRP. Near the source and the target it searches
/// the graph; farther away it moves along the overlay on the highest level that keeps both
/// endpoints out of the cell. The path found is unpacked into the vertices of the graph.
///
/// Like [`Dijkstra`](super::Dijkstra), turning at the source and at the target is free.
pub struct CrpQuery<'a, W: EdgeWeight, T: TurnCost> {
    graph: &'a Graph<W, T>,
    overlay_graph: &'a OverlayGraph,
    metrics: &'a [Metric<W, T>],
    /// Labels by entry point, then by the graph's edge count plus overlay vertex.
    forward: Labels,
    /// Labels by exit point, then by the graph's edge count plus overlay vertex.
    backward: Labels,
    cur_round: Count,
    /// Entry points by distance, carrying their vertex.
    forward_graph_queue: MinIdQueue<Index>,
    /// Exit points by distance, carrying their vertex.
    backward_graph_queue: MinIdQueue<Index>,
    /// Overlay vertices by distance, carrying their query level.
    forward_overlay_queue: MinIdQueue<Index>,
    /// Overlay vertices by distance, carrying their query level.
    backward_overlay_queue: MinIdQueue<Index>,
    unpacker: PathUnpacker<'a, W, T>,
}

impl<'a, W: EdgeWeight, T: TurnCost> CrpQuery<'a, W, T> {
    pub fn new(
        graph: &'a Graph<W, T>,
        overlay_graph: &'a OverlayGraph,
        metrics: &'a [Metric<W, T>],
    ) -> Self {
        let edge_count = graph.count_edges();
        let overlay_vertex_count = overlay_graph.count_vertices();
        Self {
            graph,
            overlay_graph,
            metrics,
            forward: Labels::new(edge_count, overlay_vertex_count),
            backward: Labels::new(edge_count, overlay_vertex_count),
            cur_round: 0,
            forward_graph_queue: MinIdQueue::new(edge_count),
            backward_graph_queue: MinIdQueue::new(edge_count),
            forward_overlay_queue: MinIdQueue::new(overlay_vertex_count),
            backward_overlay_queue: MinIdQueue::new(overlay_vertex_count),
            unpacker: PathUnpacker::new(graph, overlay_graph, metrics),
        }
    }

    fn query_level(&self, q: &Endpoints, cell: PV) -> Index {
        self.overlay_graph.query_level(q.s_cell, q.t_cell, cell)
    }

    /// Costs of `turn_type` at `v`; turning at the source and at the target is free.
    fn turn_costs(&self, q: &Endpoints, v: Index, turn_type: &T) -> Weight {
        if v == q.s || v == q.t {
            0
        } else {
            self.metrics[q.metric_id].turn_costs(turn_type)
        }
    }

    /// Offers the paths through the entry point `v_id` (entry point `entry` of `v`),
    /// which the forward search just reached at `dist`, and any exit point of `v` the
    /// backward search reached.
    fn update_mid_at_entry(
        &self,
        q: &Endpoints,
        mid: &mut Mid,
        (v, v_id, entry): (Index, Index, TurnOrder),
        dist: Weight,
    ) {
        for (_, exit, turn_type) in self.graph.out_edges_of(v, entry) {
            let exit_id = self.graph.exit_offset(v) + exit as Index;
            if self.backward.is_set(exit_id, self.cur_round) {
                let weight = dist as u64
                    + self.turn_costs(q, v, turn_type) as u64
                    + self.backward.dist[exit_id] as u64;
                mid.offer(Mid {
                    weight,
                    forward: VertexIdPair {
                        original_vertex: v,
                        id: v_id,
                    },
                    backward: VertexIdPair {
                        original_vertex: v,
                        id: exit_id,
                    },
                });
            }
        }
    }

    /// Like [`Self::update_mid_at_entry`], for the exit point `v_id` (exit point `exit` of
    /// `v`), which the backward search just reached.
    fn update_mid_at_exit(
        &self,
        q: &Endpoints,
        mid: &mut Mid,
        (v, v_id, exit): (Index, Index, TurnOrder),
        dist: Weight,
    ) {
        for (_, entry, turn_type) in self.graph.in_edges_of(v, exit) {
            let entry_id = self.graph.entry_offset(v) + entry as Index;
            if self.forward.is_set(entry_id, self.cur_round) {
                let weight = self.forward.dist[entry_id] as u64
                    + self.turn_costs(q, v, turn_type) as u64
                    + dist as u64;
                mid.offer(Mid {
                    weight,
                    forward: VertexIdPair {
                        original_vertex: v,
                        id: entry_id,
                    },
                    backward: VertexIdPair {
                        original_vertex: v,
                        id: v_id,
                    },
                });
            }
        }
    }

    /// Offers the path through the overlay vertex `u`, if both searches reached it.
    fn update_mid_at_overlay_vertex(&self, mid: &mut Mid, u: Index) {
        let id = self.graph.count_edges() + u;
        if self.forward.is_set(id, self.cur_round) && self.backward.is_set(id, self.cur_round) {
            let pair = VertexIdPair {
                original_vertex: self.overlay_graph.vertex(u).original_vertex,
                id,
            };
            let weight = self.forward.dist[id] as u64 + self.backward.dist[id] as u64;
            mid.offer(Mid {
                weight,
                forward: pair,
                backward: pair,
            });
        }
    }

    fn forward_graph_step(&mut self, q: &Endpoints, mid: &mut Mid) {
        let (graph, metric, round) = (self.graph, &self.metrics[q.metric_id], self.cur_round);
        let Some(Entry {
            id: u_id, value: u, ..
        }) = self.forward_graph_queue.pop()
        else {
            return;
        };
        let dist_u = self.forward.dist[u_id];
        let entry = graph.entry_order(u, u_id);

        // stalling: entering `u` elsewhere is no better unless it saves the difference
        let in_degree = graph.in_degree(u);
        for j in 0..in_degree {
            let diff = metric.max_entry_turn_table_diff(u, entry as Index * in_degree + j);
            self.forward
                .stall_at(graph.entry_offset(u) + j, stall_bound(dist_u, diff), round);
        }

        for (edge, _, turn_type) in graph.out_edges_of(u, entry) {
            let dist = dist_u
                .saturating_add(self.turn_costs(q, u, turn_type))
                .saturating_add(metric.edge_weight(&edge.edge.attributes));
            if dist >= MAX_WEIGHT {
                continue;
            }
            let v = edge.head;
            let parent = VertexIdPair {
                original_vertex: u,
                id: u_id,
            };
            let level = self.query_level(q, graph.cell_number(v));
            if level == 0 {
                let v_id = graph.entry_offset(v) + edge.entry_point as Index;
                if self.forward.is_stalled(v_id, dist, round)
                    || !self.forward.improves(v_id, dist, round)
                {
                    continue;
                }
                self.forward.set(v_id, dist, round, parent);
                self.forward_graph_queue.push_or_decrease(v_id, dist, v);
                self.update_mid_at_entry(q, mid, (v, v_id, edge.entry_point), dist);
            } else {
                let o = graph
                    .overlay_vertex(v, edge.entry_point, false)
                    .expect("an edge into another cell enters an overlay vertex");
                let o_id = graph.count_edges() + o;
                if !self.forward.improves(o_id, dist, round) {
                    continue;
                }
                self.forward.set(o_id, dist, round, parent);
                self.forward_overlay_queue.push_or_decrease(o, dist, level);
                self.update_mid_at_overlay_vertex(mid, o);
            }
        }
    }

    fn backward_graph_step(&mut self, q: &Endpoints, mid: &mut Mid) {
        let (graph, metric, round) = (self.graph, &self.metrics[q.metric_id], self.cur_round);
        let Some(Entry {
            id: u_id, value: u, ..
        }) = self.backward_graph_queue.pop()
        else {
            return;
        };
        let dist_u = self.backward.dist[u_id];
        let exit = graph.exit_order(u, u_id);

        // stalling: leaving `u` elsewhere is no better unless it saves the difference
        let out_degree = graph.out_degree(u);
        for j in 0..out_degree {
            let diff = metric.max_exit_turn_table_diff(u, exit as Index * out_degree + j);
            self.backward
                .stall_at(graph.exit_offset(u) + j, stall_bound(dist_u, diff), round);
        }

        for (edge, _, turn_type) in graph.in_edges_of(u, exit) {
            let dist = dist_u
                .saturating_add(self.turn_costs(q, u, turn_type))
                .saturating_add(metric.edge_weight(&edge.edge.attributes));
            if dist >= MAX_WEIGHT {
                continue;
            }
            let v = edge.tail;
            let parent = VertexIdPair {
                original_vertex: u,
                id: u_id,
            };
            let level = self.query_level(q, graph.cell_number(v));
            if level == 0 {
                let v_id = graph.exit_offset(v) + edge.exit_point as Index;
                if self.backward.is_stalled(v_id, dist, round)
                    || !self.backward.improves(v_id, dist, round)
                {
                    continue;
                }
                self.backward.set(v_id, dist, round, parent);
                self.backward_graph_queue.push_or_decrease(v_id, dist, v);
                self.update_mid_at_exit(q, mid, (v, v_id, edge.exit_point), dist);
            } else {
                let o = graph
                    .overlay_vertex(v, edge.exit_point, true)
                    .expect("an edge from another cell leaves an overlay vertex");
                let o_id = graph.count_edges() + o;
                if !self.backward.improves(o_id, dist, round) {
                    continue;
                }
                self.backward.set(o_id, dist, round, parent);
                self.backward_overlay_queue.push_or_decrease(o, dist, level);
                self.update_mid_at_overlay_vertex(mid, o);
            }
        }
    }

    fn forward_overlay_step(&mut self, q: &Endpoints, mid: &mut Mid) {
        let (graph, overlay_graph) = (self.graph, self.overlay_graph);
        let (metric, round, offset) = (
            &self.metrics[q.metric_id],
            self.cur_round,
            graph.count_edges(),
        );
        let Some(Entry {
            id: u,
            value: level,
            ..
        }) = self.forward_overlay_queue.pop()
        else {
            return;
        };
        let dist_u = self.forward.dist[offset + u];
        let u_parent = VertexIdPair {
            original_vertex: overlay_graph.vertex(u).original_vertex,
            id: offset + u,
        };

        for (v, weight_offset) in overlay_graph.out_neighbors_of(u, level) {
            let dist = dist_u.saturating_add(metric.cell_weight(weight_offset));
            if dist >= MAX_WEIGHT || !self.forward.improves(offset + v, dist, round) {
                continue;
            }
            self.forward.set(offset + v, dist, round, u_parent);
            self.update_mid_at_overlay_vertex(mid, v);

            // cross into the next cell
            let v_vertex = overlay_graph.vertex(v);
            let edge = graph.forward_edge(v_vertex.original_edge);
            let dist = dist.saturating_add(metric.edge_weight(&edge.edge.attributes));
            if dist >= MAX_WEIGHT {
                continue;
            }
            let v_parent = VertexIdPair {
                original_vertex: v_vertex.original_vertex,
                id: offset + v,
            };
            let w = v_vertex.neighbor_overlay_vertex;
            let w_vertex = overlay_graph.vertex(w);
            let w_level = self.query_level(q, w_vertex.cell_number);
            if w_level == 0 {
                let w_orig = w_vertex.original_vertex;
                let w_id = graph.entry_offset(w_orig) + edge.entry_point as Index;
                if self.forward.is_stalled(w_id, dist, round)
                    || !self.forward.improves(w_id, dist, round)
                {
                    continue;
                }
                self.forward.set(w_id, dist, round, v_parent);
                self.forward_graph_queue
                    .push_or_decrease(w_id, dist, w_orig);
                self.update_mid_at_entry(q, mid, (w_orig, w_id, edge.entry_point), dist);
            } else {
                if !self.forward.improves(offset + w, dist, round) {
                    continue;
                }
                self.forward.set(offset + w, dist, round, v_parent);
                self.forward_overlay_queue
                    .push_or_decrease(w, dist, w_level);
                self.update_mid_at_overlay_vertex(mid, w);
            }
        }
    }

    fn backward_overlay_step(&mut self, q: &Endpoints, mid: &mut Mid) {
        let (graph, overlay_graph) = (self.graph, self.overlay_graph);
        let (metric, round, offset) = (
            &self.metrics[q.metric_id],
            self.cur_round,
            graph.count_edges(),
        );
        let Some(Entry {
            id: u,
            value: level,
            ..
        }) = self.backward_overlay_queue.pop()
        else {
            return;
        };
        let dist_u = self.backward.dist[offset + u];
        let u_parent = VertexIdPair {
            original_vertex: overlay_graph.vertex(u).original_vertex,
            id: offset + u,
        };

        for (v, weight_offset) in overlay_graph.in_neighbors_of(u, level) {
            let dist = dist_u.saturating_add(metric.cell_weight(weight_offset));
            if dist >= MAX_WEIGHT || !self.backward.improves(offset + v, dist, round) {
                continue;
            }
            self.backward.set(offset + v, dist, round, u_parent);
            self.update_mid_at_overlay_vertex(mid, v);

            // cross into the previous cell
            let v_vertex = overlay_graph.vertex(v);
            let edge = graph.backward_edge(v_vertex.original_edge);
            let dist = dist.saturating_add(metric.edge_weight(&edge.edge.attributes));
            if dist >= MAX_WEIGHT {
                continue;
            }
            let v_parent = VertexIdPair {
                original_vertex: v_vertex.original_vertex,
                id: offset + v,
            };
            let w = v_vertex.neighbor_overlay_vertex;
            let w_vertex = overlay_graph.vertex(w);
            let w_level = self.query_level(q, w_vertex.cell_number);
            if w_level == 0 {
                let w_orig = w_vertex.original_vertex;
                let w_id = graph.exit_offset(w_orig) + edge.exit_point as Index;
                if self.backward.is_stalled(w_id, dist, round)
                    || !self.backward.improves(w_id, dist, round)
                {
                    continue;
                }
                self.backward.set(w_id, dist, round, v_parent);
                self.backward_graph_queue
                    .push_or_decrease(w_id, dist, w_orig);
                self.update_mid_at_exit(q, mid, (w_orig, w_id, edge.exit_point), dist);
            } else {
                if !self.backward.improves(offset + w, dist, round) {
                    continue;
                }
                self.backward.set(offset + w, dist, round, v_parent);
                self.backward_overlay_queue
                    .push_or_decrease(w, dist, w_level);
                self.update_mid_at_overlay_vertex(mid, w);
            }
        }
    }

    /// The labels from the mid back to the source, then on to the target:
    /// graph vertices, and overlay vertices in entry and exit pairs.
    fn packed_path(&self, mid: &Mid, s_id: Index, t_id: Index) -> Vec<VertexIdPair> {
        let mut path = Vec::new();
        let mut id = mid.forward.id;
        while id != s_id {
            let parent = self.forward.parent[id];
            path.push(parent);
            id = parent.id;
        }
        path.reverse();
        path.push(mid.backward);
        let mut id = mid.backward.id;
        while id != t_id {
            let parent = self.backward.parent[id];
            path.push(parent);
            id = parent.id;
        }
        path
    }
}

impl<W: EdgeWeight, T: TurnCost> Query for CrpQuery<'_, W, T> {
    /// Shortest path from the head of forward edge `source_edge` to the tail of
    /// backward edge `target_edge`.
    fn edge_query(
        &mut self,
        source_edge: Index,
        target_edge: Index,
        metric_id: Index,
    ) -> QueryResult {
        let graph = self.graph;
        self.cur_round += 1;
        let round = self.cur_round;
        for queue in [
            &mut self.forward_graph_queue,
            &mut self.backward_graph_queue,
            &mut self.forward_overlay_queue,
            &mut self.backward_overlay_queue,
        ] {
            queue.clear();
        }

        let source = graph.forward_edge(source_edge);
        let s = source.head;
        let s_id = graph.entry_offset(s) + source.entry_point as Index;
        let target = graph.backward_edge(target_edge);
        let t = target.tail;
        let t_id = graph.exit_offset(t) + target.exit_point as Index;
        let q = Endpoints {
            s,
            t,
            s_cell: graph.cell_number(s),
            t_cell: graph.cell_number(t),
            metric_id,
        };

        let s_pair = VertexIdPair {
            original_vertex: s,
            id: s_id,
        };
        let t_pair = VertexIdPair {
            original_vertex: t,
            id: t_id,
        };
        self.forward.set(s_id, 0, round, s_pair);
        self.forward_graph_queue.push(s_id, 0, s);
        self.backward.set(t_id, 0, round, t_pair);
        self.backward_graph_queue.push(t_id, 0, t);
        let mut mid = Mid {
            weight: u64::MAX,
            forward: s_pair,
            backward: t_pair,
        };
        if s == t {
            mid.weight = 0;
        }

        let key = |queue: &MinIdQueue<Index>| queue.peek_key().unwrap_or(MAX_WEIGHT) as u64;
        while (!self.forward_graph_queue.is_empty() || !self.forward_overlay_queue.is_empty())
            && (!self.backward_graph_queue.is_empty() || !self.backward_overlay_queue.is_empty())
        {
            let forward_graph = key(&self.forward_graph_queue);
            let backward_graph = key(&self.backward_graph_queue);
            let forward_overlay = key(&self.forward_overlay_queue);
            let backward_overlay = key(&self.backward_overlay_queue);
            if mid.weight
                < forward_graph.min(forward_overlay) + backward_graph.min(backward_overlay)
            {
                break;
            }
            if forward_graph.min(backward_graph) < forward_overlay.min(backward_overlay) {
                if forward_graph < backward_graph {
                    self.forward_graph_step(&q, &mut mid);
                } else {
                    self.backward_graph_step(&q, &mut mid);
                }
            } else if forward_overlay < backward_overlay {
                self.forward_overlay_step(&q, &mut mid);
            } else {
                self.backward_overlay_step(&q, &mut mid);
            }
        }

        if mid.weight >= MAX_WEIGHT as u64 {
            return QueryResult {
                path: Vec::new(),
                path_weight: MAX_WEIGHT,
            };
        }
        let packed = self.packed_path(&mid, s_id, t_id);
        QueryResult {
            path: self
                .unpacker
                .unpack_path(&packed, q.s_cell, q.t_cell, metric_id),
            path_weight: mid.weight as Weight,
        }
    }

    /// Shortest path from `source` to `target`. `source` needs an incoming and
    /// `target` an outgoing edge.
    fn vertex_query(&mut self, source: Index, target: Index, metric_id: Index) -> QueryResult {
        let graph = self.graph;
        debug_assert!(
            graph.in_degree(source) > 0,
            "source {source} has no incoming edge"
        );
        debug_assert!(
            graph.out_degree(target) > 0,
            "target {target} has no outgoing edge"
        );

        let into_source = graph.backward_edge(graph.entry_offset(source));
        let source_edge = graph.exit_offset(into_source.tail) + into_source.exit_point as Index;

        let out_of_target = graph.forward_edge(graph.exit_offset(target));
        let target_edge =
            graph.entry_offset(out_of_target.head) + out_of_target.entry_point as Index;

        self.edge_query(source_edge, target_edge, metric_id)
    }
}

/// The endpoints of one query.
struct Endpoints {
    s: Index,
    t: Index,
    s_cell: PV,
    t_cell: PV,
    metric_id: Index,
}

/// The shortest path found so far, through `forward` and `backward` at the same vertex.
struct Mid {
    weight: u64,
    forward: VertexIdPair,
    backward: VertexIdPair,
}

impl Mid {
    fn offer(&mut self, other: Mid) {
        if other.weight < self.weight {
            *self = other;
        }
    }
}

/// Distance labels of one search direction, with the stalling bounds of graph ids.
struct Labels {
    dist: Vec<Weight>,
    /// The query in which `dist` and `parent` were last set.
    round: Vec<Count>,
    parent: Vec<VertexIdPair>,
    /// A distance from which an id without a label cannot improve anything.
    stall: Vec<Weight>,
    /// The query in which `stall` was last set.
    stall_round: Vec<Count>,
}

impl Labels {
    fn new(edge_count: Count, overlay_vertex_count: Count) -> Self {
        let size = edge_count + overlay_vertex_count;
        Self {
            dist: vec![MAX_WEIGHT; size],
            round: vec![0; size],
            parent: vec![VertexIdPair::default(); size],
            stall: vec![MAX_WEIGHT; edge_count],
            stall_round: vec![0; edge_count],
        }
    }

    fn is_set(&self, id: Index, round: Count) -> bool {
        self.round[id] == round
    }

    fn improves(&self, id: Index, dist: Weight, round: Count) -> bool {
        !self.is_set(id, round) || dist < self.dist[id]
    }

    /// Whether `dist` cannot improve anything from `id`, which has no label yet.
    fn is_stalled(&self, id: Index, dist: Weight, round: Count) -> bool {
        !self.is_set(id, round) && self.stall_round[id] == round && dist > self.stall[id]
    }

    fn stall_at(&mut self, id: Index, bound: Weight, round: Count) {
        if self.is_set(id, round) {
            return;
        }
        if self.stall_round[id] < round || bound < self.stall[id] {
            self.stall[id] = bound;
            self.stall_round[id] = round;
        }
    }

    fn set(&mut self, id: Index, dist: Weight, round: Count, parent: VertexIdPair) {
        self.dist[id] = dist;
        self.round[id] = round;
        self.parent[id] = parent;
    }
}

/// `dist + diff`, but at least 0.
fn stall_bound(dist: Weight, diff: i32) -> Weight {
    (dist as i64 + diff as i64).max(0) as Weight
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::EdgeAttributes;
    use crate::metric::CostFunction;
    use crate::mlp::MultiLevelPartition;
    use crate::query::Dijkstra;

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

    struct Hops;

    impl CostFunction<NoWeight, TestTurn> for Hops {
        fn weight(&self, _: &EdgeAttributes<NoWeight>) -> Weight {
            1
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

    /// A `side` x `side` grid of roads with random lengths, some of them one-way, and
    /// random turns (free, with costs or forbidden). On level `l + 1` the cells are
    /// blocks of `blocks[l]` x `blocks[l]` vertices.
    fn grid(
        side: usize,
        blocks: &[usize],
        seed: u64,
    ) -> (TestGraph, OverlayGraph, Vec<Metric<NoWeight, TestTurn>>) {
        let n = side * side;
        let mut edges = Vec::new();
        let mut next = 0;
        let mut random = |bound| {
            next += 1;
            hash(seed ^ (next << 20), bound)
        };
        for r in 0..side {
            for c in 0..side {
                let v = r * side + c;
                let neighbors = [
                    (c + 1 < side).then(|| v + 1),
                    (r + 1 < side).then(|| v + side),
                ];
                for w in neighbors.into_iter().flatten() {
                    for (tail, head) in [(v, w), (w, v)] {
                        // one in ten roads is one-way
                        if random(10) > 0 {
                            edges.push((tail, head, 1 + random(20) as u32));
                        }
                    }
                }
            }
        }
        let turn = |v: Index, entry: TurnOrder, exit: TurnOrder| {
            let turn_seed = seed ^ (1_000_003 * v as u64 + 101 * entry as u64 + exit as u64);
            match hash(turn_seed, 10) {
                0..5 => TestTurn::Free,
                5..8 => TestTurn::Costs(1 + hash(turn_seed + 7, 10) as Weight),
                _ => TestTurn::Forbidden,
            }
        };
        let mut graph: TestGraph = Graph::from_edges(n, &edges, turn);

        let cell_counts = blocks.iter().map(|b| (side / b) * (side / b)).collect();
        let mut mlp = MultiLevelPartition::new(cell_counts, n);
        for v in 0..n {
            let (r, c) = (v / side, v % side);
            for (level, b) in blocks.iter().enumerate() {
                mlp.set_cell(level, v, r / b * (side / b) + c / b);
            }
        }
        for (v, vertex) in graph.vertices_mut() {
            vertex.pv_ptr = v;
        }
        graph.set_cell_numbers((0..n).map(|v| mlp.cell_number(v)).collect());
        let overlay_graph = OverlayGraph::new(&mut graph, &mlp);
        let metrics = vec![
            Metric::new(&graph, &overlay_graph, Box::new(Length)),
            Metric::new(&graph, &overlay_graph, Box::new(Hops)),
        ];
        (graph, overlay_graph, metrics)
    }

    /// Weight of `path` under `metric`, turning freely at its first and last vertex,
    /// or `None` if two consecutive vertices are not joined by an edge.
    fn path_weight(
        graph: &TestGraph,
        metric: &Metric<NoWeight, TestTurn>,
        path: &[Index],
    ) -> Option<u64> {
        let (s, t) = (*path.first()?, *path.last()?);
        let mut weight = 0;
        let mut entry = None;
        for pair in path.windows(2) {
            let (u, v) = (pair[0], pair[1]);
            let e = (graph.exit_offset(u)..graph.exit_offset(u) + graph.out_degree(u))
                .find(|&e| graph.forward_edge(e).head == v)?;
            let edge = graph.forward_edge(e);
            if let Some(entry) = entry.filter(|_| u != s && u != t) {
                let turn_type = graph.turn_type(u, entry, graph.exit_order(u, e));
                weight += metric.turn_costs(turn_type) as u64;
            }
            weight += metric.edge_weight(&edge.edge.attributes) as u64;
            entry = Some(edge.entry_point);
        }
        Some(weight)
    }

    /// Checks every query from and to the vertices `pairs` against Dijkstra.
    fn assert_matches_dijkstra(
        graph: &TestGraph,
        overlay_graph: &OverlayGraph,
        metrics: &[Metric<NoWeight, TestTurn>],
        pairs: impl Iterator<Item = (Index, Index)>,
    ) -> (Count, Count) {
        let mut crp = CrpQuery::new(graph, overlay_graph, metrics);
        let mut dijkstra = Dijkstra::new(graph, metrics);
        let (mut reachable, mut unreachable) = (0, 0);
        for (s, t) in pairs.filter(|&(s, t)| graph.in_degree(s) > 0 && graph.out_degree(t) > 0) {
            for (metric_id, metric) in metrics.iter().enumerate() {
                let route = crp.vertex_query(s, t, metric_id);
                let shortest = dijkstra.vertex_query(s, t, metric_id);

                assert_eq!(
                    route.path_weight, shortest.path_weight,
                    "from {s} to {t} with metric {metric_id}"
                );
                if shortest.path_weight == MAX_WEIGHT {
                    assert!(route.path.is_empty());
                    unreachable += 1;
                    continue;
                }
                reachable += 1;
                assert_eq!(
                    (route.path.first(), route.path.last()),
                    (Some(&s), Some(&t))
                );
                assert_eq!(
                    path_weight(graph, metric, &route.path),
                    Some(route.path_weight as u64),
                    "path {:?} from {s} to {t} with metric {metric_id}",
                    route.path
                );
            }
        }
        (reachable, unreachable)
    }

    #[test]
    fn finds_the_shortest_route_between_all_vertices_on_one_level() {
        for seed in 0..4 {
            let (graph, overlay_graph, metrics) = grid(8, &[2], seed);
            let n = graph.count_vertices();
            let pairs = (0..n).flat_map(|s| (0..n).map(move |t| (s, t)));

            let (reachable, _) = assert_matches_dijkstra(&graph, &overlay_graph, &metrics, pairs);

            assert!(reachable > n * n, "seed {seed}: only {reachable} reachable");
        }
    }

    #[test]
    fn finds_the_shortest_route_between_all_vertices_on_two_levels() {
        for seed in 0..4 {
            let (graph, overlay_graph, metrics) = grid(8, &[2, 4], seed);
            let n = graph.count_vertices();
            let pairs = (0..n).flat_map(|s| (0..n).map(move |t| (s, t)));

            let (reachable, _) = assert_matches_dijkstra(&graph, &overlay_graph, &metrics, pairs);

            assert!(reachable > n * n, "seed {seed}: only {reachable} reachable");
        }
    }

    #[test]
    fn finds_the_shortest_route_on_three_levels() {
        let (graph, overlay_graph, metrics) = grid(16, &[2, 4, 8], 42);
        let n = graph.count_vertices() as u64;
        let pairs = (0..3000).map(|i| (hash(2 * i, n) as Index, hash(2 * i + 1, n) as Index));

        let (reachable, unreachable) =
            assert_matches_dijkstra(&graph, &overlay_graph, &metrics, pairs);

        assert!(reachable > 3000, "only {reachable} reachable");
        assert!(unreachable > 0, "no unreachable pair");
    }

    #[test]
    fn route_from_a_vertex_to_itself_is_just_that_vertex() {
        let (graph, overlay_graph, metrics) = grid(8, &[2, 4], 0);
        let mut crp = CrpQuery::new(&graph, &overlay_graph, &metrics);
        let v = (0..graph.count_vertices())
            .find(|&v| graph.in_degree(v) > 0 && graph.out_degree(v) > 0)
            .unwrap();

        let route = crp.vertex_query(v, v, 0);

        assert_eq!((route.path, route.path_weight), (vec![v], 0));
    }
}
