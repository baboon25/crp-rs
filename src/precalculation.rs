// SPDX-License-Identifier: MIT

use std::collections::HashMap;

use crate::datastructures::{EdgeWeight, Graph, GraphBuilder, OverlayGraph};
use crate::{Index, PV, mlp::MultiLevelPartition};

/// Prepares `graph` for queries on the partition `mlp`, which must have a cell for every
/// vertex of `graph`, and returns its overlay graph.
///
/// Gives every vertex its cell number and renumbers the vertices so that the vertices of
/// each cell are consecutive: the cells follow each other in the order of their first
/// vertex, and the vertices of a cell keep their previous order. Vertex ids and edge
/// positions from before this call no longer apply to `graph`; `mlp` keeps the previous
/// vertex ids.
pub fn precalculate<W: EdgeWeight + Default, T: Default>(
    graph: &mut Graph<W, T>,
    mlp: &MultiLevelPartition,
) -> OverlayGraph {
    assert_eq!(
        mlp.vertex_count(),
        graph.count_vertices(),
        "the partition is for a different graph"
    );
    build_cell_numbers(graph, mlp);
    sort_vertices_by_cell_number(graph);
    OverlayGraph::new(graph, mlp)
}

/// Stores every distinct cell number of `mlp` once in `graph`, in the order of their
/// first vertex, and points every vertex to its own.
fn build_cell_numbers<W: EdgeWeight, T>(graph: &mut Graph<W, T>, mlp: &MultiLevelPartition) {
    let mut cell_numbers: Vec<PV> = Vec::new();
    let mut index_of: HashMap<PV, Index> = HashMap::new();
    for (u, vertex) in graph.vertices_mut() {
        vertex.pv_ptr = *index_of.entry(mlp.cell_number(u)).or_insert_with(|| {
            cell_numbers.push(mlp.cell_number(u));
            cell_numbers.len() - 1
        });
    }
    graph.set_cell_numbers(cell_numbers);
}

/// Renumbers the vertices as described in [`precalculate`] and stores where the edges of
/// each cell start and how many edges a cell has at most.
fn sort_vertices_by_cell_number<W: EdgeWeight, T>(graph: &mut Graph<W, T>) {
    let n = graph.count_vertices();
    let mut builder = GraphBuilder::from(std::mem::take(graph));
    let cell_count = builder.cell_numbers.len();

    // counting sort by cell: the old ids in their new order
    let mut cell_start = vec![0; cell_count + 1];
    for vertex in &builder.vertices[..n] {
        cell_start[vertex.pv_ptr + 1] += 1;
    }
    for c in 0..cell_count {
        cell_start[c + 1] += cell_start[c];
    }
    let mut order = vec![0; n];
    let mut next = cell_start.clone();
    for (u, vertex) in builder.vertices[..n].iter().enumerate() {
        order[next[vertex.pv_ptr]] = u;
        next[vertex.pv_ptr] += 1;
    }
    let mut new_id = vec![0; n];
    for (v, &u) in order.iter().enumerate() {
        new_id[u] = v;
    }

    let first_out: Vec<Index> = builder.vertices.iter().map(|v| v.first_out).collect();
    let first_in: Vec<Index> = builder.vertices.iter().map(|v| v.first_in).collect();
    let (mut forward_edges, new_first_out) = regroup(
        std::mem::take(&mut builder.forward_edges),
        &first_out,
        &order,
    );
    let (mut backward_edges, new_first_in) = regroup(
        std::mem::take(&mut builder.backward_edges),
        &first_in,
        &order,
    );
    for edge in &mut forward_edges {
        edge.head = new_id[edge.head];
    }
    for edge in &mut backward_edges {
        edge.tail = new_id[edge.tail];
    }
    builder.forward_edges = forward_edges;
    builder.backward_edges = backward_edges;

    // the sentinel stays last and keeps its offsets
    let old_vertices = builder.vertices[..n].to_vec();
    for (v, &u) in order.iter().enumerate() {
        builder.vertices[v] = old_vertices[u];
        builder.vertices[v].first_out = new_first_out[v];
        builder.vertices[v].first_in = new_first_in[v];
    }

    builder.forward_edge_cell_offset = cell_start[..cell_count]
        .iter()
        .map(|&v| new_first_out[v])
        .collect();
    builder.backward_edge_cell_offset = cell_start[..cell_count]
        .iter()
        .map(|&v| new_first_in[v])
        .collect();
    builder.max_edges_in_cell = cell_start
        .windows(2)
        .map(|cell| {
            let forward = new_first_out[cell[1]] - new_first_out[cell[0]];
            let backward = new_first_in[cell[1]] - new_first_in[cell[0]];
            forward.max(backward)
        })
        .max()
        .unwrap_or_default();

    *graph = builder.build();
}

/// Arranges `edges`, where the edges of vertex `u` are `edges[first[u]..first[u + 1]]`,
/// so that the edges of `order[v]` come `v`-th, keeping their order at the vertex.
/// Returns them with the new `first`, including the end.
fn regroup<E>(edges: Vec<E>, first: &[Index], order: &[Index]) -> (Vec<E>, Vec<Index>) {
    let mut slots: Vec<Option<E>> = edges.into_iter().map(Some).collect();
    let mut regrouped = Vec::with_capacity(slots.len());
    let mut new_first = Vec::with_capacity(order.len() + 1);
    for &u in order {
        new_first.push(regrouped.len());
        regrouped.extend(
            slots[first[u]..first[u + 1]]
                .iter_mut()
                .map(|e| e.take().unwrap()),
        );
    }
    new_first.push(regrouped.len());
    (regrouped, new_first)
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;
    use crate::algorithm::{CrpQuery, Dijkstra, Query};
    use crate::metrics::{DistanceFunction, Metric, TurnCost};
    use crate::{MAX_WEIGHT, TurnOrder, Weight};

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

    type TestGraph = Graph<NoWeight, TestTurn>;

    const SIDE: usize = 8;
    const N: usize = SIDE * SIDE;

    /// Deterministic pseudo-random numbers in `0..bound`, from `seed`.
    fn hash(seed: u64, bound: u64) -> u64 {
        let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
        x ^= x >> 31;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 29;
        x % bound
    }

    /// A grid of roads with random lengths, some of them one-way, and random turns (free,
    /// with costs or forbidden), numbered row by row.
    fn grid() -> TestGraph {
        let mut edges = Vec::new();
        let mut next = 0;
        let mut random = |bound| {
            next += 1;
            hash(next, bound)
        };
        for r in 0..SIDE {
            for c in 0..SIDE {
                let v = r * SIDE + c;
                let neighbors = [
                    (c + 1 < SIDE).then(|| v + 1),
                    (r + 1 < SIDE).then(|| v + SIDE),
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
            let seed = 1_000_003 * v as u64 + 101 * entry as u64 + exit as u64;
            match hash(seed, 10) {
                0..5 => TestTurn::Free,
                5..8 => TestTurn::Costs(1 + hash(seed + 7, 10) as Weight),
                _ => TestTurn::Forbidden,
            }
        };
        Graph::from_edges(N, &edges, turn)
    }

    /// Blocks of 2 x 2 vertices on level 1 and 4 x 4 on level 2, so the vertices of a cell
    /// are not consecutive in the grid. Cells are numbered backwards, so the order of their
    /// first vertices is not the order of their cell numbers.
    fn partition() -> MultiLevelPartition {
        let blocks = [2, 4];
        let cell_counts: Vec<_> = blocks.iter().map(|b| (SIDE / b) * (SIDE / b)).collect();
        let mut mlp = MultiLevelPartition::new(cell_counts.clone(), N);
        for v in 0..N {
            let (r, c) = (v / SIDE, v % SIDE);
            for (level, b) in blocks.iter().enumerate() {
                let cell = r / b * (SIDE / b) + c / b;
                mlp.set_cell(level, v, cell_counts[level] - 1 - cell);
            }
        }
        mlp
    }

    /// The id every vertex gets: cells in the order of their first vertex, vertices of a
    /// cell in their previous order.
    fn new_ids(mlp: &MultiLevelPartition) -> Vec<Index> {
        let mut cells: Vec<PV> = Vec::new();
        for v in 0..mlp.vertex_count() {
            if !cells.contains(&mlp.cell_number(v)) {
                cells.push(mlp.cell_number(v));
            }
        }
        let mut new_id = vec![0; mlp.vertex_count()];
        let order = cells
            .iter()
            .flat_map(|&cell| (0..mlp.vertex_count()).filter(move |&v| mlp.cell_number(v) == cell));
        for (v, u) in order.enumerate() {
            new_id[u] = v;
        }
        new_id
    }

    fn distance_metric(graph: &TestGraph) -> Vec<Metric<NoWeight, TestTurn>> {
        vec![Metric::without_overlay(
            graph,
            Box::new(DistanceFunction {}),
        )]
    }

    /// Checks that `query` on the precalculated graph finds, between every pair of vertices,
    /// a route as short as Dijkstra on the graph before. Returns how many pairs are
    /// reachable.
    fn assert_distances_match_before(
        before: &TestGraph,
        after: &TestGraph,
        new_id: &[Index],
        query: &mut dyn Query,
    ) -> usize {
        let metrics = distance_metric(before);
        let mut dijkstra = Dijkstra::new(before, &metrics);
        let mut reachable = 0;
        for s in (0..N).filter(|&s| before.in_degree(s) > 0) {
            for t in (0..N).filter(|&t| before.out_degree(t) > 0) {
                let expected = dijkstra.vertex_query(s, t, 0).path_weight;
                let (new_s, new_t) = (new_id[s], new_id[t]);
                assert!(after.in_degree(new_s) > 0 && after.out_degree(new_t) > 0);

                let actual = query.vertex_query(new_s, new_t, 0).path_weight;

                assert_eq!(actual, expected, "from {s} to {t}");
                reachable += usize::from(expected != MAX_WEIGHT);
            }
        }
        reachable
    }

    #[test]
    fn vertices_of_each_cell_are_consecutive() {
        let mlp = partition();
        let mut graph = grid();

        precalculate(&mut graph, &mlp);

        let mut finished = HashSet::new();
        for v in 1..N {
            let (previous, cell) = (graph.cell_number(v - 1), graph.cell_number(v));
            if previous != cell {
                assert!(finished.insert(previous), "cell {previous} ends twice");
                assert!(!finished.contains(&cell), "cell {cell} starts twice");
            }
        }
        let mut cells: Vec<PV> = (0..N).map(|v| graph.cell_number(v)).collect();
        let mut expected: Vec<PV> = (0..N).map(|v| mlp.cell_number(v)).collect();
        cells.sort_unstable();
        expected.sort_unstable();
        assert_eq!(cells, expected);
    }

    #[test]
    fn renumbered_graph_has_the_same_distances_with_turns() {
        let mlp = partition();
        let before = grid();
        let mut after = grid();
        let new_id = new_ids(&mlp);

        precalculate(&mut after, &mlp);

        for (v, &new_v) in new_id.iter().enumerate() {
            assert_eq!(after.cell_number(new_v), mlp.cell_number(v), "cell of {v}");
        }
        let metrics = distance_metric(&after);
        let mut dijkstra = Dijkstra::new(&after, &metrics);
        let reachable = assert_distances_match_before(&before, &after, &new_id, &mut dijkstra);
        assert!(reachable > N * N / 2, "only {reachable} reachable");
    }

    #[test]
    fn overlay_finds_the_shortest_routes_of_the_graph_before() {
        let mlp = partition();
        let before = grid();
        let mut after = grid();

        let overlay_graph = precalculate(&mut after, &mlp);

        assert!(overlay_graph.count_vertices_in_level(2) > 0);
        let metrics = vec![Metric::new(
            &after,
            &overlay_graph,
            Box::new(DistanceFunction {}),
        )];
        let mut crp = CrpQuery::new(&after, &overlay_graph, &metrics);
        let reachable = assert_distances_match_before(&before, &after, &new_ids(&mlp), &mut crp);
        assert!(reachable > N * N / 2, "only {reachable} reachable");
    }

    #[test]
    fn cells_know_where_their_edges_start() {
        let mlp = partition();
        let mut graph = grid();

        precalculate(&mut graph, &mlp);

        for v in 0..N {
            let cell = graph.cell_number(v);
            let first = (0..N).find(|&w| graph.cell_number(w) == cell).unwrap();
            assert_eq!(graph.forward_edge_cell_offset(v), graph.exit_offset(first));
            assert_eq!(
                graph.backward_edge_cell_offset(v),
                graph.entry_offset(first)
            );
        }
    }

    #[test]
    fn most_edges_of_a_cell_counts_outgoing_and_incoming_edges() {
        // every vertex in a cell of its own; vertex 0 has three incoming edges and one
        // outgoing edge, or the other way round
        let edges = [(1, 0, 1), (2, 0, 1), (3, 0, 1), (0, 1, 1)];
        let mut mlp = MultiLevelPartition::new(vec![4], 4);
        for v in 0..4 {
            mlp.set_cell(0, v, v);
        }
        for reversed in [false, true] {
            let edges = edges.map(|(tail, head, length)| match reversed {
                false => (tail, head, length),
                true => (head, tail, length),
            });
            let mut graph: TestGraph = Graph::from_edges(4, &edges, |_, _, _| TestTurn::Free);

            precalculate(&mut graph, &mlp);

            assert_eq!(graph.max_edges_in_cell(), 3, "reversed: {reversed}");
        }
    }

    #[test]
    #[should_panic(expected = "the partition is for a different graph")]
    fn partition_for_another_graph_is_rejected() {
        let mut graph = grid();
        precalculate(&mut graph, &MultiLevelPartition::new(vec![2], N - 1));
    }
}
