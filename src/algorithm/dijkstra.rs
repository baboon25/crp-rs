use crate::datastructures::{EdgeWeight, Entry, Graph, MinIdQueue};
use crate::{Count, Index, MAX_WEIGHT, TurnCost, VertexIdPair, Weight};

use super::{Query, QueryResult};
use crate::metrics::Metric;

/// Plain Dijkstra on the turn-aware graph. Search states are entry points
/// (backward edge ids), so turn costs can be charged when leaving a vertex.
pub struct Dijkstra<'a, W: EdgeWeight, T: TurnCost> {
    graph: &'a Graph<W, T>,
    metrics: &'a [Metric<W, T>],
    dist: Vec<Weight>,
    /// The query in which `dist` and `parent` of an entry point were last set.
    round: Vec<Count>,
    parent: Vec<VertexIdPair>,
    cur_round: Count,
    /// Entry points by distance, carrying the vertex they enter.
    queue: MinIdQueue<Index>,
}

impl<'a, W: EdgeWeight, T: TurnCost> Dijkstra<'a, W, T> {
    pub fn new(graph: &'a Graph<W, T>, metrics: &'a [Metric<W, T>]) -> Self {
        let edge_count = graph.count_edges();
        Self {
            graph,
            metrics,
            dist: vec![MAX_WEIGHT; edge_count],
            round: vec![0; edge_count],
            parent: vec![VertexIdPair::default(); edge_count],
            cur_round: 0,
            queue: MinIdQueue::new(edge_count),
        }
    }
}

impl<W: EdgeWeight, T: TurnCost> Query for Dijkstra<'_, W, T> {
    /// Shortest path from the head of forward edge `source_edge` to the tail of
    /// backward edge `target_edge`.
    fn edge_query(
        &mut self,
        source_edge: Index,
        target_edge: Index,
        metric_id: Index,
    ) -> QueryResult {
        self.cur_round += 1;
        self.queue.clear();

        let graph = self.graph;
        let metric = &self.metrics[metric_id];

        let source = graph.forward_edge(source_edge);
        let s = source.head;
        let s_id = graph.entry_offset(s) + source.entry_point as Index;
        let t = graph.backward_edge(target_edge).tail;

        self.dist[s_id] = 0;
        self.round[s_id] = self.cur_round;
        self.parent[s_id] = VertexIdPair {
            original_vertex: s,
            id: s_id,
        };
        self.queue.push(s_id, 0, s);

        // (weight, entry point) of the shortest path to `t`
        let mut best: Option<(Weight, Index)> = None;

        while let Some(Entry {
            id: u_id, value: u, ..
        }) = self.queue.pop()
        {
            let dist_u = self.dist[u_id];
            // keys are popped in increasing order, so the first entry point of `t`
            // popped is the end of a shortest path
            if u == t {
                best = Some((dist_u, u_id));
                break;
            }

            let entry_point = graph.entry_order(u, u_id);
            for (edge, _, turn_type) in graph.out_edges_of(u, entry_point) {
                // the source entry point is an arbitrary incoming edge, so turning at `s`
                // (and at `t`, symmetrically) is free
                let turn_costs = if u == s || u == t {
                    0
                } else {
                    metric.turn_costs(turn_type)
                };
                let new_dist = dist_u
                    .saturating_add(turn_costs)
                    .saturating_add(metric.edge_weight(&edge.edge.attributes));
                if new_dist >= MAX_WEIGHT {
                    continue;
                }

                let v = edge.head;
                let v_id = graph.entry_offset(v) + edge.entry_point as Index;
                if self.round[v_id] < self.cur_round || new_dist < self.dist[v_id] {
                    self.dist[v_id] = new_dist;
                    self.round[v_id] = self.cur_round;
                    self.parent[v_id] = VertexIdPair {
                        original_vertex: u,
                        id: u_id,
                    };
                    self.queue.push_or_decrease(v_id, new_dist, v);
                }
            }
        }

        let Some((path_weight, t_id)) = best else {
            return QueryResult {
                path: Vec::new(),
                path_weight: MAX_WEIGHT,
            };
        };

        let mut path = vec![t];
        let mut u_id = t_id;
        while u_id != s_id {
            let parent = &self.parent[u_id];
            path.push(parent.original_vertex);
            u_id = parent.id;
        }
        path.reverse();

        QueryResult { path, path_weight }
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

#[cfg(test)]
mod query_tests {
    use super::*;
    use crate::metrics::{DistanceFunction, HopFunction};

    use crate::TurnOrder;
    use crate::utils::graph_from_edges;

    /// Edge data for tests: cost functions read `EdgeAttributes::length` instead.
    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl EdgeWeight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    /// A turn that is free, has fixed costs or is forbidden.
    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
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

    fn distance_metric(graph: &TestGraph) -> Vec<Metric<NoWeight, TestTurn>> {
        vec![Metric::without_overlay(
            graph,
            Box::new(DistanceFunction {}),
        )]
    }

    /// Deterministic pseudo-random numbers (xorshift64).
    fn xorshift(mut state: u64) -> impl FnMut() -> u64 {
        move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        }
    }

    /// Oracle: shortest distances between all vertices (Floyd-Warshall), without turns.
    fn all_shortest_distances(n: usize, edges: &[(Index, Index, u32)]) -> Vec<Vec<Option<u64>>> {
        let mut dist = vec![vec![None; n]; n];
        for (v, row) in dist.iter_mut().enumerate() {
            row[v] = Some(0);
        }
        for &(tail, head, length) in edges {
            let length = Some(length as u64);
            if dist[tail][head].is_none() || length < dist[tail][head] {
                dist[tail][head] = length;
            }
        }
        for k in 0..n {
            for i in 0..n {
                for j in 0..n {
                    if let (Some(a), Some(b)) = (dist[i][k], dist[k][j]) {
                        if dist[i][j].is_none_or(|d| a + b < d) {
                            dist[i][j] = Some(a + b);
                        }
                    }
                }
            }
        }
        dist
    }

    #[test]
    fn finds_the_shortest_route_on_random_graphs() {
        let mut rnd = xorshift(0x9E37_79B9_7F4A_7C15);
        for _ in 0..50 {
            // with self-loops, parallel edges and unreachable vertices
            let n = 2 + (rnd() % 9) as usize;
            let edges: Vec<_> = (0..rnd() % (3 * n as u64))
                .map(|_| {
                    let tail = (rnd() % n as u64) as usize;
                    let head = (rnd() % n as u64) as usize;
                    (tail, head, 1 + (rnd() % 20) as u32)
                })
                .collect();
            let graph: TestGraph = graph_from_edges(n, &edges, |_, _, _| TestTurn::Free);
            let metrics = distance_metric(&graph);
            let mut dijkstra = Dijkstra::new(&graph, &metrics);
            let shortest = all_shortest_distances(n, &edges);

            for s in (0..n).filter(|&s| graph.in_degree(s) > 0) {
                for t in (0..n).filter(|&t| graph.out_degree(t) > 0) {
                    let route = dijkstra.vertex_query(s, t, 0);

                    let Some(expected) = shortest[s][t] else {
                        assert_eq!(route.path_weight, MAX_WEIGHT, "{s} -> {t} is unreachable");
                        assert!(route.path.is_empty(), "{s} -> {t} is unreachable");
                        continue;
                    };
                    assert_eq!(route.path_weight as u64, expected, "{s} -> {t}: {edges:?}");
                    assert_eq!(route.path.first(), Some(&s));
                    assert_eq!(route.path.last(), Some(&t));
                    // the route follows edges and is as long as its weight
                    let length: u64 = route
                        .path
                        .windows(2)
                        .map(|leg| {
                            edges
                                .iter()
                                .filter(|&&(tail, head, _)| (tail, head) == (leg[0], leg[1]))
                                .map(|&(_, _, length)| length as u64)
                                .min()
                                .unwrap_or_else(|| panic!("{s} -> {t}: no edge {leg:?}"))
                        })
                        .sum();
                    assert_eq!(length, expected, "{s} -> {t}: {:?}", route.path);
                }
            }
        }
    }

    /// Oracle with turns: Bellman-Ford over the edges, where a state is "edge `e` was
    /// just traversed". Turning at `s` and `t` is free, as for `Dijkstra`; entry and
    /// exit points follow the list order, as in `graph_from_edges`.
    fn shortest_distance_with_turns(
        n: usize,
        edges: &[(Index, Index, u32)],
        turn: impl Fn(Index, TurnOrder, TurnOrder) -> TestTurn,
        s: Index,
        t: Index,
    ) -> Option<u64> {
        if s == t {
            return Some(0);
        }
        let rank = |i: usize, at: fn(&(Index, Index, u32)) -> Index| {
            edges[..i].iter().filter(|e| at(e) == at(&edges[i])).count() as TurnOrder
        };
        let entry: Vec<_> = (0..edges.len()).map(|i| rank(i, |e| e.1)).collect();
        let exit: Vec<_> = (0..edges.len()).map(|i| rank(i, |e| e.0)).collect();

        let mut dist: Vec<Option<u64>> = edges
            .iter()
            .map(|&(tail, _, length)| (tail == s).then_some(length as u64))
            .collect();
        for _ in 0..=edges.len() * n {
            let mut changed = false;
            for (e, &(_, via, _)) in edges.iter().enumerate() {
                let Some(dist_e) = dist[e] else { continue };
                for (f, &(tail, _, length)) in edges.iter().enumerate() {
                    if tail != via {
                        continue;
                    }
                    let costs = match turn(via, entry[e], exit[f]) {
                        _ if via == s || via == t => 0,
                        TestTurn::Free => 0,
                        TestTurn::Costs(costs) => costs as u64,
                        TestTurn::Forbidden => continue,
                    };
                    let new_dist = dist_e + costs + length as u64;
                    if dist[f].is_none_or(|d| new_dist < d) {
                        dist[f] = Some(new_dist);
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        (0..edges.len())
            .filter(|&e| edges[e].1 == t)
            .filter_map(|e| dist[e])
            .min()
    }

    #[test]
    fn finds_the_shortest_route_with_turn_costs_on_random_graphs() {
        let mut rnd = xorshift(0x2545_F491_4F6C_DD1D);
        for _ in 0..50 {
            let n = 2 + (rnd() % 7) as usize;
            let edges: Vec<_> = (0..rnd() % (3 * n as u64))
                .map(|_| {
                    let tail = (rnd() % n as u64) as usize;
                    let head = (rnd() % n as u64) as usize;
                    (tail, head, 1 + (rnd() % 20) as u32)
                })
                .collect();
            // half the turns free, the rest costly or forbidden; a turn's type depends
            // only on (vertex, entry, exit), so graph and oracle agree on it
            let seed = rnd();
            let turn = move |v: Index, entry: TurnOrder, exit: TurnOrder| {
                let mut h = xorshift(seed ^ ((v as u64) << 16 | (entry as u64) << 8 | exit as u64));
                match h() % 10 {
                    0..5 => TestTurn::Free,
                    5..8 => TestTurn::Costs(1 + (h() % 10) as Weight),
                    _ => TestTurn::Forbidden,
                }
            };
            let graph: TestGraph = graph_from_edges(n, &edges, turn);
            let metrics = distance_metric(&graph);
            let mut dijkstra = Dijkstra::new(&graph, &metrics);

            for s in (0..n).filter(|&s| graph.in_degree(s) > 0) {
                for t in (0..n).filter(|&t| graph.out_degree(t) > 0) {
                    let route = dijkstra.vertex_query(s, t, 0);
                    let expected = shortest_distance_with_turns(n, &edges, turn, s, t);

                    let Some(expected) = expected else {
                        assert_eq!(route.path_weight, MAX_WEIGHT, "{s} -> {t}: {edges:?}");
                        assert!(route.path.is_empty(), "{s} -> {t} is unreachable");
                        continue;
                    };
                    assert_eq!(route.path_weight as u64, expected, "{s} -> {t}: {edges:?}");
                    assert_eq!(route.path.first(), Some(&s));
                    assert_eq!(route.path.last(), Some(&t));
                }
            }
        }
    }

    /// 0 -> 1 -> 2 is 2 long, the detour 0 -> 3 -> 2 is 4 long. `turn_at_1` is the
    /// turn from 0 -> 1 into 1 -> 2. Edges 4 -> 0 and 2 -> 4 make 0 a valid source
    /// and 2 a valid target.
    fn detour_graph(turn_at_1: TestTurn) -> TestGraph {
        let edges = vec![
            (0, 1, 1),
            (1, 2, 1),
            (0, 3, 2),
            (3, 2, 2),
            (4, 0, 1),
            (2, 4, 1),
        ];
        graph_from_edges(
            5,
            &edges,
            |v, _, _| if v == 1 { turn_at_1 } else { TestTurn::Free },
        )
    }

    fn route(graph: &TestGraph, s: Index, t: Index) -> (Vec<Index>, Weight) {
        let metrics = distance_metric(graph);
        let result = Dijkstra::new(graph, &metrics).vertex_query(s, t, 0);
        (result.path, result.path_weight)
    }

    #[test]
    fn a_forbidden_turn_is_never_taken() {
        assert_eq!(
            route(&detour_graph(TestTurn::Free), 0, 2),
            (vec![0, 1, 2], 2)
        );
        assert_eq!(
            route(&detour_graph(TestTurn::Forbidden), 0, 2),
            (vec![0, 3, 2], 4)
        );
    }

    #[test]
    fn turn_costs_are_part_of_the_route_weight() {
        assert_eq!(
            route(&detour_graph(TestTurn::Costs(1)), 0, 2),
            (vec![0, 1, 2], 3)
        );
        assert_eq!(
            route(&detour_graph(TestTurn::Costs(5)), 0, 2),
            (vec![0, 3, 2], 4)
        );
    }

    #[test]
    fn each_metric_finds_its_own_shortest_route() {
        // 0 -> 1 -> 2 is shorter, 0 -> 2 has fewer edges
        let edges = [(0, 1, 1), (1, 2, 1), (0, 2, 10), (3, 0, 1), (2, 3, 1)];
        let graph: TestGraph = graph_from_edges(4, &edges, |_, _, _| TestTurn::Free);
        let metrics = vec![
            Metric::without_overlay(&graph, Box::new(DistanceFunction {})),
            Metric::without_overlay(&graph, Box::new(HopFunction {})),
        ];
        let mut dijkstra = Dijkstra::new(&graph, &metrics);

        let by_distance = dijkstra.vertex_query(0, 2, 0);
        let by_hops = dijkstra.vertex_query(0, 2, 1);

        assert_eq!(
            (by_distance.path, by_distance.path_weight),
            (vec![0, 1, 2], 2)
        );
        assert_eq!((by_hops.path, by_hops.path_weight), (vec![0, 2], 1));
    }

    #[test]
    fn unreachable_target_has_no_route() {
        let edges = [(0, 1, 1), (1, 0, 1), (2, 3, 1), (3, 2, 1)];
        let graph: TestGraph = graph_from_edges(4, &edges, |_, _, _| TestTurn::Free);
        assert_eq!(route(&graph, 0, 2), (vec![], MAX_WEIGHT));
    }

    #[test]
    fn route_from_a_vertex_to_itself_is_just_that_vertex() {
        let graph = detour_graph(TestTurn::Free);
        assert_eq!(route(&graph, 2, 2), (vec![2], 0));
    }
}
