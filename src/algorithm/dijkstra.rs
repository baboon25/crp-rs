use crate::datastructures::{Graph, EdgeWeight};
use crate::{Count, INVALID_ID, Index, MAX_WEIGHT, TurnCost, VertexIdPair, Weight};

use super::{Query, QueryResult};

/// Plain Dijkstra on the turn-aware graph. Search states are entry points
/// (backward edge ids), so turn costs can be charged when leaving a vertex.
pub struct Dijkstra<'a, W: EdgeWeight, T> {
    graph: &'a Graph<W, T>,
    metrics: &'a [Metric],
    dist: Vec<Weight>,
    /// The query in which `dist` and `parent` of an entry point were last set.
    round: Vec<Count>,
    parent: Vec<VertexIdPair>,
    cur_round: Count,
    /// Entry points by distance, carrying the vertex they enter.
    queue: MinIdQueue<Index>,
}

impl<'a, W: EdgeWeight, T> Dijkstra<'a, W, T> {
    pub fn new(graph: &'a Graph<W, T>, metrics: &'a [Metric]) -> Self {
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

impl<W: EdgeWeight, T> Query for Dijkstra<'_, W, T> {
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

        // (weight, entry point) of the best path to `t` found so far
        let mut best: Option<(Weight, Index)> = None;

        while let Some(Entry {
            id: u_id, value: u, ..
        }) = self.queue.pop()
        {
            let dist_u = self.dist[u_id];
            if best.is_some_and(|(weight, _)| dist_u > weight) {
                break;
            }
            if u == t && best.is_none_or(|(weight, _)| dist_u < weight) {
                best = Some((dist_u, u_id));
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

        let into_source = graph.backward_edge(graph.entry_offset(source));
        let source_edge = graph.exit_offset(into_source.tail) + into_source.exit_point as Index;

        let out_of_target = graph.forward_edge(graph.exit_offset(target));
        let target_edge =
            graph.entry_offset(out_of_target.head) + out_of_target.entry_point as Index;

        self.edge_query(source_edge, target_edge, metric_id)
    }
}

/// An element of a [`MinIdQueue`]: an id, its key and an optional payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry<V = ()> {
    pub id: usize,
    pub key: Weight,
    pub value: V,
}

/// A 4-ary min-heap over the ids `0..id_count`, ordered by key.
///
/// Each id is queued at most once, and its key can be changed in place.
/// `V` is a payload carried with each entry (`()` if none is needed).
#[derive(Debug, Clone, Default)]
pub struct MinIdQueue<V = ()> {
    /// Position of each id in `heap`, or `INVALID_ID` if the id is not queued.
    id_pos: Vec<u32>,
    heap: Vec<Entry<V>>,
}

impl<V> MinIdQueue<V> {
    const TREE_ARITY: usize = 4;

    pub fn new(id_count: usize) -> Self {
        debug_assert!(
            id_count < INVALID_ID as usize,
            "too many ids for u32 positions"
        );
        Self {
            id_pos: vec![INVALID_ID; id_count],
            heap: Vec::with_capacity(id_count),
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.heap.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.heap.len()
    }

    #[inline]
    pub fn id_count(&self) -> usize {
        self.id_pos.len()
    }

    #[inline]
    pub fn contains(&self, id: usize) -> bool {
        self.id_pos[id] != INVALID_ID
    }

    /// Current key of `id`, or `None` if it is not queued.
    pub fn key(&self, id: usize) -> Option<Weight> {
        self.position(id).map(|pos| self.heap[pos].key)
    }

    /// Smallest entry, without removing it.
    pub fn peek(&self) -> Option<&Entry<V>> {
        self.heap.first()
    }

    /// Smallest key, or `None` if the queue is empty.
    pub fn peek_key(&self) -> Option<Weight> {
        self.heap.first().map(|e| e.key)
    }

    /// Removes and returns the smallest entry.
    pub fn pop(&mut self) -> Option<Entry<V>> {
        if self.heap.is_empty() {
            return None;
        }
        let top = self.heap.swap_remove(0);
        self.id_pos[top.id] = INVALID_ID;
        if let Some(first) = self.heap.first() {
            self.id_pos[first.id] = 0;
            self.move_down(0);
        }
        Some(top)
    }

    /// Inserts `id` with `key` and `value`. `id` must not be queued yet.
    pub fn push(&mut self, id: usize, key: Weight, value: V) {
        debug_assert!(!self.contains(id), "id {id} is already queued");
        let pos = self.heap.len();
        self.id_pos[id] = pos as u32;
        self.heap.push(Entry { id, key, value });
        self.move_up(pos);
    }

    /// Inserts `id`, or lowers its key if it is already queued.
    ///
    /// When `id` is queued already, its key is lowered only if `key` is smaller,
    /// and `value` replaces the old payload only in that case.
    /// Returns whether the queue changed.
    pub fn push_or_decrease(&mut self, id: usize, key: Weight, value: V) -> bool {
        match self.position(id) {
            None => {
                self.push(id, key, value);
                true
            }
            Some(pos) if key < self.heap[pos].key => {
                self.heap[pos].key = key;
                self.heap[pos].value = value;
                self.move_up(pos);
                true
            }
            Some(_) => false,
        }
    }

    /// Lowers the key of a queued `id` if `key` is smaller. Returns whether it changed.
    pub fn decrease_key(&mut self, id: usize, key: Weight) -> bool {
        let pos = self.position(id).expect("id is not queued");
        if key < self.heap[pos].key {
            self.heap[pos].key = key;
            self.move_up(pos);
            true
        } else {
            false
        }
    }

    /// Raises the key of a queued `id` if `key` is larger. Returns whether it changed.
    pub fn increase_key(&mut self, id: usize, key: Weight) -> bool {
        let pos = self.position(id).expect("id is not queued");
        if key > self.heap[pos].key {
            self.heap[pos].key = key;
            self.move_down(pos);
            true
        } else {
            false
        }
    }

    /// Removes all entries.
    pub fn clear(&mut self) {
        for e in &self.heap {
            self.id_pos[e.id] = INVALID_ID;
        }
        self.heap.clear();
    }

    #[inline]
    fn position(&self, id: usize) -> Option<usize> {
        match self.id_pos[id] {
            INVALID_ID => None,
            pos => Some(pos as usize),
        }
    }

    /// Swaps two heap entries and keeps `id_pos` in sync.
    #[inline]
    fn swap_entries(&mut self, a: usize, b: usize) {
        self.heap.swap(a, b);
        self.id_pos[self.heap[a].id] = a as u32;
        self.id_pos[self.heap[b].id] = b as u32;
    }

    fn move_up(&mut self, mut pos: usize) {
        while pos != 0 {
            let parent = (pos - 1) / Self::TREE_ARITY;
            if self.heap[parent].key <= self.heap[pos].key {
                return;
            }
            self.swap_entries(pos, parent);
            pos = parent;
        }
    }

    fn move_down(&mut self, mut pos: usize) {
        loop {
            let first_child = Self::TREE_ARITY * pos + 1;
            if first_child >= self.heap.len() {
                return;
            }
            let last_child = (first_child + Self::TREE_ARITY).min(self.heap.len());
            let smallest = (first_child + 1..last_child).fold(first_child, |min, c| {
                if self.heap[c].key < self.heap[min].key {
                    c
                } else {
                    min
                }
            });
            if self.heap[smallest].key >= self.heap[pos].key {
                return;
            }
            self.swap_entries(pos, smallest);
            pos = smallest;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic pseudo-random numbers (xorshift64).
    fn xorshift(mut state: u64) -> impl FnMut() -> u64 {
        move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        }
    }

    /// Pops everything, as (id, key, value).
    fn drain<V>(queue: &mut MinIdQueue<V>) -> Vec<(usize, Weight, V)> {
        std::iter::from_fn(|| queue.pop())
            .map(|e| (e.id, e.key, e.value))
            .collect()
    }

    #[test]
    fn empty_queue_has_nothing_to_pop() {
        let mut queue = MinIdQueue::<()>::new(4);
        assert_eq!(queue.peek(), None);
        assert_eq!(queue.peek_key(), None);
        assert_eq!(queue.pop(), None);
        assert_eq!(queue.key(0), None);
    }

    #[test]
    fn pops_entries_in_key_order() {
        // enough ids for several levels of the 4-ary heap
        let n = 200;
        let mut rnd = xorshift(0x9E37_79B9_7F4A_7C15);
        let mut queue = MinIdQueue::new(n);
        let mut expected = Vec::new();
        for id in 0..n {
            let key = (rnd() % 50) as Weight; // with duplicate keys
            queue.push(id, key, id * 10);
            expected.push((key, id));
        }

        let popped = drain(&mut queue);

        expected.sort();
        let popped_keys: Vec<_> = popped.iter().map(|&(_, key, _)| key).collect();
        let expected_keys: Vec<_> = expected.iter().map(|&(key, _)| key).collect();
        assert_eq!(popped_keys, expected_keys);
        // every id comes out once, with the key and value it was pushed with
        let mut ids: Vec<_> = popped.iter().map(|&(id, _, _)| id).collect();
        ids.sort();
        assert_eq!(ids, (0..n).collect::<Vec<_>>());
        for (id, key, value) in popped {
            assert_eq!(
                expected[expected.iter().position(|&(_, i)| i == id).unwrap()].0,
                key
            );
            assert_eq!(value, id * 10);
        }
    }

    #[test]
    fn matches_a_sorted_model_under_mixed_operations() {
        let n = 64;
        let mut rnd = xorshift(42);
        let mut queue = MinIdQueue::<()>::new(n);
        let mut model: Vec<Option<Weight>> = vec![None; n];

        for _ in 0..5_000 {
            let id = (rnd() % n as u64) as usize;
            let key = (rnd() % 1_000) as Weight;
            match rnd() % 4 {
                0 | 1 => {
                    queue.push_or_decrease(id, key, ());
                    if model[id].is_none_or(|old| key < old) {
                        model[id] = Some(key);
                    }
                }
                2 => match queue.pop() {
                    Some(entry) => {
                        let min = model.iter().flatten().min().copied();
                        assert_eq!(Some(entry.key), min, "popped a key that is not the minimum");
                        assert_eq!(model[entry.id], Some(entry.key));
                        model[entry.id] = None;
                    }
                    None => assert!(model.iter().all(Option::is_none)),
                },
                _ => {
                    if queue.contains(id) {
                        queue.increase_key(id, key);
                        model[id] = model[id].max(Some(key));
                    }
                }
            }
            for i in 0..n {
                assert_eq!(queue.key(i), model[i]);
            }
        }
    }

    #[test]
    fn decrease_key_moves_an_entry_to_the_front() {
        let mut queue = MinIdQueue::new(10);
        for id in 0..10 {
            queue.push(id, 100 + id as Weight, ());
        }

        assert!(queue.decrease_key(9, 1));

        assert_eq!(queue.peek().map(|e| (e.id, e.key)), Some((9, 1)));
    }

    #[test]
    fn decrease_key_ignores_a_larger_key() {
        let mut queue = MinIdQueue::new(2);
        queue.push(0, 5, ());

        assert!(!queue.decrease_key(0, 7));
        assert!(!queue.decrease_key(0, 5));

        assert_eq!(queue.key(0), Some(5));
    }

    #[test]
    fn increase_key_moves_an_entry_to_the_back() {
        let mut queue = MinIdQueue::new(10);
        for id in 0..10 {
            queue.push(id, id as Weight, ());
        }

        assert!(queue.increase_key(0, 1_000));
        assert!(!queue.increase_key(1, 0));

        let order: Vec<_> = drain(&mut queue).into_iter().map(|(id, _, _)| id).collect();
        assert_eq!(order, vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 0]);
    }

    #[test]
    fn push_or_decrease_keeps_the_smaller_key_and_its_value() {
        let mut queue = MinIdQueue::new(1);

        assert!(queue.push_or_decrease(0, 10, "first"));
        assert!(!queue.push_or_decrease(0, 20, "worse"));
        assert!(queue.push_or_decrease(0, 5, "better"));

        assert_eq!(drain(&mut queue), vec![(0, 5, "better")]);
    }

    #[test]
    fn cleared_queue_can_be_reused() {
        let mut queue = MinIdQueue::new(8);
        for id in 0..8 {
            queue.push(id, id as Weight, ());
        }

        queue.clear();

        assert!(queue.is_empty());
        assert!((0..8).all(|id| !queue.contains(id)));
        queue.push(3, 1, ()); // panics in debug builds if 3 were still marked as queued
        assert_eq!(drain(&mut queue), vec![(3, 1, ())]);
    }

    #[test]
    #[should_panic(expected = "id is not queued")]
    fn decrease_key_of_an_unqueued_id_panics() {
        let mut queue = MinIdQueue::<()>::new(2);
        queue.decrease_key(1, 0);
    }
}

#[cfg(test)]
mod query_tests {
    use super::*;
    use crate::metrics::{DistanceFunction, HopFunction};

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
