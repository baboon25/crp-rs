//! End-to-end test of CRP, the way the reference implementation
//! <https://github.com/michaelwegner/CRP> is used: load a map, preprocess it once, then ask
//! for shortest routes.
//!
//! Written test-first against the intended public API, which mirrors the reference
//! implementation. It does not compile until that API exists.
//!
//! Fixtures in `examples/karlsruhe/`: `karlsruhe.osm.bz2` (the map), copied from the
//! reference's `examples/karlsruhe/`, and `karlsruhe.mlp` (its multi-level partition), made
//! with `examples/partition_osm.rs`. The reference's partition fits only the vertex numbering
//! of its own parser.

use std::path::PathBuf;

use crp_rs::algorithm::CrpQuery;
use crp_rs::datastructures::MultiLevelPartition;
use crp_rs::io::parse_osm;
use crp_rs::metrics::{DistanceFunction, HopFunction, Metric, TimeFunction};
use crp_rs::precalculation::precalculate;
use crp_rs::{Dijkstra, MAX_WEIGHT, Query};

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples/karlsruhe")
        .join(name)
}

/// A user loads the Karlsruhe map, preprocesses it once and then gets the shortest route
/// between places, by distance, by travel time and by number of road segments.
///
/// The oracle is a plain Dijkstra on the same graph: CRP must find routes exactly as short.
#[test]
fn user_gets_the_shortest_route_between_two_places_in_karlsruhe() {
    // the user loads the map and its partition
    let mut graph = parse_osm(fixture("karlsruhe.osm.bz2")).expect("parse the map");
    let mlp = MultiLevelPartition::read(fixture("karlsruhe.mlp")).expect("read the partition");

    // preprocesses it once: overlay graph, then one customization per metric
    let overlay = precalculate(&mut graph, &mlp);
    let metric_names = ["distance", "travel time", "road segments"];
    let metrics = vec![
        Metric::new(&graph, &overlay, Box::new(DistanceFunction)),
        Metric::new(&graph, &overlay, Box::new(TimeFunction)),
        Metric::new(&graph, &overlay, Box::new(HopFunction)),
    ];

    // and asks for routes between places on the map
    let mut crp = CrpQuery::new(&graph, &overlay, &metrics);
    let mut dijkstra = Dijkstra::new(&graph, &metrics);

    let places: Vec<usize> = (0..graph.count_vertices())
        .filter(|&v| graph.in_degree(v) > 0 && graph.out_degree(v) > 0)
        .collect();
    assert!(!places.is_empty(), "the map has no place to route between");

    // deterministic pseudo-random pairs of places (xorshift64)
    let mut state: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut random_place = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        places[(state % places.len() as u64) as usize]
    };
    let trips: Vec<(usize, usize)> = (0..200).map(|_| (random_place(), random_place())).collect();

    for (metric_id, metric) in metric_names.iter().enumerate() {
        for &(from, to) in &trips {
            let route = crp.vertex_query(from, to, metric_id);
            let shortest = dijkstra.vertex_query(from, to, metric_id);

            assert_eq!(
                route.path_weight, shortest.path_weight,
                "{metric}: route {from} -> {to} is not the shortest"
            );

            if route.path_weight == MAX_WEIGHT {
                assert!(
                    route.path.is_empty(),
                    "{metric}: {from} -> {to} is unreachable, but has a route"
                );
                continue;
            }
            assert_eq!(
                route.path.first(),
                Some(&from),
                "{metric}: route {from} -> {to} starts elsewhere"
            );
            assert_eq!(
                route.path.last(),
                Some(&to),
                "{metric}: route {from} -> {to} ends elsewhere"
            );
            for leg in route.path.windows(2) {
                assert!(
                    graph.has_edge(leg[0], leg[1]),
                    "{metric}: route {from} -> {to} uses a road {} -> {} that does not exist",
                    leg[0],
                    leg[1]
                );
            }
        }
    }
}
