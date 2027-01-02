// SPDX-License-Identifier: MIT

//! End-to-end test of CRP: load a map, preprocess it once, then ask for shortest routes.
//!
//! Fixtures in `tests/data/`: `potsdam.osm.bz2` (the map) and `potsdam.256`, `potsdam.32`
//! and `potsdam.4` (its partition into that many cells, computed with METIS). The partition
//! only fits the vertex order of the OSM parser.

use std::fs;
use std::path::PathBuf;

use crp_rs::MAX_WEIGHT;
use crp_rs::encoder::{Decoder, MetisDecoder};
use crp_rs::metric::{DistanceFunction, HopFunction, Metric};
use crp_rs::mlp::MultiLevelPartition;
use crp_rs::overlay::precalculate;
use crp_rs::query::{CrpQuery, Dijkstra, Query};

mod common;
use common::{TimeFunction, parse_osm};

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

/// A user loads the Potsdam map, preprocesses it once and then gets the shortest route
/// between places, by distance, by travel time and by number of road segments.
///
/// The oracle is a plain Dijkstra on the same graph: CRP must find routes exactly as short.
#[test]
fn user_gets_the_shortest_route_between_two_places_in_potsdam() {
    // the user loads the map and its partition
    let mut graph = parse_osm(fixture("potsdam.osm.bz2")).expect("parse the map");
    let layers = ["potsdam.256", "potsdam.32", "potsdam.4"].map(|name| {
        let mut decoder = MetisDecoder::default();
        decoder
            .feed(&fs::read(fixture(name)).expect("read the layer"))
            .expect("decode the layer");
        decoder.finish().expect("decode the layer")
    });
    let mlp = MultiLevelPartition::from_layers(layers).expect("combine the layers");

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

    // routes between roads: from the end of one road to the start of another
    let roads: Vec<(usize, usize, usize)> = graph.edges().collect();
    let mut random_road = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        roads[(state % roads.len() as u64) as usize]
    };
    let road_trips: Vec<(usize, usize)> = (0..200)
        .map(|_| {
            let (_, _, from_road) = random_road();
            let (tail, head, _) = random_road();
            let to_road = graph
                .find_backward_edge(tail, head)
                .expect("every road has a backward edge");
            (from_road, to_road)
        })
        .collect();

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

        for &(from_road, to_road) in &road_trips {
            let route = crp.edge_query(from_road, to_road, metric_id);
            let shortest = dijkstra.edge_query(from_road, to_road, metric_id);
            assert_eq!(
                route.path_weight, shortest.path_weight,
                "{metric}: route from road {from_road} to road {to_road} is not the shortest"
            );
        }
    }
}
