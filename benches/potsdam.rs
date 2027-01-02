// SPDX-License-Identifier: MIT

//! CPU instructions CRP needs on the Potsdam map: to preprocess the graph, to prepare a
//! metric and to answer queries. Loading the map is not counted.
//!
//! Needs Linux, Valgrind and `gungraun-runner`. CI compares the counts with `main`.

use std::fs;
use std::hint::black_box;
use std::path::PathBuf;

use crp_rs::encoder::{Decoder, MetisDecoder};
use crp_rs::metric::{DistanceFunction, Metric};
use crp_rs::mlp::MultiLevelPartition;
use crp_rs::overlay::{OverlayGraph, precalculate};
use crp_rs::query::{CrpQuery, Query, QueryResult};
use gungraun::prelude::*;

#[path = "../tests/common/mod.rs"]
mod common;
use common::{OsmEdge, OsmGraph, TurnType, parse_osm};

type OsmMetric = Metric<OsmEdge, TurnType>;
type OsmQuery = CrpQuery<'static, OsmEdge, TurnType>;

const TRIP_COUNT: usize = 200;

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

fn map() -> (OsmGraph, MultiLevelPartition) {
    let graph = parse_osm(fixture("potsdam.osm.bz2")).expect("parse the map");
    let layers = ["potsdam.256", "potsdam.32", "potsdam.4"].map(|name| {
        let mut decoder = MetisDecoder::default();
        decoder
            .feed(&fs::read(fixture(name)).expect("read the layer"))
            .expect("decode the layer");
        decoder.finish().expect("decode the layer")
    });
    let mlp = MultiLevelPartition::from_layers(layers).expect("combine the layers");
    (graph, mlp)
}

fn preprocessed_map() -> (OsmGraph, OverlayGraph) {
    let (mut graph, mlp) = map();
    let overlay = precalculate(&mut graph, &mlp);
    (graph, overlay)
}

/// A query object and random pairs of places, the same ones on every run.
fn trips() -> (OsmQuery, Vec<(usize, usize)>) {
    let (graph, overlay) = preprocessed_map();
    let metrics = vec![Metric::new(&graph, &overlay, Box::new(DistanceFunction))];
    // the query borrows all three, and the process ends after the benchmark anyway
    let (graph, overlay) = (&*Box::leak(Box::new(graph)), &*Box::leak(Box::new(overlay)));
    let query = CrpQuery::new(graph, overlay, metrics.leak());

    let places: Vec<usize> = (0..graph.count_vertices())
        .filter(|&v| graph.in_degree(v) > 0 && graph.out_degree(v) > 0)
        .collect();
    let mut state: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut random_place = || {
        // xorshift64
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        places[(state % places.len() as u64) as usize]
    };
    let trips = (0..TRIP_COUNT)
        .map(|_| (random_place(), random_place()))
        .collect();
    (query, trips)
}

// The benchmarks return what they build or use, so that dropping it is not counted.

#[library_benchmark]
#[bench::potsdam(setup = map)]
fn preprocess((mut graph, mlp): (OsmGraph, MultiLevelPartition)) -> (OsmGraph, OverlayGraph) {
    let overlay = precalculate(black_box(&mut graph), black_box(&mlp));
    (graph, overlay)
}

#[library_benchmark]
#[bench::potsdam(setup = preprocessed_map)]
fn prepare_metric(
    (graph, overlay): (OsmGraph, OverlayGraph),
) -> (OsmMetric, OsmGraph, OverlayGraph) {
    let metric = Metric::new(
        black_box(&graph),
        black_box(&overlay),
        Box::new(DistanceFunction),
    );
    (metric, graph, overlay)
}

#[library_benchmark]
#[bench::potsdam(setup = trips)]
fn queries(
    (mut query, trips): (OsmQuery, Vec<(usize, usize)>),
) -> (Vec<QueryResult>, OsmQuery, Vec<(usize, usize)>) {
    let results = trips
        .iter()
        .map(|&(from, to)| query.vertex_query(black_box(from), black_box(to), 0))
        .collect();
    (results, query, trips)
}

library_benchmark_group!(
    name = potsdam,
    benchmarks = [preprocess, prepare_metric, queries]
);

main!(library_benchmark_groups = potsdam);
