//! Partitions an OSM map by coordinates and writes the partition, the way the fixture
//! `examples/karlsruhe/karlsruhe.mlp` was made:
//!
//! ```sh
//! cargo run --release --example partition_osm -- \
//!     examples/karlsruhe/karlsruhe.osm.bz2 examples/karlsruhe/karlsruhe.mlp 256 32 4
//! ```

use std::env;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    let cell_counts: Option<Vec<usize>> = args.get(3..).map(|counts| {
        counts
            .iter()
            .filter_map(|count| count.parse().ok())
            .collect()
    });
    let (Some(map), Some(output), Some(cell_counts)) = (args.get(1), args.get(2), cell_counts)
    else {
        eprintln!(
            "usage: {} MAP.osm.bz2 OUTPUT.mlp CELLS_PER_LEVEL...",
            args[0]
        );
        return ExitCode::FAILURE;
    };
    if cell_counts.is_empty() || cell_counts.len() != args.len() - 3 {
        eprintln!("cell counts must be numbers, finest level first");
        return ExitCode::FAILURE;
    }

    let result = crp_rs::parse_osm(map)
        .and_then(|graph| crp_rs::partition_by_coordinates(&graph, &cell_counts).write(output));
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
