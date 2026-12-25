//! Prepares a graph for CRP queries, following the reference implementation's
//! `precalculation/Precalculation.cpp`.

use std::collections::HashMap;

use crate::datastructures::{EdgeWeight, Graph, MultiLevelPartition, OverlayGraph};
use crate::{Index, PV};

/// Builds the overlay graph of `graph` for the partition `mlp`, which must have a cell
/// for every vertex of `graph`.
///
/// Gives every vertex its cell number and renumbers the vertices so that each cell's
/// vertices are consecutive. Vertex ids from before this call no longer apply.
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
    graph.sort_vertices_by_cell_number();
    OverlayGraph::new(graph, mlp)
}

/// Stores every distinct cell number of `mlp` once in `graph` and points every vertex
/// to its own.
fn build_cell_numbers<W: EdgeWeight, T>(graph: &mut Graph<W, T>, mlp: &MultiLevelPartition) {
    let mut cell_numbers: Vec<PV> = Vec::new();
    let mut index_of: HashMap<PV, Index> = HashMap::new();
    for (u, vertex) in graph.vertices_mut() {
        let cell_number = mlp.cell_number(u);
        vertex.pv_ptr = *index_of.entry(cell_number).or_insert_with(|| {
            cell_numbers.push(cell_number);
            cell_numbers.len() - 1
        });
    }
    graph.set_cell_numbers(cell_numbers);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::utils::graph_from_edges;

    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl EdgeWeight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    /// Two levels: 4 cells, paired into 2. Vertices alternate between cells, so sorting
    /// moves every vertex.
    fn partition(n: usize) -> MultiLevelPartition {
        let mut mlp = MultiLevelPartition::new(vec![4, 2], n);
        for v in 0..n {
            mlp.set_cell(0, v, v % 4);
            mlp.set_cell(1, v, v % 4 / 2);
        }
        mlp
    }

    /// A ring in both directions, plus chords.
    fn edges(n: usize) -> Vec<(Index, Index, u32)> {
        let mut edges = Vec::new();
        for v in 0..n {
            edges.push((v, (v + 1) % n, 1));
            edges.push(((v + 1) % n, v, 1));
            edges.push((v, (v + 3) % n, 2));
        }
        edges
    }

    #[test]
    fn every_cell_boundary_edge_gets_two_overlay_vertices() {
        let n = 12;
        let mlp = partition(n);
        let boundary_edges = edges(n)
            .iter()
            .filter(|&&(u, v, _)| mlp.cell_number(u) != mlp.cell_number(v))
            .count();
        let mut graph = graph_from_edges::<NoWeight, (), _, _>(n, &edges(n), |_, _, _| ());

        let overlay = precalculate(&mut graph, &mlp);

        assert!(boundary_edges > 0);
        assert_eq!(overlay.count_vertices(), 2 * boundary_edges);
    }

    #[test]
    fn vertices_of_a_cell_are_consecutive_afterwards() {
        let n = 12;
        let mlp = partition(n);
        let mut graph = graph_from_edges::<NoWeight, (), _, _>(n, &edges(n), |_, _, _| ());

        precalculate(&mut graph, &mlp);

        let cell_numbers: Vec<PV> = (0..n).map(|v| graph.cell_number(v)).collect();
        let mut expected: Vec<PV> = (0..n).map(|v| mlp.cell_number(v)).collect();
        // grouped in order of first appearance, which here is also sorted
        expected.sort();
        assert_eq!(cell_numbers, expected);
    }

    #[test]
    #[should_panic(expected = "the partition is for a different graph")]
    fn a_partition_for_another_graph_is_rejected() {
        let mut graph = graph_from_edges::<NoWeight, (), _, _>(12, &edges(12), |_, _, _| ());
        precalculate(&mut graph, &partition(8));
    }
}
