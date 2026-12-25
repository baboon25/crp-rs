//! Partitions a graph by the coordinates of its vertices. The reference implementation
//! takes its partition from an external tool instead; this one needs nothing but the
//! map, so a partition always matches the graph's vertex numbering.

use crate::datastructures::{EdgeWeight, Graph, MultiLevelPartition};
use crate::{Count, Index};

/// Partitions `graph` into `cell_counts[l]` cells on level `l`, finest level first, by
/// recursively splitting the map across its longer side. Every cell holds the same
/// number of vertices, give or take one, and every cell is a union of cells of the level
/// below.
///
/// Each level's cell count must be a multiple of the next level's.
pub fn partition_by_coordinates<W: EdgeWeight, T>(
    graph: &Graph<W, T>,
    cell_counts: &[Count],
) -> MultiLevelPartition {
    assert!(
        cell_counts.iter().all(|&count| count > 0),
        "a level has no cells"
    );
    assert!(
        cell_counts.windows(2).all(|pair| pair[0] % pair[1] == 0),
        "the cells of a level do not split evenly into the cells of the level below"
    );
    let points: Vec<Point> = graph
        .vertices()
        .map(|(v, vertex)| Point {
            vertex: v,
            x: vertex.coord.lon(),
            y: vertex.coord.lat(),
            // vertices without edges, such as nodes missing from an OSM file, may lie
            // anywhere and must not decide where to cut
            routable: graph.in_degree(v) + graph.out_degree(v) > 0,
        })
        .collect();

    let mut mlp = MultiLevelPartition::new(cell_counts.to_vec(), graph.count_vertices());
    let mut groups = vec![points];
    let mut cells_so_far = 1;
    for level in (0..cell_counts.len()).rev() {
        let parts = cell_counts[level] / cells_so_far;
        groups = groups
            .into_iter()
            .flat_map(|group| split(group, parts))
            .collect();
        for (cell, group) in groups.iter().enumerate() {
            for point in group {
                mlp.set_cell(level, point.vertex, cell);
            }
        }
        cells_so_far = cell_counts[level];
    }
    mlp
}

#[derive(Debug, Clone, Copy)]
struct Point {
    vertex: Index,
    x: f32,
    y: f32,
    routable: bool,
}

/// Splits `points` into `parts` groups of equal size, give or take one, by halving them
/// across the longer side of their bounding box.
fn split(mut points: Vec<Point>, parts: Count) -> Vec<Vec<Point>> {
    if parts == 1 {
        return vec![points];
    }
    if longer_side_is_x(&points) {
        points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.vertex.cmp(&b.vertex)));
    } else {
        points.sort_by(|a, b| a.y.total_cmp(&b.y).then(a.vertex.cmp(&b.vertex)));
    }
    let left_parts = parts / 2;
    let right = points.split_off(points.len() * left_parts / parts);
    let mut groups = split(points, left_parts);
    groups.extend(split(right, parts - left_parts));
    groups
}

/// Whether the routable points spread wider east-west than north-south. A degree of
/// longitude is shorter than a degree of latitude by the cosine of the latitude.
fn longer_side_is_x(points: &[Point]) -> bool {
    let routable = || points.iter().filter(|point| point.routable);
    let extent = |values: &mut dyn Iterator<Item = f32>| {
        values.fold((f32::INFINITY, f32::NEG_INFINITY), |(min, max), value| {
            (min.min(value), max.max(value))
        })
    };
    let (min_x, max_x) = extent(&mut routable().map(|point| point.x));
    let (min_y, max_y) = extent(&mut routable().map(|point| point.y));
    if min_x > max_x {
        // nothing routable: any cut will do
        return false;
    }
    let mid_latitude = ((min_y + max_y) / 2.0).to_radians();
    (max_x - min_x) * mid_latitude.cos() > max_y - min_y
}

#[cfg(test)]
mod tests {
    use std::collections::{HashMap, HashSet};

    use super::*;
    use crate::datastructures::Coordinate;
    use crate::utils::graph_from_edges;

    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl EdgeWeight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    /// A `rows` x `columns` grid near the equator, 0.001° apart, every vertex linked
    /// to its right neighbor. Vertex `r * columns + c` lies at row `r`, column `c`.
    fn grid(rows: usize, columns: usize) -> Graph<NoWeight, ()> {
        let n = rows * columns;
        let edges: Vec<(Index, Index, u32)> = (0..n)
            .map(|v| {
                (
                    v,
                    if (v + 1) % columns == 0 {
                        v + 1 - columns
                    } else {
                        v + 1
                    },
                    1,
                )
            })
            .collect();
        let mut graph = graph_from_edges(n, &edges, |_, _, _| ());
        for (v, vertex) in graph.vertices_mut() {
            vertex.coord =
                Coordinate::new(0.001 * (v / columns) as f32, 0.001 * (v % columns) as f32);
        }
        graph
    }

    #[test]
    fn four_cells_of_a_square_are_its_quadrants() {
        let graph = grid(4, 4);
        let mlp = partition_by_coordinates(&graph, &[4]);

        let quadrant = |v: usize| (v / 4 / 2, v % 4 / 2);
        for u in 0..16 {
            for v in 0..16 {
                assert_eq!(
                    mlp.cell(0, u) == mlp.cell(0, v),
                    quadrant(u) == quadrant(v),
                    "vertices {u} and {v}"
                );
            }
        }
    }

    #[test]
    fn cells_are_balanced_and_nested() {
        let graph = grid(7, 11);
        let cell_counts = [12, 6, 2];
        let mlp = partition_by_coordinates(&graph, &cell_counts);

        for (level, &count) in cell_counts.iter().enumerate() {
            let mut sizes = vec![0; count];
            for v in 0..graph.count_vertices() {
                sizes[mlp.cell(level, v)] += 1;
            }
            let (min, max) = (sizes.iter().min().unwrap(), sizes.iter().max().unwrap());
            assert!(
                max - min <= 1,
                "level {level} has cells of {sizes:?} vertices"
            );
        }
        for level in 0..cell_counts.len() - 1 {
            let mut parent: HashMap<Index, Index> = HashMap::new();
            for v in 0..graph.count_vertices() {
                let (cell, above) = (mlp.cell(level, v), mlp.cell(level + 1, v));
                assert_eq!(
                    *parent.entry(cell).or_insert(above),
                    above,
                    "cell {cell} of level {level} is split"
                );
            }
            assert_eq!(
                parent.values().collect::<HashSet<_>>().len(),
                cell_counts[level + 1]
            );
        }
    }

    #[test]
    #[should_panic(expected = "do not split evenly")]
    fn cell_counts_must_nest() {
        partition_by_coordinates(&grid(3, 3), &[4, 3]);
    }
}
