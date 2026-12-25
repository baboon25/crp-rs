use std::collections::HashMap;
use std::io::{self, BufRead, Write};
use std::str::FromStr;

use crate::datastructures::{
    EdgeAttributes, EdgeWeight, Graph, OverlayGraph, OverlayWeights, StreetType,
};
use crate::{Index, MAX_WEIGHT, TurnOrder, Weight};

/// A turn type that knows what taking the turn costs.
pub trait TurnCost {
    /// The costs of taking this turn, at most [`MAX_WEIGHT`](crate::MAX_WEIGHT);
    /// `MAX_WEIGHT` forbids the turn.
    fn turn_costs(&self) -> Weight;
}

/// Computes the weight of an edge from its attributes, and the costs of a turn.
pub trait CostFunction<W: EdgeWeight, T: TurnCost> {
    /// The weight of an edge with `attributes`.
    fn weight(&self, attributes: &EdgeAttributes<W>) -> Weight;

    /// The costs of a turn of type `cost`, at most [`MAX_WEIGHT`](crate::MAX_WEIGHT);
    /// `MAX_WEIGHT` forbids the turn. Defaults to the turn type's own costs.
    fn turn_costs(&self, cost: &T) -> Weight {
        cost.turn_costs()
    }
}

/// The length of a path.
#[derive(Debug, Default, Clone, Copy)]
pub struct DistanceFunction;

impl<W: EdgeWeight, T: TurnCost> CostFunction<W, T> for DistanceFunction {
    #[inline]
    fn weight(&self, attributes: &EdgeAttributes<W>) -> Weight {
        attributes.length
    }
}

/// The number of edges on a path.
#[derive(Debug, Default, Clone, Copy)]
pub struct HopFunction;

impl<W: EdgeWeight, T: TurnCost> CostFunction<W, T> for HopFunction {
    #[inline]
    fn weight(&self, _attributes: &EdgeAttributes<W>) -> Weight {
        1
    }
}

/// The travel time along a path in seconds, at each road's speed limit, or a typical
/// speed for its street type where the limit is unknown.
#[derive(Debug, Default, Clone, Copy)]
pub struct TimeFunction;

impl TimeFunction {
    /// The typical speed in km/h on a road of `street_type`.
    const fn default_speed(street_type: StreetType) -> u8 {
        match street_type {
            StreetType::Motorway => 100,
            StreetType::Trunk => 85,
            StreetType::Primary => 70,
            StreetType::Secondary => 60,
            StreetType::Tertiary => 50,
            StreetType::Unclassified => 40,
            StreetType::Residential => 20,
            StreetType::Service => 5,
            StreetType::MotorwayLink => 60,
            StreetType::TrunkLink => 60,
            StreetType::PrimaryLink => 55,
            StreetType::SecondaryLink => 50,
            StreetType::TertiaryLink => 40,
            StreetType::LivingStreet => 5,
            StreetType::Road => 50,
            StreetType::Invalid => 30,
        }
    }
}

impl<W: EdgeWeight, T: TurnCost> CostFunction<W, T> for TimeFunction {
    #[inline]
    fn weight(&self, attributes: &EdgeAttributes<W>) -> Weight {
        let speed = match attributes.speed {
            0 => Self::default_speed(attributes.street_type),
            speed => speed,
        };
        // meters at km/h, in seconds
        let seconds = 3.6 * attributes.length as f32 / speed as f32;
        (seconds as Weight).min(MAX_WEIGHT)
    }
}

/// A cost function, together with what CRP precomputes for it: the weights of the
/// overlay cells and the turn-table differences used for stalling.
pub struct Metric<W: EdgeWeight, T: TurnCost> {
    cost_function: Box<dyn CostFunction<W, T>>,
    weights: OverlayWeights,
    /// For every vertex, where its entry and its exit difference matrix start in
    /// `turn_table_diffs`.
    turn_table_offsets: Vec<(Index, Index)>,
    /// Difference matrices, each stored once and shared by all vertices that have it.
    turn_table_diffs: Vec<i32>,
}

impl<W: EdgeWeight, T: TurnCost> Metric<W, T> {
    pub fn new(
        graph: &Graph<W, T>,
        overlay_graph: &OverlayGraph,
        cost_function: Box<dyn CostFunction<W, T>>,
    ) -> Self {
        let weights = OverlayWeights::new(graph, overlay_graph, cost_function.as_ref());
        let (turn_table_offsets, turn_table_diffs) =
            turn_table_diffs(graph, cost_function.as_ref());
        Self {
            cost_function,
            weights,
            turn_table_offsets,
            turn_table_diffs,
        }
    }

    /// Weight of an edge with `attributes`.
    #[inline]
    pub fn edge_weight(&self, attributes: &EdgeAttributes<W>) -> Weight {
        self.cost_function.weight(attributes)
    }

    /// Costs of a turn of `turn_type`.
    #[inline]
    pub fn turn_costs(&self, turn_type: &T) -> Weight {
        self.cost_function.turn_costs(turn_type)
    }

    /// Weight of the cell edge at `offset`.
    #[inline]
    pub fn cell_weight(&self, offset: Index) -> Weight {
        self.weights.weight(offset)
    }

    #[inline]
    pub fn weights(&self) -> &[Weight] {
        self.weights.weights()
    }

    /// `max_k (T_v[i, k] - T_v[j, k])` for entry points `i` and `j` of `v`, where
    /// `T_v[i, k]` is the cost of turning from entry point `i` to exit point `k`.
    /// `offset` is `i * in_degree(v) + j`. Used for stalling (CRP paper, section 4.2.1).
    #[inline]
    pub fn max_entry_turn_table_diff(&self, v: Index, offset: Index) -> i32 {
        self.turn_table_diffs[self.turn_table_offsets[v].0 + offset]
    }

    /// `max_k (T_v[k, i] - T_v[k, j])` for exit points `i` and `j` of `v`.
    /// `offset` is `i * out_degree(v) + j`.
    #[inline]
    pub fn max_exit_turn_table_diff(&self, v: Index, offset: Index) -> i32 {
        self.turn_table_diffs[self.turn_table_offsets[v].1 + offset]
    }

    /// Writes the precomputed data, without the cost function: a header line with the
    /// number of weights, vertices and differences, then the cell weights, the
    /// per-vertex turn-table offsets (entry offset, then exit offset) and the
    /// differences, one space-separated line each.
    ///
    /// Unlike the original, the offsets are not packed into 16 bits each, so there is
    /// no limit on the number of differences.
    pub fn write_to(&self, mut writer: impl Write) -> io::Result<()> {
        let offsets: Vec<Index> = self
            .turn_table_offsets
            .iter()
            .flat_map(|&(entry, exit)| [entry, exit])
            .collect();

        writeln!(
            writer,
            "{} {} {}",
            self.weights().len(),
            self.turn_table_offsets.len(),
            self.turn_table_diffs.len()
        )?;
        write_line(&mut writer, self.weights())?;
        write_line(&mut writer, &offsets)?;
        write_line(&mut writer, &self.turn_table_diffs)
    }

    /// Reads what [`write_to`](Self::write_to) writes, for `cost_function`.
    pub fn read_from(
        reader: impl BufRead,
        cost_function: Box<dyn CostFunction<W, T>>,
    ) -> io::Result<Self> {
        let mut lines = reader.lines();
        let mut next_line = |what: &str| {
            lines
                .next()
                .ok_or_else(|| invalid_data(format!("missing {what}")))?
        };

        let lengths: Vec<usize> = parse_line(&next_line("header")?, "header")?;
        let [weight_count, vertex_count, diff_count] = lengths[..] else {
            return Err(invalid_data(format!(
                "the header has {} numbers instead of 3",
                lengths.len()
            )));
        };

        let weights: Vec<Weight> =
            parse_line_of(&next_line("cell weights")?, "cell weights", weight_count)?;
        let offsets: Vec<Index> = parse_line_of(
            &next_line("turn-table offsets")?,
            "turn-table offsets",
            2 * vertex_count,
        )?;
        let turn_table_diffs: Vec<i32> = parse_line_of(
            &next_line("turn-table differences")?,
            "turn-table differences",
            diff_count,
        )?;

        Ok(Self {
            cost_function,
            weights: OverlayWeights::from(weights),
            turn_table_offsets: offsets
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&[entry, exit]| (entry, exit))
                .collect(),
            turn_table_diffs,
        })
    }
}

/// For every vertex `v` with in-degree `n` and out-degree `m`, the `n x n` matrix of
/// `max_k (T_v[i, k] - T_v[j, k])` over entry points and the `m x m` matrix of
/// `max_k (T_v[k, i] - T_v[k, j])` over exit points. Equal matrices are stored once.
fn turn_table_diffs<W: EdgeWeight, T: TurnCost>(
    graph: &Graph<W, T>,
    cost_function: &dyn CostFunction<W, T>,
) -> (Vec<(Index, Index)>, Vec<i32>) {
    let mut offsets = vec![(0, 0); graph.count_vertices()];
    let mut diffs = Vec::new();
    let mut known: HashMap<Vec<i32>, Index> = HashMap::new();

    for (v, offset) in offsets.iter_mut().enumerate() {
        let (n, m) = (graph.in_degree(v), graph.out_degree(v));
        if n == 0 || m == 0 {
            continue;
        }
        // turn costs are at most MAX_WEIGHT < i32::MAX, so costs and their
        // differences fit into an i32
        let cost = |entry: Index, exit: Index| {
            let costs =
                cost_function.turn_costs(graph.turn_type(v, entry as TurnOrder, exit as TurnOrder));
            debug_assert!(costs <= MAX_WEIGHT, "turn costs {costs} exceed MAX_WEIGHT");
            costs as i32
        };

        let entry_diffs = (0..n)
            .flat_map(|i| {
                (0..n).map(move |j| (0..m).map(|k| cost(i, k) - cost(j, k)).max().unwrap())
            })
            .collect();
        let exit_diffs = (0..m)
            .flat_map(|i| {
                (0..m).map(move |j| (0..n).map(|k| cost(k, i) - cost(k, j)).max().unwrap())
            })
            .collect();

        *offset = (
            intern(entry_diffs, &mut known, &mut diffs),
            intern(exit_diffs, &mut known, &mut diffs),
        );
    }
    (offsets, diffs)
}

/// Offset of `matrix` in `diffs`, appending it if it is not stored yet.
fn intern(matrix: Vec<i32>, known: &mut HashMap<Vec<i32>, Index>, diffs: &mut Vec<i32>) -> Index {
    *known.entry(matrix).or_insert_with_key(|matrix| {
        let offset = diffs.len();
        diffs.extend_from_slice(matrix);
        offset
    })
}

fn write_line<N: std::fmt::Display>(writer: &mut impl Write, numbers: &[N]) -> io::Result<()> {
    for (i, number) in numbers.iter().enumerate() {
        if i > 0 {
            write!(writer, " ")?;
        }
        write!(writer, "{number}")?;
    }
    writeln!(writer)
}

fn parse_line<N: FromStr>(line: &str, what: &str) -> io::Result<Vec<N>>
where
    N::Err: std::fmt::Display,
{
    line.split_whitespace()
        .map(|token| {
            token
                .parse()
                .map_err(|e| invalid_data(format!("invalid {what} {token:?}: {e}")))
        })
        .collect()
}

fn parse_line_of<N: FromStr>(line: &str, what: &str, count: usize) -> io::Result<Vec<N>>
where
    N::Err: std::fmt::Display,
{
    let numbers = parse_line(line, what)?;
    if numbers.len() != count {
        return Err(invalid_data(format!(
            "expected {count} {what}, found {}",
            numbers.len()
        )));
    }
    Ok(numbers)
}

fn invalid_data(message: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

#[cfg(test)]
impl<W: EdgeWeight, T: TurnCost> Metric<W, T> {
    /// A metric without overlay weights: enough for searches on the graph itself.
    pub(crate) fn without_overlay(
        graph: &Graph<W, T>,
        cost_function: Box<dyn CostFunction<W, T>>,
    ) -> Self {
        let (turn_table_offsets, turn_table_diffs) =
            turn_table_diffs(graph, cost_function.as_ref());
        Self {
            cost_function,
            weights: OverlayWeights::from(Vec::new()),
            turn_table_offsets,
            turn_table_diffs,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::utils::graph_from_edges;

    /// Edge data for tests: cost functions read `EdgeAttributes::length` instead.
    #[derive(Debug, Default, Clone)]
    struct NoWeight;

    impl EdgeWeight for NoWeight {
        fn calculate_weight(&self) -> f32 {
            0.0
        }
    }

    /// A turn that is free or has fixed costs.
    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
    enum TestTurn {
        #[default]
        Free,
        Costs(Weight),
    }

    impl TurnCost for TestTurn {
        fn turn_costs(&self) -> Weight {
            match *self {
                TestTurn::Free => 0,
                TestTurn::Costs(costs) => costs,
            }
        }
    }

    /// Turn costs at vertex 1, by entry point (from 0, from 2) and exit point
    /// (to 3, 4, 5). In- and out-degree differ, so swapped dimensions show up.
    const COSTS_AT_1: [[Weight; 3]; 2] = [[0, 5, 2], [3, 1, 4]];
    /// Turn costs at vertex 3, by entry point (from 1, from 4) and exit point (to 0, 2).
    const COSTS_AT_3: [[Weight; 2]; 2] = [[7, 0], [0, 0]];

    fn fixture() -> Graph<NoWeight, TestTurn> {
        let edges = [
            (0, 1, 1),
            (2, 1, 1),
            (1, 3, 1),
            (1, 4, 1),
            (1, 5, 1),
            (4, 3, 1),
            (3, 0, 1),
            (3, 2, 1),
        ];
        graph_from_edges(6, &edges, |v, entry, exit| {
            let (entry, exit) = (entry as usize, exit as usize);
            match v {
                1 => TestTurn::Costs(COSTS_AT_1[entry][exit]),
                3 => TestTurn::Costs(COSTS_AT_3[entry][exit]),
                _ => TestTurn::Free,
            }
        })
    }

    fn distance_metric(graph: &Graph<NoWeight, TestTurn>) -> Metric<NoWeight, TestTurn> {
        Metric::without_overlay(graph, Box::new(DistanceFunction))
    }

    /// Entry differences `[i][j]` and exit differences `[i][j]`, worked out by hand.
    fn expected_differences() -> [(Index, Vec<Vec<i32>>, Vec<Vec<i32>>); 2] {
        [
            (
                1,
                vec![vec![0, 4], vec![3, 0]],
                vec![vec![0, 2, -1], vec![5, 0, 3], vec![2, 3, 0]],
            ),
            (
                3,
                vec![vec![0, 7], vec![0, 0]],
                vec![vec![0, 7], vec![0, 0]],
            ),
        ]
    }

    fn assert_differences(metric: &Metric<NoWeight, TestTurn>) {
        for (v, entry, exit) in expected_differences() {
            for (i, row) in entry.iter().enumerate() {
                for (j, &expected) in row.iter().enumerate() {
                    let offset = i * entry.len() + j;
                    assert_eq!(
                        metric.max_entry_turn_table_diff(v, offset),
                        expected,
                        "entry ({i}, {j}) at {v}"
                    );
                }
            }
            for (i, row) in exit.iter().enumerate() {
                for (j, &expected) in row.iter().enumerate() {
                    let offset = i * exit.len() + j;
                    assert_eq!(
                        metric.max_exit_turn_table_diff(v, offset),
                        expected,
                        "exit ({i}, {j}) at {v}"
                    );
                }
            }
        }
    }

    #[test]
    fn turn_table_differences_are_the_largest_cost_differences() {
        let graph = fixture();
        assert_differences(&distance_metric(&graph));
    }

    #[test]
    fn written_metric_reads_back_unchanged() {
        let graph = fixture();
        let mut text = Vec::new();
        distance_metric(&graph).write_to(&mut text).unwrap();

        let read: Metric<NoWeight, TestTurn> =
            Metric::read_from(text.as_slice(), Box::new(DistanceFunction)).unwrap();

        assert_differences(&read);
        assert_eq!(read.weights(), distance_metric(&graph).weights());
    }

    #[test]
    fn offsets_beyond_16_bits_read_back_unchanged() {
        let graph = fixture();
        let mut metric = distance_metric(&graph);
        metric.turn_table_offsets[0] = (70_000, 1 << 40);
        let mut text = Vec::new();
        metric.write_to(&mut text).unwrap();

        let read: Metric<NoWeight, TestTurn> =
            Metric::read_from(text.as_slice(), Box::new(DistanceFunction)).unwrap();

        assert_eq!(read.turn_table_offsets, metric.turn_table_offsets);
    }

    #[test]
    fn rejects_malformed_input() {
        let cases = [
            ("", "missing header"),
            ("0 1\n", "instead of 3"),
            ("0 1 0\n\n", "missing turn-table offsets"),
            ("0 2 0\n\n0 0\n\n", "expected 4 turn-table offsets"),
            ("0 1 1\n\n0 0\nx\n", "invalid turn-table differences"),
        ];
        for (input, message) in cases {
            let error = Metric::<NoWeight, TestTurn>::read_from(
                input.as_bytes(),
                Box::new(DistanceFunction),
            )
            .err()
            .unwrap_or_else(|| panic!("{input:?} was accepted"));
            assert_eq!(error.kind(), io::ErrorKind::InvalidData, "{input:?}");
            assert!(error.to_string().contains(message), "{input:?}: {error}");
        }
    }

    fn travel_time(length: u32, speed: u8, street_type: StreetType) -> Weight {
        let attributes = EdgeAttributes::<NoWeight> {
            length,
            speed,
            street_type,
            ..Default::default()
        };
        CostFunction::<NoWeight, TestTurn>::weight(&TimeFunction, &attributes)
    }

    #[test]
    fn travel_time_uses_the_speed_limit() {
        // 1 km at 120 km/h is 30 s, whatever the street type says
        assert_eq!(travel_time(1000, 120, StreetType::Residential), 30);
    }

    #[test]
    fn travel_time_without_a_speed_limit_uses_the_street_type() {
        assert_eq!(travel_time(1000, 0, StreetType::Motorway), 36);
        assert_eq!(travel_time(1000, 0, StreetType::Residential), 180);
        assert_eq!(travel_time(1000, 0, StreetType::Invalid), 120);
    }

    #[test]
    fn travel_time_is_bounded_by_max_weight() {
        assert_eq!(travel_time(u32::MAX, 1, StreetType::Road), MAX_WEIGHT);
        assert_eq!(travel_time(0, 0, StreetType::Service), 0);
    }
}
