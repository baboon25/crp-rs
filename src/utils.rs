use crate::datastructures::{
    BackwardEdge, Edge, EdgeAttributes, EdgeWeight, ForwardEdge, Graph, GraphBuilder, Vertex,
};
use crate::{Index, TurnOrder};

/// Builds the adjacency arrays for `n` vertices from `(tail, head, attributes)` edges,
/// where the attributes can be anything that converts into [`EdgeAttributes`], such as
/// just a length. Within a vertex, exit and entry points follow the list order.
/// `turn_type(v, entry, exit)` is the turn type at `v` from entry point `entry` to
/// exit point `exit`.
pub fn graph_from_edges<W, T, A, E>(
    n: usize,
    edges: &E,
    turn_type: impl Fn(Index, TurnOrder, TurnOrder) -> T,
) -> Graph<W, T>
where
    W: EdgeWeight + Default,
    T: Default,
    A: Clone + Into<EdgeAttributes<W>>,
    E: AsRef<[(Index, Index, A)]> + ?Sized,
{
    let edges = edges.as_ref();
    let mut out_degree = vec![0; n];
    let mut in_degree = vec![0; n];
    let mut exit_point = Vec::with_capacity(edges.len());
    let mut entry_point = Vec::with_capacity(edges.len());
    for &(tail, head, _) in edges {
        exit_point.push(out_degree[tail]);
        entry_point.push(in_degree[head]);
        out_degree[tail] += 1;
        in_degree[head] += 1;
    }

    let prefix_sums = |values: &[Index]| {
        let mut sums = Vec::with_capacity(values.len() + 1);
        sums.push(0);
        for value in values {
            sums.push(sums.last().unwrap() + value);
        }
        sums
    };
    let first_out = prefix_sums(&out_degree);
    let first_in = prefix_sums(&in_degree);
    let table_sizes: Vec<_> = (0..n).map(|v| in_degree[v] * out_degree[v]).collect();
    let turn_table_ptr = prefix_sums(&table_sizes);

    // the last vertex is a sentinel
    let vertices = (0..=n)
        .map(|v| Vertex {
            first_out: first_out[v],
            first_in: first_in[v],
            turn_table_ptr: turn_table_ptr[v],
            ..Default::default()
        })
        .collect();

    let mut forward_edges: Vec<ForwardEdge<W>> = edges.iter().map(|_| Default::default()).collect();
    let mut backward_edges: Vec<BackwardEdge<W>> =
        edges.iter().map(|_| Default::default()).collect();
    for (i, (tail, head, attributes)) in edges.iter().cloned().enumerate() {
        backward_edges[first_in[head] + entry_point[i]] = BackwardEdge {
            edge: Edge {
                index: i,
                attributes: attributes.clone().into(),
            },
            tail,
            exit_point: exit_point[i] as TurnOrder,
        };
        forward_edges[first_out[tail] + exit_point[i]] = ForwardEdge {
            edge: Edge {
                index: i,
                attributes: attributes.into(),
            },
            head,
            entry_point: entry_point[i] as TurnOrder,
        };
    }

    let mut turn_types = Vec::with_capacity(turn_table_ptr[n]);
    for v in 0..n {
        for entry in 0..in_degree[v] {
            for exit in 0..out_degree[v] {
                turn_types.push(turn_type(v, entry as TurnOrder, exit as TurnOrder));
            }
        }
    }

    GraphBuilder {
        vertices,
        forward_edges,
        backward_edges,
        turn_types,
        ..Default::default()
    }
    .build()
}
