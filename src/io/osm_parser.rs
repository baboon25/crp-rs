//! Builds a road graph from an OpenStreetMap XML file, following the reference
//! implementation's `io/OSMParser`.

use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::File;
use std::io::{self, BufRead, BufReader};
use std::path::Path;

use bzip2::read::MultiBzDecoder;
use quick_xml::events::{BytesStart, Event};
use quick_xml::{Reader, XmlVersion};

use crate::datastructures::{
    BackwardEdge, Coordinate, Edge, EdgeAttributes, ForwardEdge, Graph, GraphBuilder, StreetType,
    TurnType, Vertex,
};
use crate::{Index, TurnOrder};

/// The graph parsed from an OSM file: no weight beyond the edge attributes, and OSM
/// turn types.
pub type OsmGraph = Graph<(), TurnType>;

type OsmId = u64;

/// Parses the bzip2-compressed OSM XML file at `path` into a road graph.
///
/// Every node referenced by a road becomes a vertex, in the order the roads are listed
/// by id. Every road segment becomes an edge in its direction of travel. Turns are
/// [`TurnType::None`] unless a U-turn or an OSM turn restriction says otherwise.
pub fn parse_osm(path: impl AsRef<Path>) -> io::Result<OsmGraph> {
    let file = BufReader::new(File::open(path)?);
    parse_osm_from(BufReader::new(MultiBzDecoder::new(file)))
}

/// Parses uncompressed OSM XML from `reader` into a road graph, like [`parse_osm`].
pub fn parse_osm_from(reader: impl BufRead) -> io::Result<OsmGraph> {
    let mut parser = OsmParser::default();
    parser.parse(reader)?;
    Ok(parser.build_graph())
}

#[derive(Debug, Clone, Copy)]
struct Node {
    lat: f32,
    lon: f32,
}

#[derive(Debug, Default)]
struct Way {
    nodes: Vec<OsmId>,
    max_speed: u8,
    street_type: StreetType,
    max_height: f32,
    oneway: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RestrictionKind {
    NoLeftTurn,
    NoRightTurn,
    NoStraightOn,
    NoUTurn,
    OnlyRightTurn,
    OnlyLeftTurn,
    OnlyStraightOn,
    NoEntry,
}

/// A turn restriction from the way it is stored under, via a node, to another way.
#[derive(Debug, Clone, Copy)]
struct Restriction {
    via: OsmId,
    to: OsmId,
    kind: RestrictionKind,
}

#[derive(Debug, Default)]
struct OsmParser {
    nodes: HashMap<OsmId, Node>,
    /// By id, so the vertex numbering does not depend on hashing.
    ways: BTreeMap<OsmId, Way>,
    /// By the way the restricted turns come from.
    restrictions: HashMap<OsmId, Vec<Restriction>>,

    current_way: Option<OsmId>,
    in_relation: bool,
    relation_from: Option<OsmId>,
    relation_via: Option<OsmId>,
    relation_to: Option<OsmId>,
    relation_kind: Option<RestrictionKind>,
}

impl OsmParser {
    fn parse(&mut self, reader: impl BufRead) -> io::Result<()> {
        let mut xml = Reader::from_reader(reader);
        let mut buf = Vec::new();
        loop {
            match xml.read_event_into(&mut buf).map_err(invalid_data)? {
                Event::Start(element) => self.start_element(&element)?,
                Event::Empty(element) => {
                    self.start_element(&element)?;
                    self.end_element(element.name().as_ref());
                }
                Event::End(element) => self.end_element(element.name().as_ref()),
                Event::Eof => return Ok(()),
                _ => {}
            }
            buf.clear();
        }
    }

    fn start_element(&mut self, element: &BytesStart) -> io::Result<()> {
        match element.name().as_ref() {
            "node" => {
                let (Some(id), Some(lat), Some(lon)) = (
                    parsed(element, "id")?,
                    parsed(element, "lat")?,
                    parsed(element, "lon")?,
                ) else {
                    return Ok(());
                };
                self.nodes.insert(id, Node { lat, lon });
            }
            "way" => {
                self.current_way = parsed(element, "id")?;
                if let Some(id) = self.current_way {
                    match self.ways.entry(id) {
                        Entry::Vacant(entry) => {
                            entry.insert(Way::default());
                        }
                        // a way listed twice keeps its first definition
                        Entry::Occupied(_) => self.current_way = None,
                    }
                }
            }
            "nd" => {
                if let (Some(way), Some(node)) = (self.current_way, parsed(element, "ref")?) {
                    self.ways.get_mut(&way).unwrap().nodes.push(node);
                }
            }
            "tag" => {
                let (Some(key), Some(value)) = (attribute(element, "k")?, attribute(element, "v")?)
                else {
                    return Ok(());
                };
                if self.in_relation {
                    self.parse_relation_tag(&key, &value);
                } else if let Some(way) = self.current_way {
                    parse_way_tag(self.ways.get_mut(&way).unwrap(), &key, &value);
                }
            }
            "relation" => self.in_relation = true,
            "member" => {
                let Some(id) = parsed(element, "ref")? else {
                    return Ok(());
                };
                match attribute(element, "role")?.as_deref() {
                    Some("from") => self.relation_from = Some(id),
                    Some("via") => self.relation_via = Some(id),
                    Some("to") => self.relation_to = Some(id),
                    _ => {}
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn end_element(&mut self, name: &str) {
        match name {
            "way" => {
                if let Some(way) = self.current_way.take()
                    && self.ways[&way].street_type == StreetType::Invalid
                {
                    self.ways.remove(&way);
                }
            }
            "relation" => {
                if let (Some(from), Some(via), Some(to), Some(kind)) = (
                    self.relation_from,
                    self.relation_via,
                    self.relation_to,
                    self.relation_kind,
                ) {
                    self.restrictions
                        .entry(from)
                        .or_default()
                        .push(Restriction { via, to, kind });
                }
                self.in_relation = false;
                self.relation_from = None;
                self.relation_via = None;
                self.relation_to = None;
                self.relation_kind = None;
            }
            _ => {}
        }
    }

    fn parse_relation_tag(&mut self, key: &str, value: &str) {
        if key != "restriction" {
            return;
        }
        self.relation_kind = match value {
            "no_left_turn" => Some(RestrictionKind::NoLeftTurn),
            "no_right_turn" => Some(RestrictionKind::NoRightTurn),
            "no_straight_on" => Some(RestrictionKind::NoStraightOn),
            "no_u_turn" => Some(RestrictionKind::NoUTurn),
            "only_right_turn" => Some(RestrictionKind::OnlyRightTurn),
            "only_left_turn" => Some(RestrictionKind::OnlyLeftTurn),
            "only_straight_on" => Some(RestrictionKind::OnlyStraightOn),
            "no_entry" => Some(RestrictionKind::NoEntry),
            _ => self.relation_kind,
        };
    }

    fn build_graph(self) -> OsmGraph {
        // every node a road references is a vertex, even if the file lacks the node
        let mut vertex_of: HashMap<OsmId, Index> = HashMap::new();
        for way in self.ways.values() {
            for &node in &way.nodes {
                let next = vertex_of.len();
                vertex_of.entry(node).or_insert(next);
            }
        }
        let n = vertex_of.len();

        let mut adjacency = Adjacency::new(n);
        let mut coords = vec![Coordinate::default(); n];
        for way in self.ways.values() {
            let present: Vec<OsmId> = way
                .nodes
                .iter()
                .copied()
                .filter(|node| self.nodes.contains_key(node))
                .collect();
            for pair in present.windows(2) {
                let (u, v) = (vertex_of[&pair[0]], vertex_of[&pair[1]]);
                if u == v {
                    continue;
                }
                let (from, to) = (self.nodes[&pair[0]], self.nodes[&pair[1]]);
                coords[u] = Coordinate::new(from.lat, from.lon);
                coords[v] = Coordinate::new(to.lat, to.lon);
                let attributes = EdgeAttributes {
                    length: distance(from, to).round() as u32,
                    max_height: way.max_height,
                    speed: way.max_speed,
                    street_type: way.street_type,
                    ..Default::default()
                };
                adjacency.add_edge(u, v, attributes.clone());
                if !way.oneway {
                    adjacency.add_edge(v, u, attributes);
                }
            }
        }

        let mut turn_tables: Vec<Vec<TurnType>> = (0..n)
            .map(|v| vec![TurnType::None; adjacency.in_degree(v) * adjacency.out_degree(v)])
            .collect();
        for (&way_id, way) in &self.ways {
            if !way.oneway {
                self.forbid_u_turns(way, &vertex_of, &adjacency, &mut turn_tables);
            }
            for restriction in self.restrictions.get(&way_id).into_iter().flatten() {
                self.apply_restriction(
                    way_id,
                    way,
                    restriction,
                    &vertex_of,
                    &adjacency,
                    &mut turn_tables,
                );
            }
        }

        adjacency.into_graph(coords, turn_tables)
    }

    /// Forbids turning back along a two-way road, except at dead ends, where it is the
    /// only way to go on.
    fn forbid_u_turns(
        &self,
        way: &Way,
        vertex_of: &HashMap<OsmId, Index>,
        adjacency: &Adjacency,
        turn_tables: &mut [Vec<TurnType>],
    ) {
        let present = |node: &OsmId| self.nodes.contains_key(node);
        for (i, node) in way.nodes.iter().enumerate() {
            if !present(node) {
                continue;
            }
            let via = vertex_of[node];
            if adjacency.in_degree(via) == 1 && adjacency.out_degree(via) == 1 {
                continue;
            }
            let previous = i.checked_sub(1).map(|j| way.nodes[j]);
            let next = way.nodes.get(i + 1).copied();
            for neighbor in [previous, next].into_iter().flatten() {
                if !present(&neighbor) {
                    continue;
                }
                let neighbor = vertex_of[&neighbor];
                if let Some(turn) = adjacency.turn(via, neighbor, neighbor) {
                    turn_tables[via][turn] = TurnType::UTurn;
                }
            }
        }
    }

    /// Applies `restriction` on turns from `way` via a node to another way. A "no"
    /// restriction forbids that turn; an "only" restriction forbids every other turn
    /// from the same road.
    fn apply_restriction(
        &self,
        way_id: OsmId,
        way: &Way,
        restriction: &Restriction,
        vertex_of: &HashMap<OsmId, Index>,
        adjacency: &Adjacency,
        turn_tables: &mut [Vec<TurnType>],
    ) {
        let Some(to_way) = self.ways.get(&restriction.to) else {
            return;
        };
        if way_id == restriction.to || !vertex_of.contains_key(&restriction.via) {
            return;
        }
        for (i, &node) in way.nodes.iter().enumerate() {
            if node != restriction.via || (i == 0 && way.oneway) {
                continue;
            }
            let predecessor = if i == 0 {
                way.nodes.get(1)
            } else {
                way.nodes.get(i - 1)
            };
            let Some(&predecessor) = predecessor.filter(|&&p| p != restriction.via) else {
                continue;
            };
            let Some(successor) = successor_on(to_way, restriction.via) else {
                break;
            };

            let (from, via, to) = (
                vertex_of[&predecessor],
                vertex_of[&restriction.via],
                vertex_of[&successor],
            );
            let Some(entry) = adjacency.entry_point(via, from) else {
                continue;
            };
            let Some(exit) = adjacency.exit_point(via, to) else {
                continue;
            };
            let out_degree = adjacency.out_degree(via);
            let row = &mut turn_tables[via][entry * out_degree..(entry + 1) * out_degree];
            let turn_type = match restriction.kind {
                RestrictionKind::OnlyLeftTurn => TurnType::LeftTurn,
                RestrictionKind::OnlyRightTurn => TurnType::RightTurn,
                RestrictionKind::OnlyStraightOn => TurnType::StraightOn,
                _ => TurnType::NoEntry,
            };
            if turn_type != TurnType::NoEntry {
                row.fill(TurnType::NoEntry);
            }
            row[exit] = turn_type;
            break;
        }
    }
}

/// The node after `via` on `way`, in its direction of travel. If `via` is the way's
/// last node, the one before it, unless the way is one-way.
fn successor_on(way: &Way, via: OsmId) -> Option<OsmId> {
    let j = way.nodes.iter().position(|&node| node == via)?;
    let successor = if j + 1 < way.nodes.len() {
        way.nodes[j + 1]
    } else if !way.oneway && j > 0 {
        way.nodes[j - 1]
    } else {
        return None;
    };
    (successor != via).then_some(successor)
}

fn parse_way_tag(way: &mut Way, key: &str, value: &str) {
    match key {
        "maxspeed" => {
            if let Ok(speed) = value.parse() {
                way.max_speed = speed;
            }
        }
        "maxheight" => {
            // the reference reads up to a decimal comma
            if let Ok(height) = value.split(',').next().unwrap_or_default().parse() {
                way.max_height = height;
            }
        }
        "junction" if matches!(value, "roundabout" | "mini_roundabout" | "turning_loop") => {
            if let (Some(&first), Some(&last)) = (way.nodes.first(), way.nodes.last())
                && first != last
            {
                way.nodes.push(first);
            }
            way.oneway = true;
        }
        "oneway" => match value {
            "yes" | "1" | "true" => way.oneway = true,
            "-1" | "reverse" => {
                way.nodes.reverse();
                way.oneway = true;
            }
            _ => {}
        },
        "highway" => {
            way.street_type = match value {
                "motorway" => StreetType::Motorway,
                "trunk" => StreetType::Trunk,
                "primary" => StreetType::Primary,
                "secondary" => StreetType::Secondary,
                "tertiary" => StreetType::Tertiary,
                "unclassified" => StreetType::Unclassified,
                "residential" => StreetType::Residential,
                "service" => StreetType::Service,
                "motorway_link" => StreetType::MotorwayLink,
                "trunk_link" => StreetType::TrunkLink,
                "primary_link" => StreetType::PrimaryLink,
                "secondary_link" => StreetType::SecondaryLink,
                "tertiary_link" => StreetType::TertiaryLink,
                "living_street" => StreetType::LivingStreet,
                "road" => StreetType::Road,
                _ => way.street_type,
            }
        }
        _ => {}
    }
}

/// The great-circle distance between `u` and `v` in meters.
fn distance(u: Node, v: Node) -> f64 {
    const EARTH_RADIUS: f64 = 6_371_000.0;
    let (phi1, phi2) = ((u.lat as f64).to_radians(), (v.lat as f64).to_radians());
    let d_phi = ((v.lat - u.lat) as f64).to_radians();
    let d_lambda = ((v.lon - u.lon) as f64).to_radians();
    let a = (d_phi / 2.0).sin().powi(2) + phi1.cos() * phi2.cos() * (d_lambda / 2.0).sin().powi(2);
    EARTH_RADIUS * 2.0 * a.sqrt().atan2((1.0 - a).sqrt())
}

/// The edges of every vertex while the graph is built, in the order they are added.
struct Adjacency {
    /// `(head, entry point at head, attributes)`
    out_edges: Vec<Vec<(Index, Index, EdgeAttributes<()>)>>,
    /// `(tail, exit point at tail, attributes)`
    in_edges: Vec<Vec<(Index, Index, EdgeAttributes<()>)>>,
    edges: HashSet<(Index, Index)>,
}

impl Adjacency {
    fn new(n: usize) -> Self {
        Self {
            out_edges: vec![Vec::new(); n],
            in_edges: vec![Vec::new(); n],
            edges: HashSet::new(),
        }
    }

    /// Adds the edge `(u, v)`, unless it exists already.
    fn add_edge(&mut self, u: Index, v: Index, attributes: EdgeAttributes<()>) {
        if !self.edges.insert((u, v)) {
            return;
        }
        let (exit, entry) = (self.out_edges[u].len(), self.in_edges[v].len());
        self.out_edges[u].push((v, entry, attributes.clone()));
        self.in_edges[v].push((u, exit, attributes));
    }

    fn out_degree(&self, v: Index) -> usize {
        self.out_edges[v].len()
    }

    fn in_degree(&self, v: Index) -> usize {
        self.in_edges[v].len()
    }

    /// The entry point at `via` of the edge from `from`.
    fn entry_point(&self, via: Index, from: Index) -> Option<Index> {
        self.in_edges[via]
            .iter()
            .position(|&(tail, ..)| tail == from)
    }

    /// The exit point at `via` of the edge to `to`.
    fn exit_point(&self, via: Index, to: Index) -> Option<Index> {
        self.out_edges[via]
            .iter()
            .position(|&(head, ..)| head == to)
    }

    /// The position in `via`'s turn table of turning from the edge from `from` into
    /// the edge to `to`.
    fn turn(&self, via: Index, from: Index, to: Index) -> Option<Index> {
        Some(self.entry_point(via, from)? * self.out_degree(via) + self.exit_point(via, to)?)
    }

    /// Lays the edges out as adjacency arrays. Identical turn tables are stored once.
    fn into_graph(self, coords: Vec<Coordinate>, turn_tables: Vec<Vec<TurnType>>) -> OsmGraph {
        let n = self.out_edges.len();
        let mut first_out = Vec::with_capacity(n + 1);
        let mut first_in = Vec::with_capacity(n + 1);
        first_out.push(0);
        first_in.push(0);
        for v in 0..n {
            first_out.push(first_out[v] + self.out_degree(v));
            first_in.push(first_in[v] + self.in_degree(v));
        }

        let mut turn_types = Vec::new();
        let mut table_offsets: HashMap<Vec<TurnType>, Index> = HashMap::new();
        let mut vertices: Vec<Vertex> = (0..n)
            .map(|v| {
                let table = &turn_tables[v];
                let turn_table_ptr = *table_offsets.entry(table.clone()).or_insert_with(|| {
                    turn_types.extend_from_slice(table);
                    turn_types.len() - table.len()
                });
                Vertex {
                    turn_table_ptr,
                    first_out: first_out[v],
                    first_in: first_in[v],
                    coord: coords[v],
                    ..Default::default()
                }
            })
            .collect();
        // the last vertex is a sentinel
        vertices.push(Vertex {
            first_out: first_out[n],
            first_in: first_in[n],
            ..Default::default()
        });

        let forward_edges = self
            .out_edges
            .into_iter()
            .enumerate()
            .flat_map(|(u, edges)| {
                let first = first_out[u];
                edges
                    .into_iter()
                    .enumerate()
                    .map(move |(exit, (head, entry, attributes))| ForwardEdge {
                        edge: Edge {
                            index: first + exit,
                            attributes,
                        },
                        head,
                        entry_point: entry as TurnOrder,
                    })
            })
            .collect();
        let backward_edges = self
            .in_edges
            .into_iter()
            .flat_map(|edges| edges.into_iter())
            .map(|(tail, exit, attributes)| BackwardEdge {
                edge: Edge {
                    index: first_out[tail] + exit,
                    attributes,
                },
                tail,
                exit_point: exit as TurnOrder,
            })
            .collect();

        GraphBuilder {
            vertices,
            forward_edges,
            backward_edges,
            turn_types,
            ..Default::default()
        }
        .build()
    }
}

/// The value of the attribute `name` of `element`, if it has one.
fn attribute(element: &BytesStart, name: &str) -> io::Result<Option<String>> {
    let Some(attribute) = element.try_get_attribute(name).map_err(invalid_data)? else {
        return Ok(None);
    };
    let value = attribute
        .normalized_value(XmlVersion::Implicit1_0)
        .map_err(invalid_data)?;
    Ok(Some(value.into_owned()))
}

/// The value of the attribute `name` of `element`, if it has one that parses.
fn parsed<T: std::str::FromStr>(element: &BytesStart, name: &str) -> io::Result<Option<T>> {
    Ok(attribute(element, name)?.and_then(|value| value.parse().ok()))
}

fn invalid_data(error: impl std::error::Error + Send + Sync + 'static) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, error)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Nodes on a small grid, `0.001°` (about 111 m) of latitude apart.
    fn nodes(ids: &[OsmId]) -> String {
        ids.iter()
            .map(|id| {
                format!(
                    r#"<node id="{id}" lat="{}" lon="{}"/>"#,
                    49.0 + 0.001 * (*id % 10) as f32,
                    8.4 + 0.001 * (*id / 10) as f32
                )
            })
            .collect()
    }

    fn way(id: OsmId, refs: &[OsmId], tags: &[(&str, &str)]) -> String {
        let refs: String = refs.iter().map(|r| format!(r#"<nd ref="{r}"/>"#)).collect();
        let tags: String = tags
            .iter()
            .map(|(k, v)| format!(r#"<tag k="{k}" v="{v}"/>"#))
            .collect();
        format!(r#"<way id="{id}">{refs}{tags}</way>"#)
    }

    fn road(id: OsmId, refs: &[OsmId]) -> String {
        way(id, refs, &[("highway", "residential")])
    }

    fn restriction(from: OsmId, via: OsmId, to: OsmId, kind: &str) -> String {
        format!(
            r#"<relation id="9"><member type="way" ref="{from}" role="from"/><member type="node" ref="{via}" role="via"/><member type="way" ref="{to}" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="{kind}"/></relation>"#
        )
    }

    fn parse(parts: &[String]) -> OsmGraph {
        let xml = format!(r#"<?xml version="1.0"?><osm>{}</osm>"#, parts.concat());
        parse_osm_from(xml.as_bytes()).unwrap()
    }

    /// The turn type at `via` from the edge `(from, via)` into the edge `(via, to)`.
    fn turn(graph: &OsmGraph, from: Index, via: Index, to: Index) -> TurnType {
        let entry = graph.entry_order(via, graph.find_backward_edge(from, via).unwrap());
        let exit = (graph.exit_offset(via)..graph.exit_offset(via) + graph.out_degree(via))
            .find(|&e| graph.forward_edge(e).head == to)
            .unwrap();
        *graph.turn_type(via, entry, graph.exit_order(via, exit))
    }

    #[test]
    fn a_two_way_road_has_an_edge_in_each_direction() {
        let graph = parse(&[nodes(&[1, 2, 3]), road(5, &[1, 2, 3])]);

        assert_eq!(graph.count_vertices(), 3);
        assert_eq!(graph.count_edges(), 4);
        for (u, v) in [(0, 1), (1, 0), (1, 2), (2, 1)] {
            assert!(graph.has_edge(u, v), "missing edge {u} -> {v}");
        }
        for (u, v, e) in graph.edges() {
            assert_eq!(
                graph.tail_of_forward_edge(e),
                u,
                "entry point of {u} -> {v}"
            );
            let length = graph.forward_edge(e).edge.attributes.length;
            assert!((110..=112).contains(&length), "{u} -> {v} is {length} m");
        }
    }

    #[test]
    fn a_one_way_road_has_edges_only_in_its_direction() {
        let graph = parse(&[
            nodes(&[1, 2, 3, 4]),
            way(5, &[1, 2], &[("highway", "primary"), ("oneway", "yes")]),
            way(6, &[3, 4], &[("highway", "primary"), ("oneway", "-1")]),
        ]);

        assert!(graph.has_edge(0, 1) && !graph.has_edge(1, 0));
        // reversed to 4-3, so node 4 is numbered before node 3
        assert!(graph.has_edge(2, 3) && !graph.has_edge(3, 2));
    }

    #[test]
    fn a_closed_roundabout_is_one_way() {
        let graph = parse(&[
            nodes(&[1, 2, 3]),
            way(
                5,
                &[1, 2, 3, 1],
                &[("highway", "primary"), ("junction", "roundabout")],
            ),
        ]);

        assert_eq!(graph.count_edges(), 3);
        assert!(graph.has_edge(0, 1) && !graph.has_edge(1, 0));
    }

    #[test]
    fn ways_that_are_not_roads_are_ignored() {
        let graph = parse(&[
            nodes(&[1, 2]),
            way(5, &[1, 2], &[("highway", "footway")]),
            way(6, &[1, 2], &[("building", "yes")]),
        ]);

        assert_eq!(graph.count_vertices(), 0);
    }

    #[test]
    fn a_node_missing_from_the_file_is_a_vertex_without_edges() {
        let graph = parse(&[nodes(&[1, 3]), road(5, &[1, 2, 3])]);

        assert_eq!(graph.count_vertices(), 3);
        assert_eq!(graph.in_degree(1) + graph.out_degree(1), 0);
        assert!(graph.has_edge(0, 2) && graph.has_edge(2, 0));
    }

    #[test]
    fn edges_carry_the_attributes_of_their_road() {
        let graph = parse(&[
            nodes(&[1, 2]),
            way(
                5,
                &[1, 2],
                &[
                    ("highway", "motorway"),
                    ("maxspeed", "120"),
                    ("maxheight", "3,5"),
                ],
            ),
        ]);

        let attributes = &graph.forward_edge(0).edge.attributes;
        assert_eq!(attributes.street_type, StreetType::Motorway);
        assert_eq!(attributes.speed, 120);
        assert_eq!(attributes.max_height, 3.0);
    }

    /// Way 5 runs 1-2-3, way 6 branches off at 2 to 4. Vertices: 1→0, 2→1, 3→2, 4→3.
    fn junction(extra: &[String]) -> OsmGraph {
        let mut parts = vec![nodes(&[1, 2, 3, 4]), road(5, &[1, 2, 3]), road(6, &[2, 4])];
        parts.extend_from_slice(extra);
        parse(&parts)
    }

    #[test]
    fn u_turns_are_forbidden_except_at_dead_ends() {
        let graph = junction(&[]);

        assert_eq!(turn(&graph, 0, 1, 0), TurnType::UTurn);
        assert_eq!(turn(&graph, 3, 1, 3), TurnType::UTurn);
        assert_eq!(turn(&graph, 0, 1, 2), TurnType::None);
        // node 3 is a dead end: turning back is the only way on
        assert_eq!(turn(&graph, 1, 2, 1), TurnType::None);
    }

    #[test]
    fn a_no_turn_restriction_forbids_exactly_that_turn() {
        let graph = junction(&[restriction(5, 2, 6, "no_left_turn")]);

        assert_eq!(turn(&graph, 0, 1, 3), TurnType::NoEntry);
        assert_eq!(turn(&graph, 0, 1, 2), TurnType::None);
        assert_eq!(turn(&graph, 2, 1, 3), TurnType::None, "from the other side");
    }

    #[test]
    fn an_only_restriction_forbids_every_other_turn_from_that_road() {
        let graph = parse(&[
            nodes(&[1, 2, 3, 4]),
            road(5, &[1, 2]),
            road(6, &[2, 3]),
            road(7, &[2, 4]),
            restriction(5, 2, 6, "only_straight_on"),
        ]);

        assert_eq!(turn(&graph, 0, 1, 2), TurnType::StraightOn);
        assert_eq!(turn(&graph, 0, 1, 3), TurnType::NoEntry);
        assert_eq!(turn(&graph, 0, 1, 0), TurnType::NoEntry);
        assert_eq!(turn(&graph, 3, 1, 2), TurnType::None, "from another road");
    }

    #[test]
    fn a_restriction_applies_when_the_target_road_ends_at_the_via_node() {
        // way 6 is drawn towards the junction, 4-2
        let graph = parse(&[
            nodes(&[1, 2, 3, 4]),
            road(5, &[1, 2, 3]),
            road(6, &[4, 2]),
            restriction(5, 2, 6, "no_right_turn"),
        ]);

        assert_eq!(turn(&graph, 0, 1, 3), TurnType::NoEntry);
    }
}
