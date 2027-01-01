// SPDX-License-Identifier: MIT

//! The OSM-specific edge data and turn types of a parsed map. The CRP library itself is
//! generic over both; these only exist so the acceptance test can route on a real map.

use crp_rs::graph::EdgeWeight;
use crp_rs::metric::TurnCost;
use crp_rs::{MAX_WEIGHT, Weight};

/// The edge data of a road parsed from OSM, beyond its length.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct OsmEdge {
    /// The speed limit in km/h, or 0 if unknown.
    pub speed: u8,
    pub street_type: StreetType,
}

impl EdgeWeight for OsmEdge {
    fn calculate_weight(&self) -> f32 {
        0.0
    }
}

/// The OSM `highway` class of a road. Roads of any other class are not parsed.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StreetType {
    Motorway,
    Trunk,
    Primary,
    Secondary,
    Tertiary,
    Unclassified,
    Residential,
    Service,
    MotorwayLink,
    TrunkLink,
    PrimaryLink,
    SecondaryLink,
    TertiaryLink,
    LivingStreet,
    Road,
    #[default]
    Invalid,
}

/// What a turn from an entry point to an exit point of a vertex is.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TurnType {
    LeftTurn,
    RightTurn,
    StraightOn,
    UTurn,
    NoEntry,
    #[default]
    None,
}

/// U-turns and turns into no-entry roads are forbidden; every other turn is free.
impl TurnCost for TurnType {
    fn turn_costs(&self) -> Weight {
        match self {
            Self::UTurn | Self::NoEntry => MAX_WEIGHT,
            _ => 0,
        }
    }
}
