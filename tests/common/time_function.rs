// SPDX-License-Identifier: MIT

use super::{OsmEdge, StreetType};
use crp_rs::graph::EdgeAttributes;
use crp_rs::metric::{CostFunction, TurnCost};
use crp_rs::{MAX_WEIGHT, Weight};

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

impl<T: TurnCost> CostFunction<OsmEdge, T> for TimeFunction {
    #[inline]
    fn weight(&self, attributes: &EdgeAttributes<OsmEdge>) -> Weight {
        let speed = match attributes.weight.speed {
            0 => Self::default_speed(attributes.weight.street_type),
            speed => speed,
        };
        // meters at km/h, in seconds
        let seconds = 3.6 * attributes.length as f32 / speed as f32;
        (seconds as Weight).min(MAX_WEIGHT)
    }
}

#[cfg(test)]
mod tests {
    use super::super::TurnType;
    use super::*;

    fn travel_time(length: u32, speed: u8, street_type: StreetType) -> Weight {
        let mut attributes = EdgeAttributes::from(length);
        attributes.weight = OsmEdge { speed, street_type };
        CostFunction::<OsmEdge, TurnType>::weight(&TimeFunction, &attributes)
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
