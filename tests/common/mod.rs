// SPDX-License-Identifier: MIT

//! Everything the acceptance test needs to route on a real map, but the CRP library does
//! not: an OSM parser with its edge data and turn types, and a travel-time metric.

// the e2e test uses only part of it
#![allow(dead_code, unused_imports)]

mod osm_parser;
mod osm_types;
mod time_function;

pub use osm_parser::*;
pub use osm_types::*;
pub use time_function::*;
