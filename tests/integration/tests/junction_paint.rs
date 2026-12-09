//! Nothing is painted through a junction.
//!
//! An OpenDRIVE document such as CARLA's gives its connecting roads painted
//! `<roadMark>`s, which the reader keeps. An HD map has no line where a movement
//! crosses a junction, though: Autoware's Lanelet2 maps bound a lanelet through an
//! intersection with `virtual` lines, and CommonRoad's with `no_marking`. A kerb
//! is still a kerb there.

use ll2_core::map::as_lanelet;
use roadgen_commonroad::ScenarioConfig;
use roadgen_core::prelude::*;
use roadgen_core::IrRef;
use roadgen_integration_tests::{reload_lanelet2_traced, scenarios};

/// The lanes of `map`'s junction connectors and of its arms, each with what the
/// export wrote on its two bounds, through the trace's `lanelet:<id>` link.
fn bounds_by_kind(
    map: &ValidatedMap,
    trace: &roadgen_core::Trace,
    bounds: impl Fn(u64) -> [String; 2],
) -> (Vec<String>, Vec<String>) {
    let (mut connectors, mut arms) = (Vec::new(), Vec::new());
    for lane in map.lanes.iter() {
        let Some(id) = trace
            .links_of(&IrRef::Lane(lane.id.clone()))
            .find_map(|link| link.local.strip_prefix("lanelet:")?.parse().ok())
        else {
            continue;
        };
        let into = if map.is_connector_lane(&lane.id) {
            &mut connectors
        } else {
            &mut arms
        };
        into.extend(bounds(id));
    }
    (connectors, arms)
}

#[test]
fn a_lanelet2_lanelet_through_a_junction_has_virtual_bounds() {
    let map = scenarios::painted_junction();
    let (loaded, trace) = reload_lanelet2_traced(&map);
    let lanelets: std::collections::HashMap<u64, _> = loaded
        .lanelets
        .all()
        .iter()
        .filter_map(as_lanelet)
        .map(|lanelet| (lanelet.id() as u64, lanelet.clone()))
        .collect();
    let (connectors, arms) = bounds_by_kind(&map, &trace, |id| {
        let lanelet = &lanelets[&id];
        [lanelet.left_bound(), lanelet.right_bound()]
            .map(|bound| bound.attributes().read()["type"].value().to_owned())
    });
    assert!(!connectors.is_empty());
    assert!(
        connectors
            .iter()
            .all(|kind| kind == "virtual" || kind == "curbstone"),
        "{connectors:?}"
    );
    assert!(
        arms.iter().any(|kind| kind.starts_with("line_")),
        "{arms:?}"
    );
}

#[test]
fn a_commonroad_lanelet_through_a_junction_has_no_marking() {
    let map = scenarios::painted_junction();
    let config = ScenarioConfig::for_map(&map).with_date("2026-01-01");
    let (scenario, trace) = roadgen_commonroad::to_scenario_traced(&map, &config).unwrap();
    let (connectors, arms) = bounds_by_kind(&map, &trace, |id| {
        let lanelet = scenario.lanelets.iter().find(|l| l.id == id).unwrap();
        [&lanelet.left, &lanelet.right].map(|bound| bound.line_marking.to_owned())
    });
    assert!(!connectors.is_empty());
    assert!(
        connectors
            .iter()
            .all(|marking| marking == "no_marking" || marking == "curb"),
        "{connectors:?}"
    );
    assert!(
        arms.iter()
            .any(|marking| marking == "solid" || marking == "dashed"),
        "{arms:?}"
    );
}
