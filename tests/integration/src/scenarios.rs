//! The road networks the test suite is built on.
//!
//! Each one is the smallest map that exercises one thing: a straight road, a
//! carriageway each way, several lanes, two roads joined, a split, a merge, a
//! crossroads, a climb. Every test in this crate takes its map from here, so a
//! scenario is described once and checked from several angles.

use roadgen_core::prelude::*;
use roadgen_core::units::GeoOrigin;

/// A Tokyo anchor, so the exported latitudes and longitudes are somewhere real.
pub fn metadata(name: &str) -> MapMetadata {
    MapMetadata {
        name: Some(name.to_owned()),
        origin: GeoOrigin::new(35.68, 139.76, 0.0).unwrap(),
        ..MapMetadata::default()
    }
}

pub fn lane(width: f64, direction: Direction) -> LaneSpec {
    LaneSpec::new(PositiveWidth::new(width).unwrap(), direction)
}

pub fn one_way(count: usize) -> Vec<LaneSpec> {
    (0..count).map(|_| lane(3.5, Direction::Forward)).collect()
}

pub fn two_way() -> Vec<LaneSpec> {
    vec![
        lane(3.5, Direction::Forward),
        lane(3.5, Direction::Backward),
    ]
}

fn finish(builder: MapBuilder) -> ValidatedMap {
    builder
        .finish()
        .expect("the scenario should build")
        .validate()
        .expect("the scenario should validate")
}

/// 1. A single straight road in three dimensions, one lane.
pub fn straight_road() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("straight"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 5.0),
                Point3::new(120.0, 0.0, 5.0),
                one_way(1),
            )
            .unwrap()
            .with_name("main"),
        )
        .unwrap();
    finish(builder)
}

/// 2. One carriageway each way.
pub fn bidirectional_road() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("bidirectional"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(150.0, 0.0, 0.0),
                two_way(),
            )
            .unwrap()
            .with_name("main"),
        )
        .unwrap();
    finish(builder)
}

/// 3. Three lanes one way and one the other, with the markings a real road has.
pub fn multi_lane_road() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("multi-lane"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(200.0, 0.0, 0.0),
                vec![
                    lane(3.5, Direction::Forward).with_markings(
                        BoundaryMarking::new(RoadMarking::Solid, MarkingColor::Yellow),
                        BoundaryMarking::new(RoadMarking::Broken, MarkingColor::White),
                    ),
                    lane(3.5, Direction::Forward).with_markings(
                        BoundaryMarking::new(RoadMarking::Broken, MarkingColor::White),
                        BoundaryMarking::new(RoadMarking::Broken, MarkingColor::White),
                    ),
                    lane(3.25, Direction::Forward).with_markings(
                        BoundaryMarking::new(RoadMarking::Broken, MarkingColor::White),
                        BoundaryMarking::new(RoadMarking::Solid, MarkingColor::White),
                    ),
                    lane(3.5, Direction::Backward),
                ],
            )
            .unwrap()
            .with_name("wide")
            .with_speed_limit(SpeedLimit::from_kph(60.0).unwrap()),
        )
        .unwrap();
    finish(builder)
}

/// 4. Two roads joined end to start, with a bend and a climb — the map the design
///    notes use as their worked example.
pub fn two_roads_joined() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("joined"));
    let a = builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 10.0),
                Point3::new(100.0, 0.0, 12.0),
                two_way(),
            )
            .unwrap()
            .with_name("a"),
        )
        .unwrap();
    let b = builder
        .add_road(
            RoadSpec::line(
                Point3::new(100.0, 0.0, 12.0),
                Point3::new(200.0, 50.0, 15.0),
                two_way(),
            )
            .unwrap()
            .with_name("b"),
        )
        .unwrap();
    builder.connect(&a, &b).unwrap();
    finish(builder)
}

/// Two roads joined with no change of heading, so every vertex of the two formats
/// has to land in the same place.
pub fn two_roads_in_line() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("in-line"));
    let a = builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 10.0),
                Point3::new(100.0, 0.0, 12.0),
                two_way(),
            )
            .unwrap()
            .with_name("a"),
        )
        .unwrap();
    let b = builder
        .add_road(
            RoadSpec::line(
                Point3::new(100.0, 0.0, 12.0),
                Point3::new(200.0, 0.0, 14.0),
                two_way(),
            )
            .unwrap()
            .with_name("b"),
        )
        .unwrap();
    builder.connect(&a, &b).unwrap();
    finish(builder)
}

/// 5. One road fanning out into two through a junction.
pub fn split() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("split"));
    let trunk = builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(100.0, 0.0, 0.0),
                one_way(1),
            )
            .unwrap()
            .with_name("trunk"),
        )
        .unwrap();
    let straight_on = builder
        .add_road(
            RoadSpec::line(
                Point3::new(130.0, 0.0, 0.0),
                Point3::new(230.0, 0.0, 0.0),
                one_way(1),
            )
            .unwrap()
            .with_name("straight_on"),
        )
        .unwrap();
    let slip = builder
        .add_road(
            RoadSpec::line(
                Point3::new(130.0, -25.0, 0.0),
                Point3::new(200.0, -80.0, 0.0),
                one_way(1),
            )
            .unwrap()
            .with_name("slip"),
        )
        .unwrap();
    let junction = builder.add_junction(Some("fork"));
    builder
        .connect_via(&junction, &trunk, &straight_on)
        .unwrap();
    builder.connect_via(&junction, &trunk, &slip).unwrap();
    finish(builder)
}

/// 6. Two roads coming together into one through a junction.
pub fn merge() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("merge"));
    let main = builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(100.0, 0.0, 0.0),
                one_way(1),
            )
            .unwrap()
            .with_name("main"),
        )
        .unwrap();
    let on_ramp = builder
        .add_road(
            RoadSpec::line(
                Point3::new(20.0, -60.0, 0.0),
                Point3::new(100.0, -20.0, 0.0),
                one_way(1),
            )
            .unwrap()
            .with_name("on_ramp"),
        )
        .unwrap();
    let onward = builder
        .add_road(
            RoadSpec::line(
                Point3::new(130.0, 0.0, 0.0),
                Point3::new(230.0, 0.0, 0.0),
                one_way(1),
            )
            .unwrap()
            .with_name("onward"),
        )
        .unwrap();
    let junction = builder.add_junction(Some("merge"));
    builder.connect_via(&junction, &main, &onward).unwrap();
    builder.connect_via(&junction, &on_ramp, &onward).unwrap();
    finish(builder)
}

/// 7. A four-way crossroads: four two-way approaches, every turn enumerated.
pub fn crossroads() -> ValidatedMap {
    finish(crossroads_builder("crossroads", 70.0))
}

/// The same crossroads, with arms `reach` metres long, before it is finished.
///
/// Long arms are what give a test frontages worth generating on; taking the builder
/// back is what lets a caller add to the map before it is validated.
pub fn crossroads_builder(name: &str, reach: f64) -> MapBuilder {
    let mut builder = MapBuilder::new(metadata(name));
    // Each approach points at the centre, so all four meet at their `End`.
    let arms = [
        (
            "north",
            Point3::new(0.0, reach, 0.0),
            Point3::new(0.0, 14.0, 0.0),
        ),
        (
            "east",
            Point3::new(reach, 0.0, 0.0),
            Point3::new(14.0, 0.0, 0.0),
        ),
        (
            "south",
            Point3::new(0.0, -reach, 0.0),
            Point3::new(0.0, -14.0, 0.0),
        ),
        (
            "west",
            Point3::new(-reach, 0.0, 0.0),
            Point3::new(-14.0, 0.0, 0.0),
        ),
    ];
    let mut roads = Vec::new();
    for (name, start, end) in arms {
        roads.push(
            builder
                .add_road(
                    RoadSpec::line(start, end, two_way())
                        .unwrap()
                        .with_name(name),
                )
                .unwrap(),
        );
    }
    let junction = builder.add_junction(Some("x"));
    for (index, from) in roads.iter().enumerate() {
        for to in roads.iter().skip(index + 1) {
            builder
                .connect_ends(from, RoadEnd::End, to, RoadEnd::End, Some(&junction))
                .unwrap();
        }
    }
    builder
}

/// 8. A road that climbs, then levels off, then climbs again.
pub fn graded_road() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("graded"));
    builder
        .add_road(
            RoadSpec::new(
                Curve3::polyline([
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(100.0, 0.0, 6.0),
                    Point3::new(200.0, 0.0, 6.0),
                    Point3::new(300.0, 0.0, 15.0),
                ])
                .unwrap(),
                two_way(),
            )
            .with_name("hill"),
        )
        .unwrap();
    finish(builder)
}

/// A road given as a polyline that actually bends — 37° left, 37° right, 45°
/// right — so its vertices are corners. Each is rounded into an arc the way a joint
/// between two roads is, which is what lets every format agree on it.
pub fn bent_polyline() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("bent"));
    builder
        .add_road(
            RoadSpec::new(
                Curve3::polyline([
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(60.0, 0.0, 1.0),
                    Point3::new(100.0, 30.0, 2.0),
                    Point3::new(160.0, 30.0, 3.0),
                    Point3::new(200.0, -10.0, 4.0),
                ])
                .unwrap(),
                two_way(),
            )
            .with_name("wiggle"),
        )
        .unwrap();
    finish(builder)
}

/// A proper alignment: straight, transition, bend, transition, straight.
///
/// The transitions are clothoids, which is how a road actually enters a bend — and
/// the reason OpenDRIVE has a `<spiral>` element at all.
pub fn spiral_transition_road() -> ValidatedMap {
    spiral_transition("spiral", 4.0, two_way())
}

/// [`spiral_transition_road`] as a street, level, with a sidewalk at each kerb.
pub fn spiral_transition_street() -> ValidatedMap {
    spiral_transition("sweep_street", 0.0, sidewalk_street())
}

/// Two driving lanes, one each way, each with a sidewalk at its kerb.
pub fn sidewalk_street() -> Vec<LaneSpec> {
    vec![
        lane(3.5, Direction::Backward),
        lane(2.0, Direction::Backward).with_type(LaneType::Sidewalk),
        lane(3.5, Direction::Forward),
        lane(2.0, Direction::Forward).with_type(LaneType::Sidewalk),
    ]
}

fn spiral_transition(name: &str, height: f64, lanes: Vec<LaneSpec>) -> ValidatedMap {
    let radius = 120.0;
    let alignment = Alignment::new(Point3::new(0.0, 0.0, height), 0.0)
        .line(80.0, 1.0)
        .unwrap()
        .spiral(60.0, 1.0 / radius, 1.0)
        .unwrap()
        .arc(140.0, 1.0 / radius, 2.0)
        .unwrap()
        .spiral(60.0, 0.0, 1.0)
        .unwrap()
        .line(80.0, 1.0)
        .unwrap()
        .finish()
        .unwrap();

    let mut builder = MapBuilder::new(metadata(name));
    builder
        .add_road(
            RoadSpec::new(alignment, lanes)
                .with_name("sweep")
                .with_speed_limit(SpeedLimit::from_kph(80.0).unwrap()),
        )
        .unwrap();
    finish(builder)
}

/// A bend banked the way a fast one is: level on the approach, rolled through the
/// curve, level again on the way out.
pub fn banked_curve() -> ValidatedMap {
    let radius = 150.0;
    let alignment = Alignment::new(Point3::new(0.0, 0.0, 0.0), 0.0)
        .line(50.0, 0.0)
        .unwrap()
        .spiral(50.0, 1.0 / radius, 0.0)
        .unwrap()
        .arc(120.0, 1.0 / radius, 0.0)
        .unwrap()
        .finish()
        .unwrap();
    // Flat to the start of the transition, rolled by the time the bend proper
    // begins, and held through it. The left side rises, which for a left-hand bend
    // is the outside going down — a right-hand bend would use the opposite sign.
    let superelevation =
        Poly3Profile::piecewise_linear([(0.0, 0.0), (50.0, 0.0), (100.0, -0.06), (220.0, -0.06)])
            .unwrap();

    let mut builder = MapBuilder::new(metadata("banked"));
    builder
        .add_road(
            RoadSpec::new(alignment, two_way())
                .with_name("bend")
                .with_superelevation(superelevation),
        )
        .unwrap();
    finish(builder)
}

/// A lane drop: three lanes one way, the outer one tapering away and then ending.
///
/// This is both halves of a changing cross-section at once. The taper is a width
/// profile — the lane stays one lane while it narrows — and the drop is a second
/// cross-section, because past it there is one lane fewer.
pub fn lane_drop() -> ValidatedMap {
    let taper_start = 120.0;
    let drop = 200.0;
    let outer = lane(3.5, Direction::Forward).with_width_profile(
        WidthProfile::tapered(
            taper_start,
            drop - taper_start,
            PositiveWidth::new(3.5).unwrap(),
            PositiveWidth::new(0.4).unwrap(),
            Taper::Smooth,
        )
        .unwrap(),
    );

    let mut builder = MapBuilder::new(metadata("lane-drop"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(320.0, 0.0, 0.0),
                vec![
                    lane(3.5, Direction::Forward),
                    lane(3.5, Direction::Forward),
                    outer,
                ],
            )
            .unwrap()
            .with_name("wide")
            // Past the drop the outer lane is gone and two remain.
            .with_cross_section(
                drop,
                vec![lane(3.5, Direction::Forward), lane(3.5, Direction::Forward)],
            ),
        )
        .unwrap();
    finish(builder)
}

/// A two-way road whose forward driving lane becomes a cycle lane halfway along,
/// while the backward lane stays a driving lane all the way.
///
/// The forward lane does not carry on: a cycle lane is not more of the same lane, so
/// the IR has no connection across the boundary on that side — and nothing at all
/// from the first section's forward carriageway.
pub fn lane_type_change() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("lane-type-change"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(200.0, 0.0, 0.0),
                two_way(),
            )
            .unwrap()
            .with_name("r")
            .with_cross_section(
                100.0,
                vec![
                    lane(3.5, Direction::Forward).with_type(LaneType::Biking),
                    lane(3.5, Direction::Backward),
                ],
            ),
        )
        .unwrap();
    finish(builder)
}

/// A two-way road whose backward carriageway loses a lane: two lanes run backward
/// past station 100 and one before it, so traffic running backward — from the far
/// end — finds its outer lane ending at the boundary.
pub fn backward_lane_drop() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("backward-lane-drop"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(200.0, 0.0, 0.0),
                two_way(),
            )
            .unwrap()
            .with_name("r")
            .with_cross_section(
                100.0,
                vec![
                    lane(3.5, Direction::Forward),
                    lane(3.5, Direction::Backward),
                    lane(3.5, Direction::Backward),
                ],
            ),
        )
        .unwrap();
    finish(builder)
}

/// A carriageway that widens out into a lay-by and narrows back again, without ever
/// changing how many lanes it has.
pub fn widening_road() -> ValidatedMap {
    let shoulder = lane(2.0, Direction::Forward)
        .with_type(LaneType::Shoulder)
        .with_width_profile(
            WidthProfile::new(
                [
                    (0.0, PositiveWidth::new(2.0).unwrap()),
                    (60.0, PositiveWidth::new(2.0).unwrap()),
                    (100.0, PositiveWidth::new(5.0).unwrap()),
                    (160.0, PositiveWidth::new(5.0).unwrap()),
                    (200.0, PositiveWidth::new(2.0).unwrap()),
                ],
                Taper::Linear,
            )
            .unwrap(),
        );

    let mut builder = MapBuilder::new(metadata("widening"));
    builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(260.0, 0.0, 0.0),
                vec![lane(3.5, Direction::Forward), shoulder],
            )
            .unwrap()
            .with_name("layby"),
        )
        .unwrap();
    finish(builder)
}

/// A crossroads with the traffic control a real one has: stop lines, lights and a
/// right of way. Used to check that semantics reach the Lanelet2 map.
pub fn controlled_crossroads() -> ValidatedMap {
    let mut builder = MapBuilder::new(metadata("controlled"));
    let arms = [
        (
            "north",
            Point3::new(0.0, 70.0, 0.0),
            Point3::new(0.0, 14.0, 0.0),
        ),
        (
            "east",
            Point3::new(70.0, 0.0, 0.0),
            Point3::new(14.0, 0.0, 0.0),
        ),
    ];
    let mut roads = Vec::new();
    for (name, start, end) in arms {
        roads.push(
            builder
                .add_road(
                    RoadSpec::line(start, end, two_way())
                        .unwrap()
                        .with_name(name),
                )
                .unwrap(),
        );
    }
    let junction = builder.add_junction(Some("x"));
    builder
        .connect_ends(
            &roads[0],
            RoadEnd::End,
            &roads[1],
            RoadEnd::End,
            Some(&junction),
        )
        .unwrap();

    let north_approach = LaneRef::new(roads[0].clone(), 0);
    let east_approach = LaneRef::new(roads[1].clone(), 0);
    let stop_line = builder
        .add_stop_line(&north_approach, LaneEnd::End)
        .unwrap();
    let light = builder
        .add_traffic_light(&north_approach, LaneEnd::End, 5.0)
        .unwrap();
    builder.add_traffic_light_rule(
        vec![light],
        Some(stop_line.clone()),
        vec![north_approach.clone()],
    );
    builder.add_right_of_way(vec![east_approach], vec![north_approach], Some(stop_line));
    builder.add_crosswalk(&roads[0], 0.8, 4.0).unwrap();
    finish(builder)
}

/// A four-way crossroads of streets with a pavement down each side, so the
/// generator lays a pavement round every corner of the junction.
///
/// The arms are not all drawn towards the centre: west and south end at the
/// junction, east and north start there. Which end of a road meets the junction
/// decides which of its pavements faces which corner, and so whether the pavement
/// round a corner runs from a sidewalk *arriving* at the junction or from one
/// *leaving* it — which a format whose lanes are one way has to get right.
///
/// `handedness` is the side traffic keeps to. It moves every lane to the other side
/// of the reference line, and every pavement with it, so the same street makes the
/// corners join the opposite sidewalks.
pub fn sidewalk_crossroads(handedness: TrafficHandedness) -> ValidatedMap {
    let name = match handedness {
        TrafficHandedness::RightHand => "sidewalks",
        TrafficHandedness::LeftHand => "sidewalks_lht",
    };
    let (builder, _) = sidewalk_crossroads_builder(handedness, name, false);
    finish(builder)
}

/// The sidewalk crossroads of [`sidewalk_crossroads`] with a solid white line along
/// every edge of its junction's connectors, as an OpenDRIVE document such as CARLA's
/// paints the connecting roads it describes, though nothing is painted on the ground.
pub fn painted_junction() -> ValidatedMap {
    let mut map =
        UnvalidatedMap::from_map(sidewalk_crossroads(TrafficHandedness::RightHand).into_map());
    let connectors: Vec<RoadId> = map
        .as_map()
        .roads
        .iter()
        .filter(|road| road.is_connector())
        .map(|road| road.id.clone())
        .collect();
    let paint = BoundaryMarking::new(RoadMarking::Solid, MarkingColor::White);
    for lane in map.as_map_mut().lanes.iter_mut() {
        if connectors.contains(&lane.road) {
            lane.left_marking = paint;
            lane.right_marking = paint;
        }
    }
    map.validate().expect("painting a line changes no geometry")
}

/// The sidewalk crossroads of [`sidewalk_crossroads`] with a crosswalk across every
/// arm at the mouth of the junction, and one more half way along the west arm.
///
/// Each crosswalk at the junction is 4 m wide and stands a little under 3 m back
/// from the mouth, as one does to leave a turning car room to wait; at 95 % of the
/// way along an arm that ends at the junction, and 5 % of the way along one that
/// starts there. The one half way along the west arm is a mid-block crossing, which
/// a format that puts crossings at junctions has to do something about.
///
/// The arms are returned west, east, north, south.
pub fn crosswalk_crossroads(handedness: TrafficHandedness) -> (ValidatedMap, [RoadId; 4]) {
    let name = match handedness {
        TrafficHandedness::RightHand => "crosswalks",
        TrafficHandedness::LeftHand => "crosswalks_lht",
    };
    let (mut builder, arms) = sidewalk_crossroads_builder(handedness, name, false);
    let [west, east, north, south] = &arms;
    for (arm, fraction) in [(west, 0.95), (east, 0.05), (north, 0.05), (south, 0.95)] {
        builder.add_crosswalk(arm, fraction, 4.0).unwrap();
    }
    builder.add_crosswalk(west, 0.5, 4.0).unwrap();
    (finish(builder), arms)
}

/// The crosswalk crossroads of [`crosswalk_crossroads`] with a traffic light, a stop
/// line and a traffic-light rule on every approach: a signalised junction with a
/// pedestrian crossing across every arm, which in SUMO is a light whose program has
/// both vehicle and crossing links.
///
/// The arms are returned west, east, north, south.
pub fn signalised_crosswalk_crossroads(
    handedness: TrafficHandedness,
) -> (ValidatedMap, [RoadId; 4]) {
    let name = match handedness {
        TrafficHandedness::RightHand => "signalised_crosswalks",
        TrafficHandedness::LeftHand => "signalised_crosswalks_lht",
    };
    let (mut builder, arms) = sidewalk_crossroads_builder(handedness, name, false);
    let [west, east, north, south] = &arms;
    for (arm, fraction) in [(west, 0.95), (east, 0.05), (north, 0.05), (south, 0.95)] {
        builder.add_crosswalk(arm, fraction, 4.0).unwrap();
    }
    builder.add_crosswalk(west, 0.5, 4.0).unwrap();
    // West and south end at the junction, so their forward driving lane (the third
    // of the cross-section) runs into it at its end; east and north start there, so
    // it is their backward driving lane (the first), at its start.
    for (arm, index, end) in [
        (west, 2, LaneEnd::End),
        (south, 2, LaneEnd::End),
        (east, 0, LaneEnd::Start),
        (north, 0, LaneEnd::Start),
    ] {
        let approach = LaneRef::new(arm.clone(), index);
        let stop_line = builder.add_stop_line(&approach, end).unwrap();
        let light = builder.add_traffic_light(&approach, end, 5.0).unwrap();
        builder.add_traffic_light_rule(vec![light], Some(stop_line), vec![approach]);
    }
    (finish(builder), arms)
}

/// [`crosswalk_crossroads`] with the west arm one-way, towards the junction, and
/// without the crosswalk half way along it: a footway at each kerb and a single
/// driving lane between them, so the pavement on the far kerb runs against the
/// traffic and is a backward lane of its own — in SUMO, an edge with nothing on it
/// but a footway, which a crossing has no vehicle lane on to cross.
///
/// The arms are returned west, east, north, south.
pub fn one_way_crosswalk_crossroads(handedness: TrafficHandedness) -> (ValidatedMap, [RoadId; 4]) {
    let name = match handedness {
        TrafficHandedness::RightHand => "crosswalks_one_way",
        TrafficHandedness::LeftHand => "crosswalks_one_way_lht",
    };
    let (mut builder, arms) = sidewalk_crossroads_builder(handedness, name, true);
    let [west, east, north, south] = &arms;
    for (arm, fraction) in [(west, 0.95), (east, 0.05), (north, 0.05), (south, 0.95)] {
        builder.add_crosswalk(arm, fraction, 4.0).unwrap();
    }
    (finish(builder), arms)
}

/// The builder of [`sidewalk_crossroads`], with its four arms — west, east, north,
/// south — so that more can be put on them.
fn sidewalk_crossroads_builder(
    handedness: TrafficHandedness,
    name: &str,
    one_way_west: bool,
) -> (MapBuilder, [RoadId; 4]) {
    let mut builder = MapBuilder::new(MapMetadata {
        handedness,
        ..metadata(name)
    });
    let one_way = || {
        vec![
            lane(2.0, Direction::Backward).with_type(LaneType::Sidewalk),
            lane(3.5, Direction::Forward),
            lane(2.0, Direction::Forward).with_type(LaneType::Sidewalk),
        ]
    };
    let junction = builder.add_junction(Some("x"));
    let mut arm = |name: &str, from: (f64, f64), to: (f64, f64)| {
        let lanes = if one_way_west && name == "west" {
            one_way()
        } else {
            sidewalk_street()
        };
        builder
            .add_road(
                RoadSpec::line(
                    Point3::new(from.0, from.1, 0.0),
                    Point3::new(to.0, to.1, 0.0),
                    lanes,
                )
                .unwrap()
                .with_name(name),
            )
            .unwrap()
    };
    let west = arm("west", (-70.0, 0.0), (-14.0, 0.0));
    let east = arm("east", (14.0, 0.0), (70.0, 0.0));
    let north = arm("north", (0.0, 14.0), (0.0, 70.0));
    let south = arm("south", (0.0, -70.0), (0.0, -14.0));
    let arms = [
        (&west, RoadEnd::End),
        (&east, RoadEnd::Start),
        (&north, RoadEnd::Start),
        (&south, RoadEnd::End),
    ];
    for (index, (from, from_end)) in arms.iter().enumerate() {
        for (to, to_end) in arms.iter().skip(index + 1) {
            builder
                .connect_ends(from, *from_end, to, *to_end, Some(&junction))
                .unwrap();
        }
    }
    (builder, [west, east, north, south])
}
