//! Spatial queries: ray casts, shape casts and overlaps.

mod common;

use bevy::ecs::system::RunSystemOnce;
use bevy::math::Isometry3d;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

/// Runs `f` with a [`SpatialQuery`] of the app's world.
fn query<T: Send + 'static>(
    app: &mut App,
    f: impl Fn(&SpatialQuery) -> T + Send + Sync + 'static,
) -> T {
    app.world_mut()
        .run_system_once(move |q: SpatialQuery| f(&q))
        .expect("the query system runs")
}

/// A static wall of unit thickness whose near face is at `x - 0.5`.
fn wall(app: &mut App, x: f32) -> Entity {
    spawn(
        app,
        (
            Collider::cuboid(1.0, 4.0, 4.0),
            Transform::from_xyz(x, 0.0, 0.0),
        ),
    )
}

/// A weightless dynamic unit cube at `x`.
fn cube(app: &mut App, x: f32) -> Entity {
    spawn(
        app,
        (
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(x, 0.0, 0.0),
        ),
    )
}

fn first_hit_placeholder() -> RayHit {
    RayHit {
        collider: Entity::PLACEHOLDER,
        body: Entity::PLACEHOLDER,
        distance: 0.0,
        point: Vec3::ZERO,
        normal: Vec3::ZERO,
        face_index: None,
        barycentric: None,
        material_index: None,
    }
}

fn cast_x(app: &mut App, filter: QueryFilter) -> Option<RayHit> {
    query(app, move |q| {
        q.cast_ray(Vec3::ZERO, Dir3::X, 100.0, &filter)
    })
}

#[test]
fn rays_hit_the_closest_collider() {
    let mut app = weightless_app();
    let far = wall(&mut app, 10.0);
    let near = cube(&mut app, 5.0);
    step(&mut app, 1);

    let hit = cast_x(&mut app, QueryFilter::default()).expect("a hit");
    assert_eq!((hit.collider, hit.body), (near, near));
    assert!((hit.distance - 4.5).abs() < 1e-4, "{hit:?}");
    assert_near(hit.point, Vec3::new(4.5, 0.0, 0.0), 1e-4);
    assert_near(hit.normal, Vec3::NEG_X, 1e-4);

    let short = query(&mut app, |q| {
        q.cast_ray(Vec3::ZERO, Dir3::X, 4.0, &QueryFilter::default())
    });
    assert_eq!(short, None, "out of range");

    let all = query(&mut app, |q| {
        // Stale contents are replaced.
        let mut hits = vec![first_hit_placeholder()];
        q.ray_hits(
            Vec3::ZERO,
            Dir3::X,
            100.0,
            &QueryFilter::default(),
            &mut hits,
        );
        hits
    });
    let colliders: Vec<_> = all.iter().map(|h| h.collider).collect();
    assert_eq!(colliders, [near, far], "sorted by distance");
    assert!((all[1].distance - 9.5).abs() < 1e-4);
}

#[test]
fn filters_select_what_rays_hit() {
    let mut app = weightless_app();
    let wall = wall(&mut app, 10.0);
    let body = spawn(
        &mut app,
        (RigidBody::Dynamic, Transform::from_xyz(5.0, 0.0, 0.0)),
    );
    let part = app
        .world_mut()
        .spawn((
            Collider::cuboid(1.0, 1.0, 1.0),
            CollisionLayers::new(LayerMask(0b10), LayerMask::ALL),
            ChildOf(body),
        ))
        .id();
    step(&mut app, 1);

    let hit = |app: &mut App, filter: QueryFilter| cast_x(app, filter).map(|h| h.collider);
    let first = cast_x(&mut app, QueryFilter::default()).unwrap();
    assert_eq!((first.collider, first.body), (part, body));
    assert_eq!(
        hit(
            &mut app,
            QueryFilter::default().with_mask(LayerMask::DEFAULT)
        ),
        Some(wall)
    );
    assert_eq!(
        hit(&mut app, QueryFilter::default().with_mask(LayerMask::NONE)),
        None
    );
    assert_eq!(
        hit(&mut app, QueryFilter::default().only_static()),
        Some(wall)
    );
    assert_eq!(
        hit(&mut app, QueryFilter::default().only_dynamic()),
        Some(part)
    );
    assert_eq!(
        hit(&mut app, QueryFilter::default().excluding([part])),
        Some(wall),
        "by collider"
    );
    assert_eq!(
        hit(&mut app, QueryFilter::default().excluding([body])),
        Some(wall),
        "by body"
    );
    assert_eq!(
        hit(&mut app, QueryFilter::default().excluding([body, wall])),
        None
    );
}

#[test]
fn queries_see_the_scene_after_a_step() {
    let mut app = weightless_app();
    let target = cube(&mut app, 5.0);
    assert_eq!(
        cast_x(&mut app, QueryFilter::default()),
        None,
        "not created yet"
    );
    step(&mut app, 1);
    assert_eq!(
        cast_x(&mut app, QueryFilter::default()).map(|h| h.collider),
        Some(target)
    );

    // A moved body is found at its new place after the next step.
    app.world_mut()
        .get_mut::<Transform>(target)
        .unwrap()
        .translation
        .x = 8.0;
    step(&mut app, 1);
    let hit = cast_x(&mut app, QueryFilter::default()).unwrap();
    assert!((hit.distance - 7.5).abs() < 1e-4, "{hit:?}");

    app.world_mut().despawn(target);
    step(&mut app, 1);
    assert_eq!(cast_x(&mut app, QueryFilter::default()), None);
}

#[test]
fn sensors_are_not_hit() {
    let mut app = weightless_app();
    spawn(
        &mut app,
        (
            Collider::cuboid(1.0, 4.0, 4.0),
            Transform::from_xyz(5.0, 0.0, 0.0),
            Sensor,
        ),
    );
    let wall = wall(&mut app, 10.0);
    step(&mut app, 1);
    assert_eq!(
        cast_x(&mut app, QueryFilter::default()).map(|h| h.collider),
        Some(wall)
    );
}

#[test]
fn batched_rays_match_single_rays() {
    let mut app = weightless_app();
    wall(&mut app, 10.0);
    cube(&mut app, 5.0);
    step(&mut app, 1);

    let rays: Vec<RayCast> = (0..8)
        .map(|i| RayCast {
            origin: Vec3::new(0.0, i as f32 * 0.75 - 3.0, 0.0),
            direction: Dir3::X,
            max_distance: 20.0,
        })
        .collect();
    let (batched, single) = query(&mut app, move |q| {
        let filter = QueryFilter::default();
        let mut batched = Vec::new();
        q.cast_rays(&rays, &filter, &mut batched);
        let single: Vec<_> = rays
            .iter()
            .map(|r| q.cast_ray(r.origin, r.direction, r.max_distance, &filter))
            .collect();
        (batched, single)
    });
    assert_eq!(batched, single);
    assert_eq!(
        batched.iter().filter(|h| h.is_some()).count(),
        5,
        "{batched:?}"
    );
}

#[test]
fn shapes_cast_until_they_touch() {
    let mut app = weightless_app();
    let wall = wall(&mut app, 5.0);
    step(&mut app, 1);

    let ball = Collider::sphere(0.5);
    let cast = |app: &mut App, from: Vec3, shape: Collider| {
        query(app, move |q| {
            q.cast_shape(
                &shape,
                Isometry3d::from_translation(from),
                Dir3::X,
                100.0,
                &QueryFilter::default(),
            )
        })
    };
    let hit = cast(&mut app, Vec3::ZERO, ball.clone()).expect("a hit");
    assert_eq!(hit.collider, wall);
    assert!((hit.distance - 4.0).abs() < 1e-3, "{hit:?}");
    assert!(!hit.initial_overlap);
    assert_near(hit.normal, Vec3::NEG_X, 1e-3);

    // A capsule lies along Y, so its radius decides where it stops.
    let capsule = cast(&mut app, Vec3::ZERO, Collider::capsule(0.25, 2.0)).unwrap();
    assert!((capsule.distance - 4.25).abs() < 1e-3, "{capsule:?}");

    let inside = cast(&mut app, Vec3::new(5.0, 0.0, 0.0), ball).unwrap();
    assert!(
        inside.initial_overlap && inside.distance == 0.0,
        "{inside:?}"
    );

    assert_eq!(
        cast(&mut app, Vec3::ZERO, Collider::half_space(Dir3::X)),
        None,
        "half-spaces cannot be cast"
    );
}

#[test]
fn overlaps_find_exactly_the_overlapping_colliders() {
    let mut app = weightless_app();
    let a = cube(&mut app, 0.0);
    let b = cube(&mut app, 1.2);
    cube(&mut app, 3.0);
    step(&mut app, 1);

    let mut found = query(&mut app, |q| {
        let mut out = vec![Entity::PLACEHOLDER];
        q.overlap(
            &Collider::sphere(0.5),
            Isometry3d::from_translation(Vec3::new(0.6, 0.0, 0.0)),
            &QueryFilter::default(),
            &mut out,
        );
        out
    });
    found.sort();
    let mut expected = vec![a, b];
    expected.sort();
    assert_eq!(found, expected);
}

#[test]
fn invalid_queries_find_nothing() {
    let mut app = weightless_app();
    wall(&mut app, 5.0);
    step(&mut app, 1);
    let results = query(&mut app, |q| {
        let filter = QueryFilter::default();
        (
            q.cast_ray(Vec3::NAN, Dir3::X, 10.0, &filter),
            q.cast_ray(Vec3::ZERO, Dir3::X, -1.0, &filter),
            q.cast_shape(
                &Collider::sphere(-1.0),
                Isometry3d::IDENTITY,
                Dir3::X,
                10.0,
                &filter,
            ),
        )
    });
    assert_eq!(results, (None, None, None));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn cylinders_and_cones_work_in_queries() {
    let mut app = weightless_app();
    let wall = wall(&mut app, 5.0);
    let cylinder = spawn(
        &mut app,
        (
            Collider::cylinder(0.5, 2.0),
            Transform::from_xyz(0.0, 0.0, 5.0),
        ),
    );
    let cone = spawn(
        &mut app,
        (
            Collider::cone(1.0, 2.0),
            Transform::from_xyz(0.0, 0.0, -5.0),
        ),
    );
    step(&mut app, 1);

    // Rays hit the curved side of the cylinder and the slanted side of the cone.
    let ray = |app: &mut App, from: Vec3, direction: Dir3| {
        query(app, move |q| {
            q.cast_ray(from, direction, 100.0, &QueryFilter::default())
        })
    };
    let hit = ray(&mut app, Vec3::new(0.0, 0.5, 0.0), Dir3::Z).unwrap();
    assert_eq!(hit.collider, cylinder);
    assert!((hit.distance - 4.5).abs() < 1e-3, "{hit:?}");
    // Halfway up, the cone's radius is 0.5.
    let hit = ray(&mut app, Vec3::ZERO, Dir3::NEG_Z).unwrap();
    assert_eq!(hit.collider, cone);
    assert!((hit.distance - 4.5).abs() < 1e-3, "{hit:?}");

    let cast = query(&mut app, |q| {
        q.cast_shape(
            &Collider::cylinder(0.25, 2.0),
            Isometry3d::IDENTITY,
            Dir3::X,
            100.0,
            &QueryFilter::default(),
        )
    })
    .unwrap();
    assert_eq!(cast.collider, wall);
    assert!((cast.distance - 4.25).abs() < 1e-3, "{cast:?}");

    let found = query(&mut app, |q| {
        let mut out = Vec::new();
        q.overlap(
            &Collider::cone(0.5, 1.0),
            Isometry3d::from_translation(Vec3::new(0.0, 0.0, 4.6)),
            &QueryFilter::default(),
            &mut out,
        );
        out
    });
    assert_eq!(found, vec![cylinder]);
}

#[test]
fn any_hit_casts_find_a_hit() {
    let mut app = weightless_app();
    let near = wall(&mut app, 5.0);
    let far = wall(&mut app, 10.0);
    step(&mut app, 1);
    let hit = cast_x(&mut app, QueryFilter::default().any_hit()).unwrap();
    assert!(hit.collider == near || hit.collider == far);
    assert_eq!(
        cast_x(
            &mut app,
            QueryFilter::default().any_hit().excluding([near, far])
        ),
        None
    );
}

#[test]
fn shape_cast_batches_match_single_casts() {
    let mut app = weightless_app();
    let near = wall(&mut app, 5.0);
    spawn(
        &mut app,
        (
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.0, 0.0, 8.0),
        ),
    );
    step(&mut app, 1);
    let casts = vec![
        ShapeCast {
            shape: Collider::sphere(0.5),
            pose: Isometry3d::IDENTITY,
            direction: Dir3::X,
            max_distance: 100.0,
        },
        ShapeCast {
            shape: Collider::capsule(0.25, 1.0),
            pose: Isometry3d::IDENTITY,
            direction: Dir3::Z,
            max_distance: 100.0,
        },
        ShapeCast {
            shape: Collider::half_space(Dir3::X),
            pose: Isometry3d::IDENTITY,
            direction: Dir3::X,
            max_distance: 100.0,
        },
        ShapeCast {
            shape: Collider::sphere(0.5),
            pose: Isometry3d::IDENTITY,
            direction: Dir3::NEG_X,
            max_distance: 100.0,
        },
    ];
    let (batch, single) = query(&mut app, move |q| {
        let mut out = vec![None; 7];
        q.cast_shapes(&casts, &QueryFilter::default(), &mut out);
        let single: Vec<_> = casts
            .iter()
            .map(|c| {
                q.cast_shape(
                    &c.shape,
                    c.pose,
                    c.direction,
                    c.max_distance,
                    &QueryFilter::default(),
                )
            })
            .collect();
        (out, single)
    });
    assert_eq!(batch, single);
    assert_eq!(batch[0].unwrap().collider, near);
    assert!((batch[1].unwrap().distance - 7.25).abs() < 1e-3);
    assert_eq!(batch[2..], [None, None]);
}

#[test]
fn overlap_batches_list_each_shape_s_colliders() {
    let mut app = weightless_app();
    let a = cube(&mut app, 0.0);
    let b = cube(&mut app, 3.0);
    step(&mut app, 1);
    let at = |x: f32, radius: f32| ShapeOverlap {
        shape: Collider::sphere(radius),
        pose: Isometry3d::from_translation(Vec3::new(x, 0.0, 0.0)),
    };
    let shapes = vec![at(0.0, 0.5), at(20.0, 0.5), at(1.5, 2.0), at(3.0, 0.1)];
    let mut found = query(&mut app, move |q| {
        // Stale contents are replaced.
        let mut out = vec![vec![Entity::PLACEHOLDER]; 6];
        q.overlaps(&shapes, &QueryFilter::default(), &mut out);
        out
    });
    assert_eq!(found.len(), 4);
    found[2].sort();
    let mut both = vec![a, b];
    both.sort();
    assert_eq!(found, vec![vec![a], vec![], both, vec![b]]);
}

#[test]
fn point_queries_find_containing_colliders_and_closest_points() {
    let mut app = test_app();
    let ground = spawn(&mut app, Collider::half_space(Dir3::Y));
    let ball = spawn(
        &mut app,
        (
            RigidBody::Kinematic,
            Collider::sphere(1.0),
            Transform::from_xyz(0.0, 3.0, 0.0),
        ),
    );
    let sensor = spawn(
        &mut app,
        (
            Collider::sphere(1.0),
            Sensor,
            Transform::from_xyz(5.0, 3.0, 0.0),
        ),
    );
    step(&mut app, 1);

    let containing = |app: &mut App, point: Vec3| {
        query(app, move |q| {
            let mut out = vec![Entity::PLACEHOLDER];
            q.colliders_containing_point(point, &QueryFilter::default(), &mut out);
            out
        })
    };
    assert_eq!(containing(&mut app, Vec3::new(0.0, 3.5, 0.0)), [ball]);
    assert_eq!(containing(&mut app, Vec3::new(0.0, -1.0, 0.0)), [ground]);
    assert_eq!(containing(&mut app, Vec3::new(0.0, 1.5, 0.0)), []);
    // Sensors are not query shapes.
    assert_eq!(containing(&mut app, Vec3::new(5.0, 3.0, 0.0)), []);

    let closest = |app: &mut App, collider: Entity, point: Vec3| {
        query(app, move |q| q.closest_point(collider, point))
    };
    let outside = closest(&mut app, ball, Vec3::new(4.0, 3.0, 0.0)).unwrap();
    assert_near(outside.point, Vec3::new(1.0, 3.0, 0.0), 1e-4);
    assert!((outside.distance - 3.0).abs() < 1e-4 && !outside.is_inside());
    let inside = closest(&mut app, ball, Vec3::new(0.2, 3.0, 0.0)).unwrap();
    assert!(inside.is_inside() && inside.point == Vec3::new(0.2, 3.0, 0.0));
    let above = closest(&mut app, ground, Vec3::new(2.0, 4.0, 1.0)).unwrap();
    assert_near(above.point, Vec3::new(2.0, 0.0, 1.0), 1e-4);
    // Unlike scene queries, this works for sensors.
    let near_sensor = closest(&mut app, sensor, Vec3::new(5.0, 6.0, 0.0)).unwrap();
    assert!((near_sensor.distance - 2.0).abs() < 1e-4);
    assert_eq!(closest(&mut app, Entity::PLACEHOLDER, Vec3::ZERO), None);
}

#[test]
fn penetration_separates_overlapping_shapes() {
    let mut app = weightless_app();
    let wall = wall(&mut app, 5.0);
    step(&mut app, 1);
    let penetration = |app: &mut App, x: f32| {
        query(app, move |q| {
            q.penetration(
                &Collider::sphere(0.5),
                Isometry3d::from_translation(Vec3::new(x, 0.0, 0.0)),
                wall,
            )
        })
    };
    // The sphere reaches 0.2 into the wall's near face at x = 4.5.
    let p = penetration(&mut app, 4.2).unwrap();
    assert_near(p.direction.into(), Vec3::NEG_X, 1e-3);
    assert!((p.depth - 0.2).abs() < 1e-3, "{p:?}");
    assert_eq!(penetration(&mut app, 3.0), None);
}

#[test]
fn ray_predicates_skip_rejected_hits() {
    let mut app = weightless_app();
    let near = wall(&mut app, 5.0);
    let far = wall(&mut app, 10.0);
    step(&mut app, 1);
    let first = query(&mut app, move |q| {
        q.cast_ray_predicate(Vec3::ZERO, Dir3::X, 100.0, &QueryFilter::default(), |hit| {
            hit.collider != near
        })
    })
    .unwrap();
    assert_eq!(first.collider, far);
    assert!((first.distance - 9.5).abs() < 1e-4);
}
