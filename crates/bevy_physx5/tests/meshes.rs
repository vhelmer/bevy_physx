//! Mesh colliders: convex hulls, triangle meshes and height fields.

mod common;

use bevy::asset::AssetPlugin;
use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

/// A test app with assets, so that mesh colliders are cooked.
fn app() -> App {
    let mut app = test_app_with_plugins(
        PhysicsPlugin {
            worker_threads: 0,
            ..default()
        },
        AssetPlugin::default(),
    );
    app.init_asset::<Mesh>();
    app
}

/// Settings for meshes cooked ahead of time: CUDA scenes need the extra GPU data.
fn cooking(app: &App) -> MeshCookingSettings {
    MeshCookingSettings {
        gpu: stats(app).gpu_active,
        ..default()
    }
}

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

fn add(app: &mut App, mesh: ColliderMesh) -> Handle<ColliderMesh> {
    app.world_mut()
        .resource_mut::<Assets<ColliderMesh>>()
        .add(mesh)
}

/// Steps until every collider is built or has an error. Cooking runs on another
/// thread, so this waits in real time as well.
fn wait_for(app: &mut App, colliders: &[Entity]) {
    for _ in 0..500 {
        if colliders
            .iter()
            .all(|&c| has::<ColliderOf>(app, c) || has::<PhysicsError>(app, c))
        {
            return;
        }
        step(app, 1);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    panic!("colliders were never built");
}

fn unit_cube_points() -> Vec<Vec3> {
    (0..8)
        .map(|i| {
            let c = |bit| if i & bit == 0 { -0.5 } else { 0.5 };
            Vec3::new(c(1), c(2), c(4))
        })
        .collect()
}

/// A static floor of two triangles, 20 x 20, at y = 0.
fn floor_mesh() -> ColliderMesh {
    ColliderMesh::triangles(
        [
            Vec3::new(-10.0, 0.0, -10.0),
            Vec3::new(10.0, 0.0, -10.0),
            Vec3::new(10.0, 0.0, 10.0),
            Vec3::new(-10.0, 0.0, 10.0),
        ],
        [[0, 2, 1], [0, 3, 2]],
    )
}

fn error(app: &App, entity: Entity) -> String {
    get::<PhysicsError>(app, entity).message
}

#[test]
fn convex_hulls_behave_like_their_primitive() {
    let mut app = app();
    let hull = add(&mut app, ColliderMesh::convex_hull(unit_cube_points()));
    let ground = spawn(&mut app, Collider::half_space(Dir3::Y));
    let mesh_cube = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::Mesh(hull.clone()),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ),
    );
    let box_cube = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(3.0, 2.0, 0.0),
        ),
    );
    // Twice the size: eight times the mass.
    let big = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::Mesh(hull),
            Transform::from_xyz(-3.0, 2.0, 0.0).with_scale(Vec3::splat(2.0)),
        ),
    );
    wait_for(&mut app, &[mesh_cube, big, ground]);
    step(&mut app, 128);

    assert!((translation(&app, mesh_cube).y - 0.5).abs() < 0.02);
    assert!((translation(&app, box_cube).y - 0.5).abs() < 0.02);
    assert!((translation(&app, big).y - 1.0).abs() < 0.02);

    for e in [mesh_cube, box_cube, big] {
        app.world_mut()
            .commands()
            .entity(e)
            .apply_impulse(Vec3::Y * 8.0);
    }
    app.world_mut().flush();
    step(&mut app, 1);
    let v = |e| get::<LinearVelocity>(&app, e).0.y;
    assert!((v(mesh_cube) - v(box_cube)).abs() < 1e-3, "same mass");
    // Gravity takes the same from both; the impulse gives an eighth to the big one.
    assert!(
        (v(mesh_cube) - v(big) - 7.0).abs() < 1e-2,
        "{} {}",
        v(mesh_cube),
        v(big)
    );
}

#[test]
fn bodies_rest_on_triangle_meshes_and_roll_down_height_fields() {
    let mut app = app();
    let floor = add(&mut app, floor_mesh());
    // Rises by 4 m along X over 10 m.
    let (rows, columns) = (11, 3);
    let heights: Vec<f32> = (0..rows * columns)
        .map(|i| (i / columns) as f32 * 0.4)
        .collect();
    let slope = add(
        &mut app,
        ColliderMesh::height_field(rows, columns, heights, Vec2::new(10.0, 4.0)),
    );
    let floor = spawn(&mut app, Collider::Mesh(floor));
    let slope = spawn(
        &mut app,
        (Collider::Mesh(slope), Transform::from_xyz(30.0, 0.0, 0.0)),
    );
    let resting = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ),
    );
    // Above the middle of the slope, at a height of 2 m.
    let rolling = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(30.0, 3.0, 0.0),
        ),
    );
    wait_for(&mut app, &[floor, slope]);
    assert_eq!(get::<ColliderOf>(&app, floor).body(), floor);
    step(&mut app, 128);

    assert!((translation(&app, resting).y - 0.5).abs() < 0.02);
    let p = translation(&app, rolling);
    assert!(p.x < 28.0, "rolled down towards -X: {p}");
    assert!(p.y > 0.0 && p.y < 3.0, "on the slope: {p}");
}

#[test]
fn colliders_wait_for_cooking_without_errors() {
    let mut app = app();
    let hull = add(&mut app, ColliderMesh::convex_hull(unit_cube_points()));
    let cube = spawn(&mut app, (RigidBody::Dynamic, Collider::Mesh(hull)));
    for _ in 0..500 {
        assert!(!has::<PhysicsError>(&app, cube));
        if has::<ColliderOf>(&app, cube) {
            return;
        }
        step(&mut app, 1);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    panic!("the collider was never built");
}

#[test]
fn invalid_meshes_report_errors() {
    let mut app = app();
    let meshes = [
        ColliderMesh::convex_hull([Vec3::ZERO, Vec3::X, Vec3::Y]),
        ColliderMesh::convex_hull([Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::NAN]),
        ColliderMesh::triangles([Vec3::ZERO, Vec3::X, Vec3::Y], [[0, 1, 3]]),
        ColliderMesh::height_field(2, 2, [0.0; 3], Vec2::ONE),
        ColliderMesh::height_field(2, 2, [0.0; 4], Vec2::ZERO),
    ];
    let colliders: Vec<Entity> = meshes
        .into_iter()
        .map(|mesh| {
            let handle = add(&mut app, mesh);
            spawn(&mut app, Collider::Mesh(handle))
        })
        .collect();
    wait_for(&mut app, &colliders);
    for c in colliders {
        assert!(has::<PhysicsError>(&app, c), "{c}");
        assert!(!has::<ColliderOf>(&app, c));
    }
}

#[test]
fn triangle_meshes_are_only_for_static_and_kinematic_bodies() {
    let mut app = app();
    let floor = add(&mut app, floor_mesh());
    let body = spawn(&mut app, (RigidBody::Dynamic, Collider::Mesh(floor)));
    wait_for(&mut app, &[body]);
    assert!(
        error(&app, body).contains("static or kinematic"),
        "{}",
        error(&app, body)
    );

    app.world_mut()
        .entity_mut(body)
        .insert(RigidBody::Kinematic);
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, body));
    assert!(has::<ColliderOf>(&app, body));

    app.world_mut().entity_mut(body).insert(RigidBody::Dynamic);
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, body));
    assert!(!has::<ColliderOf>(&app, body));
    assert_eq!(stats(&app).physx_reports, 0, "rejected before PhysX");
}

#[test]
fn changing_the_asset_rebuilds_its_colliders() {
    let mut app = app();
    let hull = add(&mut app, ColliderMesh::convex_hull(unit_cube_points()));
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let cube = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::Mesh(hull.clone()),
            Transform::from_xyz(0.0, 0.5, 0.0),
        ),
    );
    wait_for(&mut app, &[cube]);
    step(&mut app, 32);
    assert!((translation(&app, cube).y - 0.5).abs() < 0.02);

    // Twice as tall: the cube is pushed up to rest on its new bottom face.
    let tall: Vec<Vec3> = unit_cube_points()
        .into_iter()
        .map(|p| p * Vec3::new(1.0, 2.0, 1.0))
        .collect();
    *app.world_mut()
        .resource_mut::<Assets<ColliderMesh>>()
        .get_mut(&hull)
        .unwrap() = ColliderMesh::convex_hull(tall);
    for _ in 0..500 {
        step(&mut app, 1);
        if translation(&app, cube).y > 0.9 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    step(&mut app, 64);
    assert!(
        (translation(&app, cube).y - 1.0).abs() < 0.02,
        "{}",
        translation(&app, cube)
    );
}

#[test]
fn queries_hit_mesh_colliders() {
    let mut app = app();
    let floor_mesh = add(&mut app, floor_mesh());
    let hull = add(&mut app, ColliderMesh::convex_hull(unit_cube_points()));
    let floor = spawn(&mut app, Collider::Mesh(floor_mesh.clone()));
    // Far away; only makes sure the hull is created before querying.
    let far = spawn(
        &mut app,
        (
            Collider::Mesh(hull.clone()),
            Transform::from_xyz(100.0, 0.0, 0.0),
        ),
    );
    wait_for(&mut app, &[floor, far]);
    step(&mut app, 1);

    let (ray, swept, triangles, unknown) = app
        .world_mut()
        .run_system_once(move |q: SpatialQuery| {
            let filter = QueryFilter::default();
            let cast = |shape: &Collider| {
                q.cast_shape(
                    shape,
                    Isometry3d::from_translation(Vec3::Y * 5.0),
                    Dir3::NEG_Y,
                    10.0,
                    &filter,
                )
            };
            (
                q.cast_ray(Vec3::Y * 5.0, Dir3::NEG_Y, 10.0, &filter),
                cast(&Collider::Mesh(hull.clone())),
                cast(&Collider::Mesh(floor_mesh.clone())),
                cast(&Collider::Mesh(Handle::default())),
            )
        })
        .unwrap();
    let ray = ray.expect("the ray hits the floor");
    assert_eq!(ray.collider, floor);
    assert!((ray.distance - 5.0).abs() < 1e-4);
    let swept = swept.expect("the hull hits the floor");
    assert_eq!(swept.collider, floor);
    assert!((swept.distance - 4.5).abs() < 5e-3, "{swept:?}");
    assert_eq!(triangles, None, "triangle meshes cannot be cast");
    assert_eq!(unknown, None, "a mesh that was never created finds nothing");
}

#[test]
fn collider_constructors_build_colliders_from_render_meshes() {
    let mut app = app();
    let mesh = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(Cuboid::new(1.0, 1.0, 1.0));
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let cube = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Mesh3d(mesh),
            ColliderConstructor::ConvexHull,
            Transform::from_xyz(0.0, 2.0, 0.0),
        ),
    );
    step(&mut app, 1);
    assert!(!has::<ColliderConstructor>(&app, cube));
    assert!(matches!(get::<Collider>(&app, cube), Collider::Mesh(_)));
    wait_for(&mut app, &[cube]);
    step(&mut app, 128);
    assert!((translation(&app, cube).y - 0.5).abs() < 0.02);
}

/// The kind of mesh collider `entity` was given, if any.
fn built_kind(app: &App, entity: Entity) -> Option<ColliderMeshKind> {
    let Collider::Mesh(handle) = app.world().get::<Collider>(entity)? else {
        return None;
    };
    let meshes = app.world().resource::<Assets<ColliderMesh>>();
    meshes.get(handle).map(ColliderMesh::kind)
}

#[test]
fn hierarchy_constructors_build_colliders_for_a_whole_scene() {
    let mut app = app();
    let cube = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(Cuboid::new(1.0, 1.0, 1.0));
    let mesh = |app: &mut App, name: &str, parent: Entity| {
        spawn(
            app,
            (
                Name::new(name.to_owned()),
                Mesh3d(cube.clone()),
                ChildOf(parent),
            ),
        )
    };
    let level = spawn(
        &mut app,
        ColliderConstructorHierarchy::new(ColliderConstructor::Triangles)
            .with_constructor_for("Crate", ColliderConstructor::ConvexHull)
            .without_collider_for("Decoration"),
    );
    let floor = mesh(&mut app, "Floor", level);
    // glTF names the node, which is the parent of the mesh entity.
    let crate_node = spawn(&mut app, (Name::new("Crate"), ChildOf(level)));
    let crate_mesh = mesh(&mut app, "Crate.0", crate_node);
    let decoration = mesh(&mut app, "Decoration", level);
    // A dynamic body cannot have triangles, so it gets a hull.
    let barrel = spawn(&mut app, (RigidBody::Dynamic, ChildOf(level)));
    let barrel_mesh = mesh(&mut app, "Barrel", barrel);
    // A nested hierarchy decides for its own meshes.
    let props = spawn(
        &mut app,
        (ColliderConstructorHierarchy::default(), ChildOf(level)),
    );
    let prop = mesh(&mut app, "Prop", props);
    // A mesh that already has a collider keeps it.
    let ball = spawn(
        &mut app,
        (Mesh3d(cube.clone()), Collider::sphere(0.5), ChildOf(level)),
    );
    step(&mut app, 1);
    assert_eq!(built_kind(&app, floor), Some(ColliderMeshKind::Triangles));
    assert_eq!(
        built_kind(&app, crate_mesh),
        Some(ColliderMeshKind::ConvexHull)
    );
    assert_eq!(
        built_kind(&app, barrel_mesh),
        Some(ColliderMeshKind::ConvexHull)
    );
    assert!(!has::<Collider>(&app, decoration));
    assert!(!has::<Collider>(&app, prop));
    assert!(matches!(
        get::<Collider>(&app, ball),
        Collider::Sphere { .. }
    ));

    // Meshes spawned later, as when a scene finishes loading, get colliders too.
    let late = mesh(&mut app, "Late", crate_node);
    step(&mut app, 1);
    assert_eq!(built_kind(&app, late), Some(ColliderMeshKind::ConvexHull));
    wait_for(&mut app, &[floor, crate_mesh, barrel_mesh, late]);
    for entity in [floor, crate_mesh, barrel_mesh, late] {
        assert!(!has::<PhysicsError>(&app, entity), "{entity}");
    }
    assert!(has::<ColliderConstructorHierarchy>(&app, level));
}

#[test]
fn ray_hits_on_meshes_report_the_triangle() {
    let mut app = app();
    // A strip of four triangles along X, given in an order cooking may change.
    let vertices: Vec<Vec3> = (0..=4)
        .flat_map(|i| [Vec3::new(i as f32, 0.0, 0.0), Vec3::new(i as f32, 0.0, 1.0)])
        .collect();
    let triangles = vec![[2, 3, 5], [0, 1, 3], [6, 7, 9], [4, 5, 7]];
    let mesh = add(
        &mut app,
        ColliderMesh::triangles(vertices.clone(), triangles.clone()),
    );
    let floor = spawn(&mut app, Collider::mesh(mesh));
    let field = add(
        &mut app,
        ColliderMesh::height_field(3, 3, vec![0.0; 9], Vec2::splat(2.0)),
    );
    let terrain = spawn(
        &mut app,
        (Collider::mesh(field), Transform::from_xyz(10.0, 0.0, 0.0)),
    );
    wait_for(&mut app, &[floor, terrain]);
    step(&mut app, 1);

    let cast = |app: &mut App, x: f32, z: f32| {
        app.world_mut()
            .run_system_once(move |q: SpatialQuery| {
                q.cast_ray(
                    Vec3::new(x, 1.0, z),
                    Dir3::NEG_Y,
                    10.0,
                    &QueryFilter::default(),
                )
            })
            .expect("the query system runs")
            .expect("a hit")
    };
    // Each triangle covers the half of its unit square where z > x - floor(x).
    for (x, z) in [(0.2, 0.7), (0.4, 0.9), (1.3, 0.9), (3.6, 0.95), (2.5, 0.8)] {
        let hit = cast(&mut app, x, z);
        assert_eq!(hit.collider, floor);
        let index = hit.face_index.expect("a triangle") as usize;
        let [a, b, c] = triangles[index].map(|i| vertices[i as usize]);
        let uv = hit.barycentric.expect("barycentric coordinates");
        let point = (1.0 - uv.x - uv.y) * a + uv.x * b + uv.y * c;
        assert!(point.distance(hit.point) < 1e-4, "{point} vs {hit:?}");
    }
    let hit = cast(&mut app, 10.3, 0.4);
    assert_eq!(hit.collider, terrain);
    assert!(hit.face_index.is_some() && hit.barycentric.is_some());
    // Primitives have no triangles.
    let ground = spawn(
        &mut app,
        (
            Collider::cuboid(4.0, 1.0, 4.0),
            Transform::from_xyz(-10.0, -0.5, 0.0),
        ),
    );
    step(&mut app, 1);
    let hit = cast(&mut app, -10.0, 0.0);
    assert_eq!(hit.collider, ground);
    assert_eq!((hit.face_index, hit.barycentric), (None, None));
}

/// A 10 x 8 plane of four triangles: z < 0 uses material index 0, z > 0 index 1.
fn two_strip_mesh(materials: [u16; 4]) -> ColliderMesh {
    let vertices: Vec<Vec3> = [-4.0, 0.0, 4.0]
        .into_iter()
        .flat_map(|z| [Vec3::new(-5.0, 0.0, z), Vec3::new(5.0, 0.0, z)])
        .collect();
    ColliderMesh::triangles(vertices, [[0, 2, 1], [1, 2, 3], [2, 4, 3], [3, 4, 5]])
        .with_material_indices(materials)
}

fn cast_down(app: &mut App, x: f32, z: f32) -> Option<RayHit> {
    app.world_mut()
        .run_system_once(move |q: SpatialQuery| {
            q.cast_ray(
                Vec3::new(x, 5.0, z),
                Dir3::NEG_Y,
                20.0,
                &QueryFilter::default(),
            )
        })
        .expect("the query system runs")
}

#[test]
fn mesh_triangles_use_their_material_slots() {
    let mut app = app();
    let ice = PhysicsMaterial::new(0.02, 0.0);
    let rubber = PhysicsMaterial::new(1.0, 0.0);
    let mesh = add(&mut app, two_strip_mesh([0, 0, 1, 1]));
    let tilt = Quat::from_rotation_z(0.35);
    let ramp = spawn(
        &mut app,
        (
            Collider::mesh(mesh),
            ColliderMaterials(vec![ice, rubber]),
            Transform::from_rotation(tilt),
        ),
    );
    wait_for(&mut app, &[ramp]);
    let crate_at = |app: &mut App, z: f32| {
        spawn(
            app,
            (
                RigidBody::Dynamic,
                Collider::cuboid(0.5, 0.5, 0.5),
                Transform::from_translation(tilt * Vec3::new(0.0, 0.26, z)).with_rotation(tilt),
            ),
        )
    };
    let (sliding, staying) = (crate_at(&mut app, -2.0), crate_at(&mut app, 2.0));
    let start = [sliding, staying].map(|c| translation(&app, c));
    step(&mut app, 60);
    // Friction averages to 0.26 on ice, below tan(0.35) = 0.36, so the crate
    // accelerates at about 1 m/s²; on rubber it averages to 0.75 and holds.
    let slid = translation(&app, sliding).distance(start[0]);
    let stayed = translation(&app, staying).distance(start[1]);
    assert!(slid > 0.35, "the crate on ice slid {slid}");
    assert!(stayed < 0.05, "the crate on rubber moved {stayed}");

    // Beside the crates, which rest near x = 0 or slid down toward -x.
    let ice_hit = cast_down(&mut app, 3.0, -2.0).expect("a hit");
    let rubber_hit = cast_down(&mut app, 3.0, 2.0).expect("a hit");
    assert_eq!((ice_hit.collider, ice_hit.material_index), (ramp, Some(0)));
    assert_eq!(rubber_hit.material_index, Some(1));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn height_field_holes_let_bodies_and_rays_through() {
    let mut app = app();
    // Cells of 2 x 2; rows run along X and columns along Z.
    let field =
        add(
            &mut app,
            ColliderMesh::height_field(3, 3, vec![0.0; 9], Vec2::splat(4.0))
                .with_material_indices([0, ColliderMesh::HOLE, 1, 0]),
        );
    let terrain = spawn(
        &mut app,
        (
            Collider::mesh(field),
            ColliderMaterials(vec![PhysicsMaterial::default(); 2]),
        ),
    );
    wait_for(&mut app, &[terrain]);
    let ball_at = |app: &mut App, x: f32| {
        spawn(
            app,
            (
                RigidBody::Dynamic,
                Collider::sphere(0.4),
                Transform::from_xyz(x, 1.0, 1.0),
            ),
        )
    };
    let (falling, resting) = (ball_at(&mut app, -1.0), ball_at(&mut app, 1.0));
    step(&mut app, 90);
    assert!(translation(&app, falling).y < -2.0, "fell through the hole");
    assert!((translation(&app, resting).y - 0.4).abs() < 0.03);

    assert_eq!(
        cast_down(&mut app, -1.0, 1.0).map(|h| h.collider),
        Some(falling)
    );
    let solid = cast_down(&mut app, 1.0, -1.0).expect("a hit");
    assert_eq!((solid.collider, solid.material_index), (terrain, Some(1)));
}

#[test]
fn material_slots_are_validated() {
    let mut app = app();
    let slots = |n| ColliderMaterials(vec![PhysicsMaterial::default(); n]);
    let index_two = add(&mut app, two_strip_mesh([0, 0, 2, 2]));
    let too_few = spawn(&mut app, (Collider::mesh(index_two.clone()), slots(2)));
    let single = spawn(
        &mut app,
        (
            Collider::mesh(index_two),
            slots(1),
            Transform::from_xyz(20.0, 0.0, 0.0),
        ),
    );
    let cuboid = spawn(&mut app, (Collider::cuboid(1.0, 1.0, 1.0), slots(2)));
    let empty = spawn(&mut app, (Collider::cuboid(1.0, 1.0, 1.0), slots(0)));
    let wrong_count = add(&mut app, floor_mesh().with_material_indices([0, 1, 2]));
    let miscounted = spawn(&mut app, Collider::mesh(wrong_count));
    let hole = add(
        &mut app,
        floor_mesh().with_material_indices([0, ColliderMesh::HOLE]),
    );
    let holed = spawn(&mut app, Collider::mesh(hole));
    let hull = add(
        &mut app,
        ColliderMesh::convex_hull(unit_cube_points()).with_material_indices([0]),
    );
    let convex = spawn(&mut app, Collider::mesh(hull));
    let colliders = [too_few, single, cuboid, empty, miscounted, holed, convex];
    wait_for(&mut app, &colliders);

    assert!(
        error(&app, too_few).contains("material index 2"),
        "{}",
        error(&app, too_few)
    );
    assert!(
        has::<ColliderOf>(&app, single),
        "one slot serves every index"
    );
    assert!(error(&app, cuboid).contains("more than one material"));
    assert!(error(&app, empty).contains("at least one material"));
    assert!(error(&app, miscounted).contains("material indices"));
    assert!(error(&app, holed).contains("holes"));
    assert!(error(&app, convex).contains("material indices"));

    // Fixing the slots builds the collider.
    app.world_mut().entity_mut(too_few).insert(slots(3));
    step(&mut app, 1);
    assert!(has::<ColliderOf>(&app, too_few));
    assert!(!has::<PhysicsError>(&app, too_few));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn cooked_meshes_keep_their_material_indices() {
    let mut app = app();
    let settings = cooking(&app);
    let bytes = two_strip_mesh([0, 0, 1, 1])
        .cook(settings)
        .unwrap()
        .to_bytes();
    // SAFETY: the bytes were just encoded by this build.
    let cooked = unsafe { CookedColliderMesh::from_bytes(&bytes) }.unwrap();
    let field_bytes = ColliderMesh::height_field(3, 3, vec![0.0; 9], Vec2::splat(4.0))
        .with_material_indices([2, ColliderMesh::HOLE, 1, 0])
        .cook(settings)
        .unwrap()
        .to_bytes();
    // SAFETY: as above.
    let field = unsafe { CookedColliderMesh::from_bytes(&field_bytes) }.unwrap();
    let mesh = add(&mut app, cooked.into());
    let field = add(&mut app, field.into());
    let slots = ColliderMaterials(vec![PhysicsMaterial::default(); 3]);
    let floor = spawn(&mut app, (Collider::mesh(mesh), slots.clone()));
    let terrain = spawn(
        &mut app,
        (
            Collider::mesh(field),
            slots,
            Transform::from_xyz(20.0, 0.0, 0.0),
        ),
    );
    wait_for(&mut app, &[floor, terrain]);
    step(&mut app, 1);
    assert_eq!(
        cast_down(&mut app, 0.0, 2.0).unwrap().material_index,
        Some(1)
    );
    assert_eq!(
        cast_down(&mut app, 19.0, -1.0).unwrap().material_index,
        Some(2)
    );
    assert_eq!(cast_down(&mut app, 19.0, 1.0), None, "the hole");
}

/// A U shape standing on y = 0: a 3 x 1 x 1 base and two 1 x 2 x 1 posts, with a
/// one-unit gap between the posts above y = 1.
#[cfg(feature = "convex-decomposition")]
fn u_shape() -> Mesh {
    let mut mesh = Mesh::from(Cuboid::new(3.0, 1.0, 1.0)).translated_by(Vec3::Y * 0.5);
    for x in [-1.0, 1.0] {
        let post = Mesh::from(Cuboid::new(1.0, 2.0, 1.0)).translated_by(Vec3::new(x, 2.0, 0.0));
        mesh.merge(&post)
            .expect("cuboid meshes have the same attributes");
    }
    mesh
}

#[cfg(feature = "convex-decomposition")]
fn coarse() -> ConvexDecompositionSettings {
    ConvexDecompositionSettings {
        resolution: 32,
        ..default()
    }
}

/// Steps until `entity` has decomposition parts with built colliders, or an error.
#[cfg(feature = "convex-decomposition")]
fn wait_for_parts(app: &mut App, entity: Entity) -> Vec<Entity> {
    for _ in 0..5000 {
        if has::<PhysicsError>(app, entity) {
            return Vec::new();
        }
        let parts: Vec<Entity> = app
            .world()
            .get::<Children>(entity)
            .map(|children| {
                children
                    .iter()
                    .filter(|&c| has::<ConvexDecompositionPart>(app, c))
                    .collect()
            })
            .unwrap_or_default();
        if !parts.is_empty() {
            wait_for(app, &parts);
            return parts;
        }
        step(app, 1);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    panic!("the decomposition never finished");
}

#[cfg(feature = "convex-decomposition")]
#[test]
fn convex_decomposition_keeps_concave_shapes_open() {
    let mut app = app();
    let mesh = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(u_shape());
    spawn(&mut app, Collider::half_space(Dir3::Y));
    // A static U: a ball dropped between the posts lands on the base, not on top of
    // one hull spanning the gap.
    let cradle = spawn(
        &mut app,
        (
            Mesh3d(mesh.clone()),
            ColliderConstructor::ConvexDecomposition(coarse()),
        ),
    );
    let parts = wait_for_parts(&mut app, cradle);
    assert!(parts.len() >= 2, "{} parts", parts.len());
    assert!(!has::<ColliderConstructor>(&app, cradle));
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.0, 4.0, 0.0),
        ),
    );
    step(&mut app, 128);
    let y = translation(&app, ball).y;
    assert!((y - 1.25).abs() < 0.1, "{y}");

    // A dynamic U falls as one compound body and stands on its base.
    let body = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Mesh3d(mesh),
            ColliderConstructor::ConvexDecomposition(coarse()),
            Transform::from_xyz(10.0, 2.0, 0.0),
        ),
    );
    let parts = wait_for_parts(&mut app, body);
    for &part in &parts {
        assert_eq!(get::<ColliderOf>(&app, part).body(), body);
    }
    step(&mut app, 192);
    let position = translation(&app, body);
    assert!(position.y.abs() < 0.05, "{position}");
    assert!(
        get::<Transform>(&app, body)
            .rotation
            .angle_between(Quat::IDENTITY)
            < 0.05
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "convex-decomposition")]
#[test]
fn convex_decomposition_reports_bad_meshes_and_survives_despawn() {
    let mut app = app();
    let flat = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(Triangle3d::default());
    let sheet = spawn(
        &mut app,
        (
            Mesh3d(flat),
            ColliderConstructor::ConvexDecomposition(coarse()),
        ),
    );
    assert!(wait_for_parts(&mut app, sheet).is_empty());
    assert!(has::<PhysicsError>(&app, sheet));

    // Despawning the entity while its decomposition runs drops the result.
    let mesh = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(u_shape());
    let doomed = spawn(
        &mut app,
        (
            Mesh3d(mesh),
            ColliderConstructor::ConvexDecomposition(coarse()),
        ),
    );
    step(&mut app, 1);
    app.world_mut().despawn(doomed);
    for _ in 0..200 {
        step(&mut app, 1);
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    let parts = app
        .world_mut()
        .query::<&ConvexDecompositionPart>()
        .iter(app.world())
        .count();
    assert_eq!(parts, 0);

    // The function itself rejects invalid input instead of panicking.
    let error = ColliderMesh::convex_decomposition(&[Vec3::NAN; 4], &[[0, 1, 2]], &default());
    assert!(error.is_err());
}

/// A closed torus around the Y axis with shared vertices, wound outward.
fn torus(major: f32, minor: f32) -> ColliderMesh {
    let (n, m) = (48u32, 16u32);
    let angle = |k: u32, count: u32| k as f32 / count as f32 * std::f32::consts::TAU;
    let mut vertices = Vec::new();
    for i in 0..n {
        for j in 0..m {
            let (u, v) = (angle(i, n), angle(j, m));
            let ring = major + minor * v.cos();
            vertices.push(Vec3::new(ring * u.cos(), minor * v.sin(), ring * u.sin()));
        }
    }
    let index = |i: u32, j: u32| (i % n) * m + j % m;
    let mut triangles = Vec::new();
    for i in 0..n {
        for j in 0..m {
            let quad = [
                index(i, j),
                index(i + 1, j),
                index(i + 1, j + 1),
                index(i, j + 1),
            ];
            for mut t in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] {
                let [a, b, c] = t.map(|k| vertices[k as usize]);
                let center = Vec3::new(a.x, 0.0, a.z).normalize() * major;
                if (b - a).cross(c - a).dot(a - center) < 0.0 {
                    t.swap(1, 2);
                }
                triangles.push(t);
            }
        }
    }
    ColliderMesh::triangles(vertices, triangles)
}

#[test]
fn sdf_meshes_give_dynamic_bodies_concave_shapes() {
    let mut app = app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let ring_mesh = add(&mut app, torus(1.0, 0.25).with_sdf(0.05));
    let ring = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::mesh(ring_mesh),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ),
    );
    wait_for(&mut app, &[ring]);
    assert!(!has::<PhysicsError>(&app, ring));
    step(&mut app, 128);
    let position = translation(&app, ring);
    assert!((position.y - 0.25).abs() < 0.05, "{position}");
    assert!(
        get::<Transform>(&app, ring)
            .rotation
            .angle_between(Quat::IDENTITY)
            < 0.05
    );
    // PhysX computes the mass of a closed SDF mesh from its volume, 2 pi^2 R r^2.
    let volume = 2.0 * std::f32::consts::PI.powi(2) * 0.25f32.powi(2);
    let mass = get::<ComputedMass>(&app, ring).mass;
    assert!((mass / volume - 1.0).abs() < 0.1, "{mass} vs {volume}");

    // A ball dropped into the hole reaches the ground; a convex hull would hold it.
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.2),
            Transform::from_xyz(position.x, 3.0, position.z),
        ),
    );
    step(&mut app, 128);
    let y = translation(&app, ball).y;
    assert!((y - 0.2).abs() < 0.05, "{y}");

    // Switching to kinematic and back keeps the collider.
    app.world_mut()
        .entity_mut(ring)
        .insert(RigidBody::Kinematic);
    step(&mut app, 1);
    app.world_mut().entity_mut(ring).insert(RigidBody::Dynamic);
    step(&mut app, 1);
    assert!(has::<ColliderOf>(&app, ring));
    assert!(!has::<PhysicsError>(&app, ring));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn sdf_meshes_come_from_render_meshes_and_cooked_files() {
    let mut app = app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    // Bevy's primitive meshes do not share vertices between faces.
    let mut meshes = app.world_mut().resource_mut::<Assets<Mesh>>();
    let cube = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
    let sphere = meshes.add(Sphere::new(0.5).mesh().uv(24, 12));
    let bodies: Vec<Entity> = [cube, sphere]
        .into_iter()
        .enumerate()
        .map(|(i, mesh)| {
            spawn(
                &mut app,
                (
                    RigidBody::Dynamic,
                    Mesh3d(mesh),
                    ColliderConstructor::SdfTriangles { spacing: 0.05 },
                    Transform::from_xyz(i as f32 * 3.0, 1.0, 0.0),
                ),
            )
        })
        .collect();

    let bytes = torus(1.0, 0.25)
        .with_sdf(0.05)
        .cook(cooking(&app))
        .unwrap()
        .to_bytes();
    // SAFETY: the bytes were just encoded by this build.
    let cooked = unsafe { CookedColliderMesh::from_bytes(&bytes) }.unwrap();
    assert_eq!(cooked.kind(), ColliderMeshKind::Triangles);
    let ring_mesh = add(&mut app, cooked.into());
    let ring = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::mesh(ring_mesh),
            Transform::from_xyz(-4.0, 1.0, 0.0),
        ),
    );
    for _ in 0..500 {
        if bodies.iter().all(|&b| has::<Collider>(&app, b)) {
            break;
        }
        step(&mut app, 1);
    }
    wait_for(&mut app, &[bodies[0], bodies[1], ring]);
    step(&mut app, 128);
    for (body, rest) in [(bodies[0], 0.5), (bodies[1], 0.5), (ring, 0.25)] {
        assert!(!has::<PhysicsError>(&app, body), "{}", error(&app, body));
        let y = translation(&app, body).y;
        assert!((y - rest).abs() < 0.05, "{body}: {y}");
    }
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn sdf_settings_are_validated() {
    let mut app = app();
    let cases = [
        (floor_mesh().with_sdf(1e-3), "cells"),
        (floor_mesh().with_sdf(-1.0), "positive"),
        (floor_mesh().with_sdf(f32::NAN), "positive"),
        (
            ColliderMesh::convex_hull(unit_cube_points()).with_sdf(0.1),
            "only triangle meshes",
        ),
        (two_strip_mesh([0, 0, 1, 1]).with_sdf(0.1), "material"),
    ];
    let entities: Vec<(Entity, &str)> = cases
        .into_iter()
        .map(|(mesh, expected)| {
            let mesh = add(&mut app, mesh);
            (spawn(&mut app, Collider::mesh(mesh)), expected)
        })
        .collect();
    wait_for(
        &mut app,
        &entities.iter().map(|&(e, _)| e).collect::<Vec<_>>(),
    );
    for (entity, expected) in entities {
        let message = error(&app, entity);
        assert!(message.contains(expected), "{message}");
    }
    assert_eq!(stats(&app).physx_reports, 0, "rejected before PhysX");
}

#[test]
fn sdf_meshes_rest_on_triangle_meshes() {
    let mut app = app();
    let floor = add(&mut app, floor_mesh());
    spawn(&mut app, Collider::mesh(floor));
    let ring_mesh = add(&mut app, torus(1.0, 0.25).with_sdf(0.05));
    let ring = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::mesh(ring_mesh),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ),
    );
    wait_for(&mut app, &[ring]);
    step(&mut app, 128);
    let y = translation(&app, ring).y;
    assert!((y - 0.25).abs() < 0.05, "{y}");
    assert_eq!(stats(&app).physx_reports, 0);
}
