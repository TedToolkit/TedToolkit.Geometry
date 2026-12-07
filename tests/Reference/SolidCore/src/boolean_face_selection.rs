use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::boolean, geom::a_object::BooleanOperation,
    mass::integrator::properties::{brep_area, brep_volume_default},
    eval::Frame, math::Point2, primitive::api_primitives::{create_box, create_cone, create_cylinder},
    prism::{extrude::extrude_region, profile::{Loop2, Region2, Seg2}},
    surface::surface::SurfaceKind, topology::brep::{mirror::transform_matrix, seam_turn::turn_seam}};

pub(super) fn run() {
    for (key, first_size, second_origin, second_size) in [
        ("corner", [4., 5., 6.], [2., 3., 4.], [6., 4., 5.]),
        ("double-loop", [6., 6., 2.], [2., 2., -1.], [2., 2., 4.]),
        ("disjoint", [4., 5., 6.], [30., 3., 4.], [6., 4., 5.]),
        ("nested", [8., 9., 10.], [2., 3., 4.], [2., 3., 4.]),
        ("coincident-copy", [4., 5., 6.], [0., 0., 0.], [4., 5., 6.]),
        ("coincident-interface", [4., 5., 6.], [4., 0., 0.], [3., 5., 6.]),
        ("coincident-sheared-interface", [4., 5., 6.], [4., 0., 0.], [3., 5., 6.]),
        ("coincident-partial-interface", [4., 5., 6.], [4., 2., 1.], [3., 5., 6.]),
        ("coincident-inset-interface", [4., 8., 8.], [4., 2., 2.], [3., 4., 4.]),
        ("coincident-mixed-crossing", [4., 5., 6.], [2., 3., 0.], [6., 4., 6.]),
        ("coincident-mixed-recess", [4., 5., 6.], [1., 1., 2.], [2., 2., 4.]),
        ("coincident-mixed-opposed", [4., 5., 6.], [4., 1., 0.5], [3., 3., 5.]),
    ] {
        let mut observations = Vec::new();
        let mut result_topology = Vec::new();
        for op in [BooleanOperation::Union, BooleanOperation::Intersection, BooleanOperation::Difference] {
            let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
            let mut first = create_box(&mut k, Vec3::ZERO, first_size[0], first_size[1], first_size[2]).unwrap();
            if key == "coincident-mixed-opposed" {
                let step = create_box(&mut k, Vec3::new(4., 3., 0.), 4., 2., 6.).unwrap();
                first = boolean(&mut k, first, step, BooleanOperation::Union).unwrap().result;
            }
            let [x, y, z] = second_origin;
            let mut second = create_box(&mut k, Vec3::new(x, y, z), second_size[0], second_size[1], second_size[2]).unwrap();
            if key == "coincident-sheared-interface" {
                transform_matrix(&mut k, &mut second, &[
                    [1., 0.5, 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., -2., 0., 1.],
                ], true).unwrap();
            }
            let result = boolean(&mut k, first, second, op).unwrap().result;
            observe(&k, result, &mut observations, &mut result_topology);
        }
        super::row(&format!("boolean-face-selection-{key}"), observations);
        super::row(&format!("boolean-result-topology-{key}"), result_topology);
    }

    for key in ["cylinder-frustum-rim", "joined-frusta-rim", "coincident-cylinder", "coincident-annulus",
        "continued-cylinder", "continued-cone", "continued-annulus", "shifted-cylinder", "shifted-frustum", "shifted-annulus",
        "axial-overlap-cylinder", "axial-contained-cylinder", "axial-overlap-cone", "axial-overlap-annulus",
        "axial-shifted-cylinder", "axial-shifted-contained", "axial-shifted-cone", "axial-shifted-annulus",
        "axial-shifted-swapped-cylinder", "axial-shifted-equal-cylinder", "axial-shifted-equal-annulus", "axial-shifted-flush-cylinder",
        "axial-radial-step", "axial-radial-cavity", "axial-radial-annuli", "axial-radial-frusta", "axial-radial-touch", "axial-radial-separated"] {
        let mut observations = Vec::new();
        let mut topology = Vec::new();
        let mut vertices = Vec::new();
        for op in [BooleanOperation::Union, BooleanOperation::Intersection, BooleanOperation::Difference] {
            let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
            let end = Vec3::new(0., 0., 2.);
            let (mut first, mut second) = match key {
                "cylinder-frustum-rim" | "shifted-frustum" => (create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap(),
                    create_cone(&mut k, end, 3., 1.5, 4.).unwrap()),
                "joined-frusta-rim" => (create_cone(&mut k, Vec3::ZERO, 2., 3., 2.).unwrap(),
                    create_cone(&mut k, end, 3., 1.5, 4.).unwrap()),
                "coincident-cylinder" => (create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap(),
                    create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap()),
                "continued-cylinder" | "shifted-cylinder" => (create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap(),
                    create_cylinder(&mut k, end, 3., 4.).unwrap()),
                "continued-cone" => (create_cone(&mut k, Vec3::ZERO, 2., 3., 2.).unwrap(),
                    create_cone(&mut k, end, 3., 4., 2.).unwrap()),
                "continued-annulus" | "shifted-annulus" => (annulus(&mut k, 0., 2.), annulus(&mut k, 2., 4.)),
                "axial-overlap-cylinder" | "axial-shifted-cylinder" | "axial-shifted-swapped-cylinder" => (create_cylinder(&mut k, Vec3::ZERO, 3., 4.).unwrap(),
                    create_cylinder(&mut k, end, 3., 3.).unwrap()),
                "axial-contained-cylinder" | "axial-shifted-contained" => (create_cylinder(&mut k, Vec3::ZERO, 3., 4.).unwrap(),
                    create_cylinder(&mut k, Vec3::new(0., 0., 1.), 3., 2.).unwrap()),
                "axial-overlap-cone" | "axial-shifted-cone" => (create_cone(&mut k, Vec3::ZERO, 2., 4., 4.).unwrap(),
                    create_cone(&mut k, end, 3., 5., 4.).unwrap()),
                "axial-overlap-annulus" | "axial-shifted-annulus" => (annulus(&mut k, 0., 4.), annulus(&mut k, 2., 4.)),
                "axial-shifted-equal-cylinder" => (create_cylinder(&mut k, Vec3::ZERO, 3., 4.).unwrap(),
                    create_cylinder(&mut k, Vec3::ZERO, 3., 4.).unwrap()),
                "axial-shifted-equal-annulus" => (annulus(&mut k, 0., 4.), annulus(&mut k, 0., 4.)),
                "axial-shifted-flush-cylinder" => (create_cylinder(&mut k, Vec3::ZERO, 3., 4.).unwrap(),
                    create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap()),
                "axial-radial-step" => (create_cylinder(&mut k, Vec3::ZERO, 4., 4.).unwrap(),
                    create_cylinder(&mut k, end, 2., 4.).unwrap()),
                "axial-radial-cavity" => (create_cylinder(&mut k, Vec3::ZERO, 4., 6.).unwrap(),
                    create_cylinder(&mut k, end, 2., 2.).unwrap()),
                "axial-radial-annuli" => (annulus_radii(&mut k, 0., 4., 1.5, 3.5), annulus_radii(&mut k, 2., 4., 2.5, 4.5)),
                "axial-radial-frusta" => (create_cone(&mut k, Vec3::ZERO, 2., 4., 4.).unwrap(),
                    create_cone(&mut k, Vec3::new(0., 0., 1.), 4.5, 1.5, 4.).unwrap()),
                "axial-radial-touch" => (create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap(),
                    create_cylinder(&mut k, end, 2., 3.).unwrap()),
                "axial-radial-separated" => (annulus_radii(&mut k, 0., 4., 1., 2.), annulus_radii(&mut k, 2., 4., 3., 4.)),
                _ => (annulus(&mut k, 0., 2.), annulus(&mut k, 0., 2.)),
            };
            if key.starts_with("shifted-") || key.starts_with("axial-shifted-") {
                rotate_band(&mut k, &mut second, std::f64::consts::FRAC_PI_4);
            }
            if key == "axial-shifted-swapped-cylinder" {
                std::mem::swap(&mut first, &mut second);
            }
            let result = boolean(&mut k, first, second, op).unwrap_or_else(|error| panic!("{key} {op:?}: {error:?}")).result;
            if key.starts_with("axial-shifted-") || key.starts_with("axial-radial-") {
                for id in result.vertex_list() {
                    let point = result.vertex(*id).unwrap().point;
                    vertices.extend([point.x, point.y, point.z]);
                }
            }
            observe(&k, result, &mut observations, &mut topology);
        }
        super::row(&format!("boolean-face-selection-{key}"), observations);
        super::row(&format!("boolean-result-topology-{key}"), topology);
        if key.starts_with("axial-shifted-") || key.starts_with("axial-radial-") {
            super::row(&format!("boolean-result-vertices-{key}"), vertices);
        }
    }

    for (key, angle) in [("eighth-turn", std::f64::consts::FRAC_PI_4), ("quarter-turn", std::f64::consts::FRAC_PI_2)] {
        let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
        let mut original = create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap();
        let mut rotated = create_cylinder(&mut k, Vec3::ZERO, 3., 2.).unwrap();
        rotate_band(&mut k, &mut rotated, angle);
        let wall = |b: &Brep| b.face_list().iter().copied().find(|&id| {
            b.face(id).unwrap().surface.as_ref().is_some_and(|surface| matches!(surface.kind(), SurfaceKind::Cone(_)))
        }).unwrap();
        let primary = wall(&original);
        let support = rotated.face(wall(&rotated)).unwrap().surface.as_ref().unwrap().clone();
        turn_seam(&mut k, &mut original, primary, support).unwrap();
        let mut points: Vec<_> = original.vertex_list().iter().map(|&id| original.vertex(id).unwrap().point).collect();
        points.sort_by(|a, b| a.z.total_cmp(&b.z).then(a.x.total_cmp(&b.x)).then(a.y.total_cmp(&b.y)));
        let mut observations = Vec::new();
        let mut topology = Vec::new();
        observe(&k, original, &mut observations, &mut topology);
        observations.extend(topology);
        observations.extend(points.into_iter().flat_map(|point| [point.x, point.y, point.z]));
        super::row(&format!("turn-periodic-band-seam-{key}"), observations);
    }
}

fn rotate_band(k: &mut Kernel, b: &mut Brep, angle: f64) {
    let (s, c) = angle.sin_cos();
    transform_matrix(k, b, &[[c, s, 0., 0.], [-s, c, 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]], true).unwrap();
}

pub(super) fn annulus(k: &mut Kernel, z: f64, height: f64) -> Brep {
    annulus_radii(k, z, height, 1.5, 3.)
}

fn annulus_radii(k: &mut Kernel, z: f64, height: f64, inner: f64, outer: f64) -> Brep {
    let frame = Frame { origin: [0., 0., z], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let circle = |radius, sweep| Loop2 { segs: vec![Seg2::Arc { center: Point2::new(0., 0.), radius, start: 0., sweep }] };
    let profile = Region2 { outer: circle(outer, std::f64::consts::TAU), holes: vec![circle(inner, -std::f64::consts::TAU)] };
    extrude_region(k, &frame, &profile, 0., height).unwrap()
}

fn observe(k: &Kernel, mut result: Brep, observations: &mut Vec<f64>, topology: &mut Vec<f64>) {
    let count = result.face_list().len();
    let (area, vol) = if count == 0 { (0., 0.) } else {
        (brep_area(k, &mut result, 1e-7).unwrap(), brep_volume_default(k, &mut result, 1e-7).unwrap())
    };
    observations.extend([count as f64, area, vol]);
    let exterior = result.infinite_region().unwrap();
    let (mut solids, mut voids) = (0, 0);
    for (id, region) in result.regions().iter() {
        if id != exterior {
            if region.is_void == 0 { solids += 1; } else { voids += 1; }
        }
    }
    topology.extend([result.vertex_list().len() as f64, result.edge_list().len() as f64, solids as f64, voids as f64]);
}
