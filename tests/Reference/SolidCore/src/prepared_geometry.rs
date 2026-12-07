// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Vec3, eval::plan::{EvalCurve, EvalSurface}, primitive::api_primitives::create_cylinder};
use solidcore::{
    geom::{extent2d::Extent2d, global_solver::SolverOperation},
    math::{Point2, Point3},
    nurbs::b_spline_surface::BSplineSurface,
    surface::{from_parameters::from_parameters, surface::Surface},
};
use solidcore_ops::Body;
use solidcore_record::Vec3 as RecordPoint;
use solidcore_tess::{FacePlan, Mesh, MeshTolerance, PoleNode, PoleRule, TessPlan, plan};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let polynomial = EvalCurve {
        degree: 2,
        knots: vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.],
        ctrl: vec![[0.,0.,0.,1.], [0.75,1.4,0.2,1.], [1.5,0.2,0.4,1.], [2.,-1.,0.5,1.], [3.,0.8,0.7,1.]],
    };
    let rational = EvalCurve {
        degree: 1, knots: vec![0., 0., 1., 1.], ctrl: vec![[2.,1.,0.,1.], [10.,-2.,4.,2.]],
    };
    let stationary = EvalCurve { ctrl: vec![[2.,1.,0.,1.], [4.,2.,0.,2.]], ..rational.clone() };
    let unclamped = EvalCurve {
        degree: 2,
        knots: vec![-1., 0., 0.2, 0.7, 1.1, 2., 3.],
        ctrl: vec![[0.,0.,0.,1.], [1.,2.,0.,1.], [2.,1.,1.,1.], [3.,4.,2.,1.]],
    };
    for (name, curve, parameters) in [
        ("polynomial", &polynomial, &[-0.4, 0., 0.5, 1., 1.6][..]),
        ("rational", &rational, &[-2., -1., -0.5, 0.2, 1.7]),
        ("stationary", &stationary, &[-2., -1., 1.7]),
        ("unclamped", &unclamped, &[-0.25, 0.2, 0.7, 1.1, 1.6]),
    ] {
        print!("curve-{name}");
        for &t in parameters {
            print!("\t{t:.17e}");
            if let (Some((p, _)), Some((left, right))) = (curve.eval(t), curve.sides(t)) {
                print!("\t1");
                for v in [p, left, right] { print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z); }
            } else {
                print!("\t0");
            }
        }
        println!();
    }

    let mut kernel = Kernel::default();
    let mut cylinder = create_cylinder(&mut kernel, Vec3::ZERO, 2., 3.)?;
    cylinder.refresh_cached_topology();
    let (record, _) = Body::from_kernel(cylinder).to_record()?;
    println!("cylinder-input\t{}", serde_json::to_string(&record)?);
    let (prepared, _) = plan(&record, &MeshTolerance::chord(0.02), 6.)?;
    let (mesh, refusals) = prepared.evaluate();
    assert!(refusals.is_empty());
    let (area, volume) = measure(&mesh);
    print!("mesh\t{area:.17e}\t{volume:.17e}");
    for face in prepared.faces_with_triangles(record.faces.len()) { print!("\t{}", u8::from(face)); }
    println!();
    print!("edges");
    for faces in &mesh.edge_faces {
        let mut faces = faces.clone();
        faces.sort_unstable();
        faces.dedup();
        print!("\t{}", faces.len());
        for id in faces { print!("\t{id}"); }
    }
    println!();
    authored_plans();
    local_points(&kernel)?;
    parallel_mesh_plan()?;
    crease_points(&kernel)?;
    tessellation_cache(&kernel)?;
    Ok(())
}

fn local_points(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    let plane = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, Point3::new(1., 0., 0.), Point3::new(0., 1., 0.), Point3::new(1., 1., 0.),
    )?);
    let rational = solidcore_record::brep::Surface::RationalSpline {
        u_knots: vec![0., 0., 1., 1.],
        v_knots: vec![0., 0., 1., 1.],
        homogeneous: vec![vec![[0.,0.,0.,1.], [0.,1.,0.,1.]], vec![[2.,0.,0.,2.], [2.,2.,0.,2.]]],
    };
    let rational_record = solidcore_convert::surface(&rational)?;
    let (rational, _) = from_parameters(kernel, &rational_record, [[0., 1.], [0., 1.]])?;
    let trough = solidcore_record::brep::Surface::Spline {
        u_knots: vec![0., 0., 0., 1., 1., 1.],
        v_knots: vec![0., 0., 1., 1.],
        points: [-1., 0., 1.].into_iter().zip([1., -1., 1.])
            .map(|(x, z)| vec![[x, 0., z], [x, 1., z]]).collect(),
    };
    let trough_record = solidcore_convert::surface(&trough)?;
    let (trough, _) = from_parameters(kernel, &trough_record, [[0., 1.], [0., 1.]])?;
    let bowl = solidcore_record::brep::Surface::Spline {
        u_knots: vec![0., 0., 0., 1., 1., 1.],
        v_knots: vec![0., 0., 0., 1., 1., 1.],
        points: [-1., 0., 1.].into_iter().zip([1., -1., 1.])
            .map(|(x, zx)| [-1., 0., 1.].into_iter().zip([1., -1., 1.])
                .map(|(y, zy)| [x, y, zx + zy]).collect()).collect(),
    };
    let bowl_record = solidcore_convert::surface(&bowl)?;
    let (bowl, _) = from_parameters(kernel, &bowl_record, [[0., 1.], [0., 1.]])?;
    let trim = Extent2d::from_bounds(0.25, 0.125, 0.875, 0.75);
    let full = Extent2d::from_bounds(0., 0., 1., 1.);
    use SolverOperation::{Intersect, Maximize, Minimize, Normalize};
    for (key, surface, domain, op, target, seed) in [
        ("interior", &plane, full, Minimize, Point3::new(0.7, 0.2, 2.), Point2::new(0.1, 0.9)),
        ("trimmed-edge", &plane, trim, Minimize, Point3::new(-0.2, 0.6, 0.5), Point2::new(0.7, 0.2)),
        ("trimmed-corner", &plane, trim, Minimize, Point3::new(-0.2, 1.2, 1.), Point2::new(-2., 3.)),
        ("normal", &rational, full, Normalize, Point3::new(0.7, 0.4, 0.2), Point2::new(0.3, 0.55)),
        ("contact", &rational, full, Intersect, Point3::new(0.7, 0.4, 0.), Point2::new(0.55, 0.55)),
        ("off-surface", &plane, full, Intersect, Point3::new(0.1, 0.6, 0.2), Point2::new(0.5, 0.5)),
        ("trough-left", &trough, full, Minimize, Point3::new(0., 0.4, 0.75), Point2::new(0.2, 0.45)),
        ("trough-right", &trough, full, Minimize, Point3::new(0., 0.4, 0.75), Point2::new(0.8, 0.45)),
        ("maximum-interior", &bowl, full, Maximize, Point3::new(0., 0., 1.25), Point2::new(0.55, 0.45)),
        ("maximum-at-seed", &bowl, full, Maximize, Point3::new(0., 0., 1.25), Point2::new(0.5, 0.5)),
        ("maximum-edge", &bowl, Extent2d::from_bounds(0.25, 0.25, 0.75, 0.75), Maximize,
            Point3::new(0., -0.8, 1.5), Point2::new(0.52, 0.7)),
        ("maximum-corner", &plane, trim, Maximize, Point3::new(-0.4, -0.2, 0.3), Point2::new(0.77, 0.6)),
        ("maximum-stationary-minimum", &plane, full, Maximize, Point3::new(0.45, 0.35, 0.5), Point2::new(0.45, 0.35)),
    ] {
        let (found, solution) = if op == Maximize {
            let solve = surface.local_point_solve::<()>(kernel, &domain, op, target, seed)?;
            (solve.found, solve.solution)
        } else {
            let solve = surface.local_point_solve_1::<()>(kernel, &domain, op, target, seed, None)?;
            (solve.found, solve.solution)
        };
        print!("local-{key}\t{}", u8::from(found));
        if found {
            let uv = Point2::new(solution.start.param(0)?, solution.start.param(1)?);
            let point = surface.evaluate_point(kernel, uv)?;
            for value in [uv.x, uv.y, point.x, point.y, point.z, point.distance(target)] {
                print!("\t{value:.17e}");
            }
        }
        println!();
    }
    Ok(())
}

fn parallel_mesh_plan() -> Result<(), Box<dyn Error>> {
    use solidcore_ops::{boolean::union_all, make_cylinder};
    let bodies = (0..8).map(|i| make_cylinder([f64::from(i) * 6., 0., 0.], 2., 3.))
        .collect::<Result<Vec<_>, _>>()?;
    let (record, _) = union_all(bodies)?.to_record()?;
    let (prepared, _) = plan(&record, &MeshTolerance::chord(0.02), 46.)?;
    let (mesh, refusals) = prepared.evaluate();
    assert!(refusals.is_empty());
    println!("parallel-mesh-input\t{}", serde_json::to_string(&record)?);
    let (area, volume) = measure(&mesh);
    print!("parallel-mesh\t{area:.17e}\t{volume:.17e}");
    for present in prepared.faces_with_triangles(record.faces.len()) {
        print!("\t{}", u8::from(present));
    }
    println!();
    print!("parallel-mesh-edges");
    for (edge, incidence) in prepared.edges.iter().zip(&mesh.edge_faces) {
        print!("\t{}\t{}", edge.len(), incidence.len());
    }
    println!();
    Ok(())
}

fn crease_points(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::geom::global_solver::SolutionRequested;
    use solidcore::topology::ObjectHandle;
    let roof = solidcore_record::brep::Surface::Spline {
        u_knots: vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.],
        v_knots: vec![0., 0., 1., 1.],
        points: [-1., -0.5, 0., 0.5, 1.].into_iter().zip([0., 0.5, 1., 0.5, 0.])
            .map(|(x, z)| vec![[x, 0., z], [x, 1., z]]).collect(),
    };
    let record = solidcore_convert::surface(&roof)?;
    let (roof, _) = from_parameters(kernel, &record, [[0., 1.], [0., 1.]])?;
    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    for (key, op, point, seed) in [
        ("closest", SolverOperation::Minimize, Point3::new(0., 0.35, 2.), Point2::new(0.32, 0.39)),
        ("farthest", SolverOperation::Maximize, Point3::new(0., 0.2, -2.), Point2::new(0.72, 0.85)),
    ] {
        let local = roof.local_point_solve::<()>(kernel, &domain, op, point, seed)?;
        let global = roof.global_point_solve_1::<ObjectHandle>(
            kernel, &domain, op, point, 1e-8, None, SolutionRequested::Single, None,
        )?;
        print!("crease-{key}\t{}\t{}", u8::from(local.found), global.len());
        if local.found {
            let uv = Point2::new(local.solution.start.param(0)?, local.solution.start.param(1)?);
            let witness = roof.evaluate_point(kernel, uv)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", uv.x, uv.y, witness.distance(point));
        } else {
            print!("\t0\t0\t0");
        }
        if let Some(solution) = global.get(0) {
            let uv = Point2::new(solution.start.param(0)?, solution.start.param(1)?);
            let witness = roof.evaluate_point(kernel, uv)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", uv.x, uv.y, witness.distance(point));
        } else {
            print!("\t0\t0\t0");
        }
        let axis = if op == SolverOperation::Minimize { point.y } else { 1. };
        let witness = roof.evaluate_point(kernel, Point2::new(0.5, axis))?;
        for value in [witness.x, witness.y, witness.z, witness.distance(point)] {
            print!("\t{value:.17e}");
        }
        println!();
    }
    Ok(())
}

fn tessellation_cache(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::{
        geom::{attribute::ObjectKey, tree::{NodeData, NodeId}},
        query::{poly::PolyBrep, tess::{SurfaceTessDriver, TessHandle, TessSrfCache}},
        surface::surface_cache::p1::SurfaceCacheOptions,
    };
    let outer = [[0.14, 0.14], [0.86, 0.14], [0.86, 0.86], [0.14, 0.86]];
    let hole = [[0.37, 0.37], [0.37, 0.63], [0.63, 0.63], [0.63, 0.37]];
    let diamond = [[0.12, 0.29], [0.6672, 0.1], [0.89, 0.72], [0.31, 0.91]];
    for (key, sx, step, tol, loops) in [
        ("hole", 1., 0.12, 1e-6, vec![outer, hole]),
        ("anisotropic", 2., 0.18, 0.001, vec![diamond]),
    ] {
        let surface = Surface::from(BSplineSurface::create_bilinear_surface(
            Point3::ZERO, Point3::new(sx, 0., 0.), Point3::new(0., 1., 0.), Point3::new(sx, 1., 0.),
        )?);
        let mut poly = PolyBrep::new(kernel, 1e-6);
        let region = poly.add_region()?;
        let shell = poly.add_shell(region)?;
        let face = poly.add_face(kernel, shell, 1e-6, None)?;
        poly.face_set_original_face(face, Some(ObjectKey(17)), false, None)?;
        let mut edges = Vec::new();
        for vertices in loops {
            let points = vertices.map(|p| Point3::new(p[0], p[1], 0.));
            let ids = points.iter().map(|&p| poly.add_vertex(kernel, p, 1e-6)).collect::<Result<Vec<_>, _>>()?;
            let loop_id = poly.start_poly_edge_loop(face)?;
            for (i, &start) in points.iter().enumerate() {
                let edge = poly.add_poly_edge(kernel, loop_id, tol, start, points[(i+1)%4], ids[i])?;
                poly.edge_set_tolerance(edge, tol)?;
                edges.push(edge);
            }
            poly.finish_poly_edge_loop(loop_id)?;
        }
        let mut cache = TessSrfCache::new(ObjectKey(17), surface, Some(poly), Some(SurfaceTessDriver::default()),
            SurfaceCacheOptions { max_side_length_3d: step, ..SurfaceCacheOptions::default() });
        cache.build_tree(kernel)?;
        let base = cache.base();
        let tree = base.tree().ok_or("Missing subdivision")?;
        let mut cells = Vec::new();
        for (i, node) in tree.nodes().iter().enumerate() {
            if node.child1.is_some() { continue; }
            let NodeData::Surface(data) = &node.data else { continue; };
            let aux = base.aux(NodeId(i))?;
            let uv = aux.uv_domain;
            let mut bits = 0;
            for handle in &aux.poly_edge_list {
                if let TessHandle::PolyEdge(edge) = handle {
                    bits |= 1 << edges.iter().position(|value| value == edge).ok_or("Unknown edge")?;
                }
            }
            cells.push([uv.min().x, uv.min().y, uv.max().x, uv.max().y, f64::from(data.node_class.code()), f64::from(bits)]);
        }
        cells.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        print!("cache-{key}");
        for cell in cells {
            for value in cell { print!("\t{value:.17e}"); }
        }
        println!();
    }
    Ok(())
}

fn authored_plans() {
    let pole = EvalSurface::nurbs([2, 1], [vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]], [3, 2],
        vec![[0., 0., 0., 1.]; 3].into_iter().chain([[0., 0., 1., 1.], [0.5, 0., 1., 1.], [1., 1., 1., 1.]]).collect());
    for (key, rule) in [("authored-pole-limit", PoleRule::Limit { along: 0, reach: 1e-8 }), ("authored-pole-average", PoleRule::Averaged)] {
        let face = FacePlan {
            surface: Some(0), uv: vec![[0., 0.], [0., 1.], [0.3, 1.], [0.7, 1.], [1., 1.]],
            fixed: vec![RecordPoint::ZERO], triangles: vec![[0, 2, 1], [0, 4, 3]],
            poles: vec![PoleNode { node: 0, rule }], ..Default::default()
        };
        emit_plan(key, pole.clone(), face);
    }

    let spline = EvalSurface::nurbs([1, 1], [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]], [2, 2],
        vec![[0., 0., 0., 1.], [2., 0., 0., 2.], [0., 1., 0.25, 1.], [2., 2., 2., 2.]]);
    for (key, u) in [("authored-open-spline", -0.125), ("authored-zero-weight", -1.)] {
        let face = FacePlan {
            surface: Some(0), uv: vec![[u, 0.2], [0.5, 0.3], [0.2, 0.8]], triangles: vec![[0, 1, 2]], ..Default::default()
        };
        emit_plan(key, spline.clone(), face);
    }
    let revolution = EvalSurface::Revolved {
        profile: EvalCurve { degree: 1, knots: vec![0., 0., 1., 1.], ctrl: vec![[2., 0., 0., 1.], [3., 0., 1., 1.]] },
        origin: Vec3::ZERO, axis: Vec3::Z, transform: [[-1., 0., 0., 1.], [0., 1., 0., 2.], [0., 0., 1., 3.]], swap: true,
    };
    emit_plan("authored-reflected-revolution", revolution, FacePlan {
        surface: Some(0), uv: vec![[0.2, -0.25], [0.5, 0.4], [0.8, 1.25]], flip: true,
        triangles: vec![[0, 2, 1]], ..Default::default()
    });
}

fn emit_plan(key: &str, surface: EvalSurface, face: FacePlan) {
    let (mesh, refused) = TessPlan { surfaces: vec![surface], faces: vec![face], ..Default::default() }.evaluate();
    print!("{key}\t{}", refused.len());
    for triangle in &mesh.triangles {
        for &i in triangle {
            let p = mesh.positions[i as usize];
            let n = mesh.normals[i as usize];
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z, n.x, n.y, n.z);
        }
    }
    println!();
}

fn measure(mesh: &Mesh) -> (f64, f64) {
    let mut area = 0.;
    let mut volume = 0.;
    for indices in &mesh.triangles {
        let [a,b,c] = indices.map(|i| mesh.positions[i as usize]);
        let (u,v) = (b-a,c-a);
        let n = [u.y*v.z-u.z*v.y, u.z*v.x-u.x*v.z, u.x*v.y-u.y*v.x];
        area += n[0].hypot(n[1]).hypot(n[2]) / 2.;
        volume += (a.x*n[0]+a.y*n[1]+a.z*n[2]) / 6.;
    }
    (area, volume)
}
