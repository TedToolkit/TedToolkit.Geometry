// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::entry_rise as k;
use solidcore::geom::extent2d::Extent2d;
use solidcore::kernel::UpstreamFixes;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::srf_basic::Surface as NlSurface;
use solidcore::nurbs::srf_tool::p1::extract_patch;
use solidcore::topology::brep::sheet::sheet_on;
use solidcore::topology::face::p1::set_surface;
use solidcore::{Kernel, Point3, error::EntityRef};
use solidcore_ops::{boolean::union_all, entry_rise as ops, make_box};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4};

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1.,0.,0.];
const Z: [f64; 3] = [0.,0.,1.];
type Bounds = ([f64; 3], [f64; 3]);

fn emit(key: &str, values: impl IntoIterator<Item=f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn optional(key: &str, value: Option<f64>) {
    match value {
        Some(x) => emit(key,[1.,x]),
        None => emit(key,[0.]),
    }
}

fn yes(key: &str, value: bool) {
    emit(key,[if value { 1. } else { 0. }]);
}

fn analytic_cases() {
    let tilted = [0.6,0.,0.8];
    let plane = ops::AnalyticSurface::Plane { point: O, normal: tilted };
    let cylinder = ops::AnalyticSurface::Cylinder { origin: O, axis: Z, radius: 5. };
    let sphere = ops::AnalyticSurface::Sphere { center: O, radius: 5. };
    let cone = ops::AnalyticSurface::Cone { apex: O, axis: Z, half_angle: FRAC_PI_4 };
    let torus = ops::AnalyticSurface::Torus { center: O, axis: Z, major: 10., minor: 2. };
    let bounds: Bounds = ([-1.,-2.,-3.],[2.,3.,0.5]);
    let upper_c = [0.8,0.,0.6];
    let lower_c = [-0.8,0.,0.6];
    let h = FRAC_1_SQRT_2;
    for (key, surface, face, position, foot, axis, reach, bb) in [
        ("rise-plane",plane,tilted,O,O,Z,2.,None),
        ("rise-plane-capped",plane,tilted,O,O,Z,2.,Some(bounds)),
        ("rise-offset",plane,tilted,[0.8,0.,-0.6],O,Z,2.,None),
        ("rise-wrong-facing",plane,[0.,0.,-1.],O,O,Z,2.,None),
        ("rise-cylinder",cylinder,X,[5.,0.,0.],[5.,0.,0.],upper_c,1.,None),
        ("rise-cylinder-inner",cylinder,[-1.,0.,0.],[5.,0.,0.],[5.,0.,0.],lower_c,1.,None),
        ("rise-cylinder-zero",cylinder,X,[5.,0.,0.],[5.,0.,0.],upper_c,0.,None),
        ("rise-sphere",sphere,Z,[0.,0.,5.],[0.,0.,5.],tilted,1.,None),
        ("rise-sphere-inner",sphere,[0.,0.,-1.],[0.,0.,5.],[0.,0.,5.],[0.6,0.,-0.8],1.,None),
        ("rise-cone",cone,[h,0.,-h],[4.,0.,4.],[4.,0.,4.],X,1.,None),
        ("rise-cone-capped",cone,[h,0.,-h],[4.,0.,4.],[4.,0.,4.],X,1.,Some(([3.,-1.,3.],[4.5,1.,5.]))),
        ("rise-torus",torus,X,[12.,0.,0.],[12.,0.,0.],[0.5,0.,(0.75_f64).sqrt()],1.,None),
        ("rise-torus-inner",torus,[-1.,0.,0.],[8.,0.,0.],[8.,0.,0.],[-0.8,0.,0.6],0.8,None),
    ] {
        emit(key,[ops::analytic_entry_rise(surface,face,position,foot,axis,reach,bb,0.01)]);
    }
    optional("plane-oblique",ops::planar_entry_rise(tilted,Z,2.));
    optional("plane-grazing",ops::planar_entry_rise([1.,0.,0.1],Z,2.));
    optional("plane-accepted",ops::planar_if_on_plane(O,tilted,[0.8,0.,-0.6],Z,2.,1e-6));
    optional("plane-refused",ops::planar_if_on_plane(O,tilted,[0.,0.,0.1],Z,2.,1e-6));
    for (key, support, point) in [
        ("normal-plane",plane,[4.,0.,0.]),
        ("normal-cylinder",cylinder,[3.,4.,9.]),
        ("normal-cylinder-axis",cylinder,[0.,0.,9.]),
        ("normal-sphere",sphere,[0.,3.,4.]),
        ("normal-cone",cone,[4.,0.,4.]),
        ("normal-cone-apex",cone,O),
        ("normal-torus",torus,[10.,0.,2.]),
        ("normal-torus-axis",torus,[0.,0.,7.]),
    ] {
        let mut row = vec![ops::analytic_nearest_dist(support,point).unwrap()];
        if let Some(n) = ops::analytic_surface_normal(support,point) {
            row.extend(n);
        }
        emit(key,row);
    }
    emit("cone-backward",[ops::analytic_nearest_dist(cone,[3.,0.,-5.]).unwrap()]);
    emit("box-rise",[ops::max_box_rise(Some(bounds),O,Z,0.25),
        if ops::max_box_rise(None,O,Z,0.25).is_infinite() { 1. } else { 0. }]);
    yes("box-below",ops::box_all_corners_below(bounds.0,bounds.1,O,Z,0.5));
    yes("box-above",ops::box_all_corners_below(bounds.0,bounds.1,O,Z,0.49));
    yes("box-contains",ops::box_contains(bounds.0,bounds.1,[2.1,0.,0.],0.2));
    yes("box-misses",ops::box_contains(bounds.0,bounds.1,[2.1,0.,0.],0.05));
    yes("box-invalid",ops::box_contains([1.,0.,0.],O,[100.,0.,0.],0.));
    let (a,b) = ops::effective_reach([2.,-3.,1.],[1.,1.,3.],Z,2.);
    let (c,d) = ops::effective_reach(O,[1e-12,0.,0.],Z,2.);
    emit("foot-reach",[a,b,c,d]);
    emit("prism-height",[ops::prism_min_height(5.,[0.,0.,2.],O,Z,-1.),ops::prism_min_height(5.,[0.,0.,2.],O,Z,1.)]);
    emit("point-direction",ops::offset_point([1.,2.,3.],[2.,-1.,4.],0.5).into_iter()
        .chain(ops::unit_direction([0.,3.,4.]).unwrap())
        .chain([if ops::unit_direction([1e-9,0.,0.]).is_none() { 1. } else { 0. },
            if ops::dot_at_least(Z,Z,1.) { 1. } else { 0. }, if ops::dot_greater(Z,Z,1.) { 1. } else { 0. }]));
    emit("frame",ops::hole_frame([1.,2.,3.],[0.,0.,-1.],X).into_iter().flatten());
    emit("ring",ops::ray_sample_ring([1.,2.,3.],Z,4.,0.5,4).into_iter().flatten());
}

fn spline_cases() {
    let mut kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, count, degree, narrow, trim) in [
        ("spline-slope",2,1,false,false),
        ("spline-trim",2,1,false,true),
        ("spline-narrow",17,3,true,false),
    ] {
        let cols = if narrow { 4 } else { 2 };
        let rows = (0..count).map(|i| (0..cols).map(|j| {
            let size = if narrow { 10. } else { 1. };
            let x = -size + 2.*size*i as f64/(count-1) as f64;
            let y = -size + 2.*size*j as f64/(cols-1) as f64;
            [x,y,if narrow { if i == 9 && (j == 1 || j == 2) { 4. } else { 0. } } else { 0.5*x }]
        }).collect::<Vec<_>>()).collect::<Vec<_>>();
        let mut uk = vec![0.;degree+1];
        for i in 1..(count-degree) {
            uk.push(i as f64/(count-degree) as f64);
        }
        uk.extend(vec![1.;degree+1]);
        let mut vk = vec![0.;cols];
        vk.extend(vec![1.;cols]);
        let net = rows.iter().map(|row| row.iter().map(|&[x,y,z]| CPoint::weighted(Point3::new(x,y,z),1.)).collect()).collect();
        let authored = NlSurface::new(net,degree,cols-1,uk.clone(),vk.clone()).unwrap();
        let face_form = if trim { extract_patch(&authored,Rectangle::new(0.25,0.75,0.25,0.75)).unwrap() } else { authored.clone() };
        let (mut body,face) = sheet_on(&mut kernel,BSplineSurface::from_nurb(face_form,false).into(),1e-6).unwrap();
        if trim {
            let owner = body.owner_identity(EntityRef::Face(face));
            set_surface(&mut kernel,&mut body,face,owner,BSplineSurface::from_nurb(authored,false).into(),true).unwrap();
            body.face_mut(face).unwrap().uv_domain = Extent2d::from_bounds(0.,0.,1.,1.);
        }
        let support = solidcore::eval::Surface::Spline { u_knots: uk, v_knots: vk, points: rows };
        let foot = if narrow {
            let p = solidcore::eval::SurfaceEval::new(&support).unwrap().point([0.5,0.5]).unwrap();
            [p.x, p.y, p.z]
        } else { O };
        let reach = if narrow { 15. } else { 1. };
        optional(key,k::spline_face_entry_rise(&kernel,&mut body,face,&support,[[0.,1.],[0.,1.]],foot,Z,Z,reach,1e-5));
        if key == "spline-slope" {
            yes("hull-inside",k::spline_hull_contains(&support,[0.,0.,0.55],0.1));
            yes("hull-outside",k::spline_hull_contains(&support,[0.,0.,0.55],0.01));
        }
    }
    let support = solidcore::eval::Surface::RationalSpline { u_knots:vec![0.,0.,1.,1.],v_knots:vec![0.,0.,1.,1.],
        homogeneous:vec![vec![[0.,0.,0.,1.],[0.,1.,0.,1.]],vec![[1.,0.,0.,1.],[0.,0.,0.,-1.]]] };
    yes("hull-weight",k::spline_hull_contains(&support,[200.,0.,0.],0.));
}

fn body_cases() {
    let base = make_box([0.,0.,0.],[4.,4.,3.]).unwrap();
    let (_,order) = base.to_record().unwrap();
    let top = (0..order.faces.len()).find(|&i| base.face_plane_normal(&order,i).unwrap().is_some_and(|n| n.value[2]>0.99)).unwrap();
    for (key, foot, normal) in [("ray-top",[2.,2.,1.],Z),("ray-back",[2.,2.,4.],[0.,0.,-1.]),
        ("ray-miss",[8.,8.,1.],Z),("ray-edge",[4.25,2.,1.],Z)] {
        emit(key,[ops::ray_face_entry_rise(&base,&order,top,foot,normal,0.5).unwrap()]);
    }
    let joined = union_all(vec![make_box([0.,0.,0.],[4.,4.,1.]).unwrap(),make_box([0.,0.,3.],[4.,4.,2.]).unwrap()]).unwrap();
    let shifted = union_all(vec![make_box([0.,0.,0.],[4.,4.,1.]).unwrap(),make_box([2.3,1.7,2.],[0.7,0.6,2.]).unwrap()]).unwrap();
    for (key, body, origin, normal, reach, top) in [
        ("reentry-gap",&joined,[2.,2.,0.],Z,0.5,6.),
        ("reentry-top",&joined,[2.,2.,0.],Z,0.5,2.9),
        ("reentry-down",&joined,[2.,2.,5.],[0.,0.,-1.],0.5,6.),
        ("reentry-one",&base,[2.,2.,0.],Z,0.5,6.),
        ("reentry-offside",&shifted,[2.,2.,0.],Z,0.8,6.),
        ("reentry-small",&shifted,[2.,2.,0.],Z,0.2,6.),
        ("reentry-invalid",&joined,[2.,2.,0.],Z,0.,6.),
    ] { optional(key,ops::entry_lump_reentry(body,origin,normal,reach,top,1e-6).unwrap()); }
}

fn main() {
    analytic_cases();
    spline_cases();
    body_cases();
}
