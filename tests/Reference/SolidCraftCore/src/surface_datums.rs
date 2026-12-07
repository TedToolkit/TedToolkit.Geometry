// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::datum::{Analytic as KernelAnalytic, surface::normalised};
use solidcore_ops::{datum as d, Error};
use solidcore_record::brep::{Brep, Face, Frame, Surface, Vertex};
use std::f64::consts::PI;

const O: [f64;3] = [0.;3];
const X: [f64;3] = [1.,0.,0.];
const Y: [f64;3] = [0.,1.,0.];
const Z: [f64;3] = [0.,0.,1.];

fn emit(key:&str, data:impl IntoIterator<Item=f64>) {
    print!("{key}");
    for value in data {
        print!("\t{value:.17e}");
    }
    println!();
}

fn report<T>(key:&str,result:solidcore_ops::Result<T>,read:impl FnOnce(T)->Vec<f64>) {
    match result {
        Ok(value) => emit(key,[1.].into_iter().chain(read(value))),
        Err(Error::Datum(reason)) => {
            let (code,face) = match reason {
                d::DatumRefusal::PointOnAxis => (-1.,None),
                d::DatumRefusal::BehindApex => (-2.,None),
                d::DatumRefusal::ReferenceAlongAxis => (-3.,None),
                d::DatumRefusal::NoAxis { face } => (-4.,face),
                d::DatumRefusal::NoCentre { face } => (-5.,face),
                d::DatumRefusal::NotAnalytic { face } => (-6.,face),
                d::DatumRefusal::NoDirection => (-7.,None),
                d::DatumRefusal::NoVertex => (-8.,None),
                _ => panic!("unexpected refusal: {reason:?}"),
            };
            emit(key,[code].into_iter().chain(face.map(|i| i as f64)));
        }
        Err(Error::Argument | Error::Refused { .. }) => emit(key,[-9.]),
        Err(error) => panic!("unexpected error on {key}: {error}"),
    }
}

fn analytic(value:d::Analytic)->Vec<f64> {
    use d::Analytic::*;
    match value {
        Plane {point,normal} => [0.].into_iter().chain(point).chain(normal).collect(),
        Cylinder {origin,axis,radius} => [1.].into_iter().chain(origin).chain(axis).chain([radius]).collect(),
        Cone {apex,axis,half_angle} => [2.].into_iter().chain(apex).chain(axis).chain([half_angle]).collect(),
        Sphere {centre,radius} => [3.].into_iter().chain(centre).chain([radius]).collect(),
        Torus {centre,axis,major,minor} => [4.].into_iter().chain(centre).chain(axis).chain([major,minor]).collect(),
    }
}

fn line(value:d::Line) -> Vec<f64> { value.origin.into_iter().chain(value.direction).collect() }
fn foot((point,normal):([f64;3],[f64;3])) -> Vec<f64> { point.into_iter().chain(normal).collect() }
fn frame(origin:[f64;3]) -> Frame { Frame {origin,x_axis:X,y_axis:Y} }

fn surfaces() {
    use d::Analytic::*;
    let plane=Plane {point:[0.,0.,2.],normal:[0.,0.,2.]};
    let cylinder=Cylinder {origin:[60.,0.,0.],axis:[0.,0.,3.],radius:5.};
    let sphere=Sphere {centre:[0.,0.,60.],radius:5.};
    let cone=Cone {apex:O,axis:[0.,0.,2.],half_angle:PI/4.};
    let torus=Torus {centre:O,axis:[0.,0.,2.],major:10.,minor:2.};
    for (key, support, p) in [
        ("foot-plane",plane,[3.,4.,7.]),
        ("foot-cylinder",cylinder,[66.,8.,5.]),
        ("foot-cylinder-axis",cylinder,[60.,0.,5.]),
        ("foot-cylinder-at-zone", Cylinder {origin:O,axis:Z,radius:5.},[1e-5,0.,5.]),
        ("foot-sphere",sphere,[0.,3.,64.]),
        ("foot-sphere-center",sphere,[0.,0.,60.]),
        ("foot-cone",cone,[3.,0.,2.]),
        ("foot-cone-behind",cone,[1.,0.,-3.]),
        ("foot-cone-axis",cone,[0.,0.,-3.]),
        ("foot-torus-outer",torus,[15.,0.,0.]),
        ("foot-torus-inner",torus,[8.5,0.,0.]),
        ("foot-torus-tube-center",torus,[10.,0.,0.]),
        ("foot-torus-axis",torus,[0.,0.,1.]),
        ("foot-nonfinite",plane,[0.,f64::NAN,0.]),
    ] {
        report(key,d::surface_foot_and_normal(&support,p),foot);
    }
    for (key,support,at,towards,angle) in [
        ("facing-plane",plane,[3.,4.,7.],O,0.),
        ("facing-cylinder",cylinder,[60.,5.,7.],X,PI/2.),
        ("facing-cylinder-far-side",cylinder,[60.,-5.,7.],X,PI/2.),
        ("facing-cylinder-oblique",cylinder,[66.,8.,5.],[1.,0.,2.],0.3),
        ("facing-reference-along",cylinder,[66.,8.,5.],Z,0.),
        ("facing-reference-near-axis",cylinder,[66.,8.,5.],[1e-9,0.,1.],0.),
        ("facing-reference-zero",cylinder,[66.,8.,5.],O,0.),
        ("facing-cone",cone,[2.,0.,3.],X,0.4),
        ("facing-cone-apex",cone,X,X,0.),
        ("facing-torus-equator",torus,[3.,4.,8.],X,PI/2.),
        ("facing-sphere",sphere,[0.,-1.,60.],Y,0.),
        ("facing-sphere-turn",sphere,[0.,-1.,60.],Y,0.1),
        ("facing-invalid-angle",plane,O,X,f64::NAN),
    ] {
        report(key,d::facing_point(&support,at,towards,angle),|p| p.to_vec());
    }
    report("surface-axis-cylinder",d::surface_axis(&cylinder),line);
    report("surface-axis-sphere",d::surface_axis(&sphere),line);
    report("surface-center-cylinder",d::surface_centre(&cylinder),|p| p.to_vec());
    report("surface-center-torus",d::surface_centre(&torus),|p| p.to_vec());
    let k = KernelAnalytic::Cylinder {origin:solidcore::Vec3::ZERO,axis:solidcore::Vec3::new(0.,0.,3.),radius:5.};
    let KernelAnalytic::Cylinder {axis,..} = normalised(&k).unwrap() else { unreachable!() };
    emit("normalized-cylinder",[1.].into_iter().chain(axis.to_array()));
    report("normalization-zero-axis",d::surface_axis(&Cylinder {origin:O,axis:O,radius:1.}),line);
    report("normalization-negative-radius",d::surface_axis(&Cylinder {origin:O,axis:Z,radius:-1.}),line);
}

fn body() {
    let spline=Surface::Spline {
        u_knots:vec![0.,0.,2.,2.],v_knots:vec![0.,0.,3.,3.],
        points:vec![vec![O,[0.,3.,0.]],vec![[2.,0.,0.],[2.,3.,0.]]],
    };
    let labels=[
        Surface::Plane {origin:O,u_axis:[2.,0.,0.],v_axis:[1.,3.,0.]},
        Surface::PlaneThrough {origin:[1.,2.,3.],u_point:[1.,4.,3.],v_point:[1.,2.,6.]},
        Surface::Cylinder {frame:frame([60.,0.,0.]),radius:5.},
        Surface::Cone {frame:frame(O),radius_at_origin:2.,half_angle:PI/4.},
        Surface::Cone {frame:frame(O),radius_at_origin:2.,half_angle:-PI/4.},
        Surface::Cone {frame:frame(O),radius_at_origin:2.,half_angle:0.},
        Surface::Sphere {frame:frame([0.,0.,60.]),radius:5.},
        Surface::Torus {frame:frame([0.,60.,0.]),major_radius:10.,minor_radius:2.,tube_start:PI/3.},
        Surface::BallPatch {center:[3.,2.,1.],radius:4.},
        spline,
    ];
    let record = Brep {version:1,tolerance:1e-5,regions:vec![],shells:vec![],edges:vec![],
        faces:labels.into_iter().map(|surface| Face {surface,nurbs:None,domain:[[0.,2.],[0.,3.]],loops:vec![]}).collect(),
        vertices:vec![Vertex {point:X,tolerance:0.},Vertex {point:[-1.,0.,0.],tolerance:0.}],
    };
    for (face,key) in ["label-plane","label-plane-points","label-cylinder","label-cone","label-cone-flipped","label-cone-flat",
        "label-sphere","label-torus","label-ball","label-spline"].into_iter().enumerate()
    {
        report(key,d::face_analytic(&record,face),analytic);
    }
    report("body-invalid-face",d::face_analytic(&record,10),analytic);
    report("body-axis-torus",d::face_axis(&record,7),line);
    report("body-axis-flat",d::face_axis(&record,0),line);
    report("body-axis-spline",d::face_axis(&record,9),line);
    report("body-center-ball",d::face_centre(&record,8),|p| p.to_vec());
    report("body-center-flat",d::face_centre(&record,0),|p| p.to_vec());
    report("body-foot-spline",d::face_foot_and_normal(&record,9,[4.,1.,5.]),foot);
    report("body-foot-plane-untrimmed",d::face_foot_and_normal(&record,0,[4.,1.,5.]),foot);
    report("body-normal-cylinder",d::normal_line(&record,2,[66.,8.,5.]),line);
    report("body-tangent-sphere",d::tangent_plane(&record,6,[0.,3.,64.]),|p| p.origin.into_iter().chain(p.x).chain(p.normal).collect());
    report("body-vertex-tie",d::nearest_vertex(&record,O),|(index,p)| [index as f64].into_iter().chain(p).collect());
    report("body-no-vertex",d::nearest_vertex(&Brep {vertices:vec![],..record},O),|(i,p)| [i as f64].into_iter().chain(p).collect());
}

fn main() {
    surfaces();
    body();
}
