// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{geom::segment_band, Vec2};
use solidcore_ops::face_pair as f;

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1., 0., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const DOWN: [f64; 3] = [0., 0., -1.];

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 {
    if value { 1. } else { 0. }
}

fn result<T>(key: &str, value: solidcore_ops::Result<T>, read: impl FnOnce(T) -> Vec<f64>) {
    match value {
        Ok(value) => emit(key, read(value)),
        Err(_) => emit(key, [-1.]),
    }
}

fn plane(point: [f64; 3], outward: [f64; 3]) -> f::OutwardPlane {
    f::OutwardPlane { point, outward }
}

fn tilted(degrees: f64, point: [f64; 3]) -> f::OutwardPlane {
    let (sin, cos) = degrees.to_radians().sin_cos();
    plane(point, [-sin, 0., cos])
}

fn cylinder(axis_point: [f64; 3], axis: [f64; 3], radius: f64, material_toward_axis: bool) -> f::CylinderFace {
    f::CylinderFace { axis_point, axis, radius, material_toward_axis }
}

fn plane_pairs() {
    let top = plane([0., 0., 2.], Z);
    let base = plane([5., -3., 0.], DOWN);
    let diagonal = 0.5_f64.sqrt();
    let tilt = 0.4_f64.to_radians();
    for (key, a, b) in [
        ("plane-plate", top, base),
        ("plane-reverse", base, top),
        ("plane-diagonal", plane([3.*diagonal,3.*diagonal,0.], [10.*diagonal,10.*diagonal,0.]), plane([0.,0.,7.],[-diagonal,-diagonal,0.])),
        ("plane-air", plane(O,Z), plane(top.point,DOWN)),
        ("plane-coplanar", top, plane([4.,4.,2.],DOWN)),
        ("plane-within-angle", top, plane(O,[tilt.sin(),0.,-tilt.cos()])),
        ("plane-shifted-tilt", top, plane([1000.,0.,1000.*tilt.tan()],[tilt.sin(),0.,-tilt.cos()])),
        ("plane-past-angle", tilted(0.6, top.point), base),
        ("plane-exact-zone", plane([0.,0.,1e-5],Z), base),
        ("plane-past-zone", plane([0.,0.,2e-5],Z), base),
        ("plane-right-angle", top, plane(O,X)),
        ("plane-bad-anchor", top, plane([f64::NAN,0.,0.],DOWN)),
        ("plane-bad-normal", top, plane(O,O)),
    ] {
        result(key, f::facing_planes(&a, &b), |found| found.map_or_else(|| vec![0.], |p|
            [1., p.thickness].into_iter().chain(p.mid_point).chain(p.toward_first).collect()));
    }
}

fn drafts() {
    let top = tilted(4., [0.,0.,2.]);
    let bottom = plane([7.,3.,0.], DOWN);
    let far = [0.,0.,1e308];
    for (key, a, b) in [
        ("draft-wedge", top, bottom),
        ("draft-reversed", bottom, top),
        ("draft-small", tilted(0.4, top.point), bottom),
        ("draft-right-angle", top, plane(O,[0.,1.,0.])),
        ("draft-far", tilted(3.,far), plane(far,DOWN)),
        ("draft-normal-range", plane(top.point,top.outward.map(|v| v*1e200)), plane(bottom.point,[0.,0.,-1e-200])),
        ("draft-overflow", tilted(3.,far), plane([0.,0.,-1e308],DOWN)),
    ] {
        result(key, f::drafted_planes(&a, &b), |found| found.map_or_else(|| vec![0.], |p|
            [1., p.draft_degrees.to_radians()].into_iter().chain(p.bisector.point)
                .chain(p.bisector.outward).chain(p.x).chain(p.y).collect()));
    }
    let line = -2. / 4_f64.to_radians().tan();
    let stations = [[line,0.,0.],[line-10.,0.,0.],[line+10.,0.,0.],[0.,0.,1.],[2.,3.,1.]];
    for (key, a, b, points) in [
        ("thickness-wedge", top, bottom, &stations[..]),
        ("thickness-reversed", bottom, top, &stations[..]),
        ("thickness-gap", plane(O,Z), plane(top.point,top.outward.map(|v| -v)), &stations[3..4]),
        ("thickness-parallel", plane(top.point,Z), bottom, &stations[3..4]),
        ("thickness-nan", top,bottom, &[[0.,0.,f64::NAN]][..]),
    ] {
        result(key, f::drafted_thickness(&a,&b,points), |v| v);
    }
    result("draft-gradient", f::drafted_thickness_gradient(&top,&bottom), |v| v.to_vec());
    result("draft-offset", f::drafted_contact_offset(5.,4.), |v| vec![v]);
    result("draft-offset-negative", f::drafted_contact_offset(5.,-4.), |v| vec![v]);
    for (key, axis, distance) in [("inset-regular",[0.,0.,5.],0.25),("inset-large",[0.,0.,1e200],0.25),
        ("inset-small",[0.,0.,1e-200],-0.25),("inset-degenerate",O,1.),("inset-nan",Z,f64::NAN)] {
        result(key, f::inset(&plane([1.,2.,3.],axis),distance), |p| p.point.into_iter().chain(p.outward).collect());
    }
}

fn cylinder_pairs() {
    let outer = cylinder([1.,2.,3.],[0.,0.,3.],10.,true);
    let inner = cylinder([1.,2.,8.],DOWN,8.,false);
    let tilt = 0.4_f64.to_radians();
    for (key, a, b) in [
        ("cylinder-wall",outer,inner),
        ("cylinder-reverse",inner,outer),
        ("cylinder-air",f::CylinderFace {material_toward_axis:false,..outer},f::CylinderFace {material_toward_axis:true,..inner}),
        ("cylinder-same-side",outer,f::CylinderFace {material_toward_axis:true,..inner}),
        ("cylinder-eccentric",outer,cylinder([1.,2.1,8.],Z,8.,false)),
        ("cylinder-crossed",outer,cylinder(outer.axis_point,X,8.,false)),
        ("cylinder-within-angle",outer,cylinder(outer.axis_point,[tilt.sin(),0.,tilt.cos()],8.,false)),
        ("cylinder-offset-anchor",outer,cylinder([1.+5.*tilt.sin(),2.,3.+5.*tilt.cos()],[tilt.sin(),0.,tilt.cos()],8.,false)),
        ("cylinder-within-zone",outer,cylinder(outer.axis_point,Z,10.-5e-6,false)),
        ("cylinder-zero-radius",outer,cylinder(inner.axis_point,Z,0.,false)),
        ("cylinder-zero-axis",outer,cylinder(inner.axis_point,O,8.,false)),
    ] {
        result(key,f::facing_cylinders(&a,&b), |found| found.map_or_else(|| vec![0.], |p|
            [1.,p.thickness,p.mid_radius].into_iter().chain(p.axis_point).chain(p.axis).collect()));
    }
    for (key, point, normal) in [("side-outside",[11.,2.,5.],X),("side-bore",[11.,2.,5.],[-1.,0.,0.]),
        ("side-tangent",[11.,2.,5.],Z),("side-axis",[1.,2.,5.],X),("side-bad-normal",[11.,2.,5.],O)] {
        result(key,f::material_toward_axis(outer.axis_point,outer.axis,point,normal), |v| vec![flag(v)]);
    }
    for (key, axis, tangent) in [("directions-oblique",Z,[2.,1.,3.]),("directions-along",Z,DOWN),
        ("directions-tiny",Z,[1e-200,0.,1e-200]),("directions-huge",Z,[1e200,0.,1e200]),
        ("directions-near-axis",Z,[5e-10,0.,1.]),("directions-no-axis",O,X)] {
        result(key,f::round_directions(axis,tangent), |v| v.into_iter().flatten().collect());
    }
    for (key, b, span) in [("range-reversed",inner,[2.,6.]),("range-tilted",cylinder(inner.axis_point,[0.,3.,4.],0.,false),[2.,6.]),
        ("range-invalid",inner,[2.,f64::INFINITY])] {
        result(key,f::axial_range_in(&outer,&b,span), |v| v.to_vec());
    }
}

fn bands() {
    let axis = [[0.,0.],[10.,0.]];
    for (key, trace, axis, radii) in [
        ("band-thin",[[0.,-40.],[0.,40.]],[[-12.,0.],[12.,0.]],[0.1,0.1]),
        ("band-variable",[[0.,2.],[10.,2.]],axis,[0.5,3.5]),
        ("band-miss",[[0.,2.],[10.,2.]],axis,[0.5,1.5]),
        ("band-end-cap",[[12.,-3.],[12.,3.]],axis,[0.5,2.]),
        ("band-first-cap",[[-0.5,3.],[-0.5,-3.]],axis,[0.5,2.]),
        ("band-stationary",[[2.,0.5];2],axis,[1.,1.]),
        ("band-collapsed-miss",[[2.,0.5];2],[[0.,0.];2],[1.,3.]),
        ("band-collapsed-hit",[[2.,1.],[2.,-1.]],[[0.,0.];2],[2.,0.]),
        ("band-interior-minimum",[[2.,-4.],[8.,4.]],axis,[0.5,2.]),
        ("band-reversed",[[8.,4.],[2.,-4.]],[axis[1],axis[0]],[2.,0.5]),
        ("band-invalid-radius",[[2.,0.5];2],axis,[-1.,3.]),
        ("band-invalid-point",[[2.,0.5],[f64::NAN,0.]],axis,[1.,1.]),
    ] {
        let points = |pair: [[f64;2];2]| pair.map(|[x,y]| Vec2::new(x,y));
        let hit = segment_band::contact(points(trace),points(axis),radii);
        emit(key,hit.map_or_else(|| vec![0.],|p| vec![1.,p.x,p.y]));
    }
}

fn main() {
    plane_pairs();
    drafts();
    cylinder_pairs();
    bands();
}
