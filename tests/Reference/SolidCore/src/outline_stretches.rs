use solidcore::{Vec3, eval::{Curve, Surface, outline, query::{Edge, Face, Query, Record}}};
use solidcore_ops::{make_box, make_cylinder, query::Query as PortableQuery};
use solidcore_record::Vec3 as Coord;

pub(super) fn run() {
    let (box_record, _) = make_box([0.;3],[4.,3.,2.]).unwrap().to_record().unwrap();
    let box_query = PortableQuery::new(&box_record);
    for (name, direction) in [
        ("box-top", Coord::new(0.,0.,1.)),
        ("box-bottom", Coord::new(0.,0.,-1.)),
        ("box-diagonal", Coord::new(1.,1.,1.) / 3_f64.sqrt()),
        ("box-opposite", Coord::new(-1.,-1.,-1.) / 3_f64.sqrt()),
    ] {
        let items = box_query.outline_stretches(direction,6.).unwrap();
        canonical(name, items.into_iter().map(|s| (s.whole,s.ends.map(|p| [p.x,p.y,p.z]))));
    }
    let (cylinder, _) = make_cylinder([0.;3],5.,12.).unwrap().to_record().unwrap();
    let cylinder_query = PortableQuery::new(&cylinder);
    let cylinder_outline = cylinder_query.outline_stretches(Coord::new(0.,1.,0.),16.).unwrap();
    let turn = |z: f64| cylinder_outline.iter().filter(|s| (s.ends[0].z-z).abs()<1e-7).map(|s| {
        let r = s.range;
        let m = cylinder_query.edge_at(s.edge,(r[0]+r[1])/2.).unwrap().0;
        let a = s.ends[0];
        let b = s.ends[1];
        let angle = |u: Coord,v: Coord| ((u.x*v.x+u.y*v.y)/25.).clamp(-1.,1.).acos();
        angle(a,m)+angle(m,b)
    }).sum::<f64>();
    super::row("outline-stretch-cylinder", [
        turn(0.),turn(12.),cylinder_outline.iter().filter(|s| s.whole).count() as f64,
        cylinder_outline.iter().flat_map(|s| s.ends).map(|p| p.y.abs()).fold(0.,f64::max),
    ]);

    let plane = Surface::Plane { origin: [0.;3], u_axis: [1.,0.,0.], v_axis: [0.,1.,0.] };
    let flat = edge_record(plane, [[0.,0.,0.],[1.,0.,0.],[1.,1.,0.],[0.,1.,0.]]);
    for (name, direction) in [("sheet-front",Vec3::new(0.,0.,-1.)),("sheet-back",Vec3::Z)] {
        let items = outline::stretches(&Query::new(flat.clone()),direction,2.,&[]).unwrap();
        canonical(name, items.into_iter().map(|s| (s.whole,s.ends.map(|p| [p.x,p.y,p.z]))));
    }
    let knots = vec![0.,0.,1.,1.];
    let saddle = Surface::Spline { u_knots: knots.clone(), v_knots: knots,
        points: vec![vec![[0.,0.,0.],[0.,1.,0.]],vec![[1.,0.,0.],[1.,1.,1.]]] };
    let curved = edge_record(saddle, [[0.,0.,0.],[1.,0.,0.],[1.,1.,1.],[0.,1.,0.]]);
    let direction = Vec3::new(2.,0.,1.) / 5_f64.sqrt();
    let items = outline::stretches(&Query::new(curved),direction,2.,&[]).unwrap();
    super::row("outline-stretch-saddle", [items.len() as f64].into_iter().chain(items.into_iter().flat_map(|s| {
        let [a,b] = s.ends;
        [s.edge as f64,f64::from(s.whole),s.range[0],s.range[1],a.x,a.y,a.z,b.x,b.y,b.z]
    })));

    let mut special = flat.clone();
    special.edges[0].faces.clear();
    special.edges[1].faces = vec![0,0];
    let skip = outline::stretches(&Query::new(special),Vec3::new(0.,0.,-1.),2.,&[]).unwrap();
    let mut nonmanifold = flat;
    nonmanifold.faces.extend([nonmanifold.faces[0].clone(), nonmanifold.faces[0].clone()]);
    nonmanifold.edges[0].faces = vec![0,1,2];
    super::row("outline-stretch-special", [
        skip.len() as f64,
        f64::from(outline::stretches(&Query::new(nonmanifold),Vec3::Z,2.,&[]).is_err()),
        f64::from(box_query.outline_stretches(Coord::new(0.,0.,2.),2.).is_err()),
        f64::from(box_query.outline_stretches(Coord::new(0.,0.,1.),0.).is_err()),
    ]);
}

fn edge_record(surface: Surface, points: [[f64;3];4]) -> Record {
    let edges = (0..4).map(|i| Edge {
        curve: Some(Curve::Line { start: points[i], end: points[(i+1)%4] }),
        interval: [0.,1.], faces: vec![0],
    }).collect();
    let face = Face { parameters: Some(surface.clone()), surface: Some(surface),
        domain: [[0.,1.];2], forward: Some(false), loops: vec![] };
    Record { edges, faces: vec![face] }
}

fn canonical(name: &str, stretches: impl IntoIterator<Item=(bool,[[f64;3];2])>) {
    let mut pieces: Vec<_> = stretches.into_iter().map(|(whole, endpoints)| {
        let [mut a,mut b] = endpoints.map(|p| p.map(|x| (x * 1e8).round() as i64));
        if b < a { std::mem::swap(&mut a,&mut b); }
        (a,b,whole)
    }).collect();
    pieces.sort_unstable();
    super::row(&format!("outline-stretch-{name}"),[pieces.len() as f64].into_iter().chain(
        pieces.into_iter().flat_map(|(a,b,whole)| [f64::from(whole)].into_iter()
            .chain(a.into_iter().chain(b).map(|n| n as f64 / 1e8)))));
}
