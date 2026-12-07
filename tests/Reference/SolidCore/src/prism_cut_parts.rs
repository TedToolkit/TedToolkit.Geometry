use solidcore_ops::{cap::{self, PlanarFace, PrismCut, PrismPart}, make_box, make_cylinder};

pub(super) fn run() {
    let box_body = make_box([0.;3], [10.,20.,30.]).unwrap();
    let (bx, order) = box_body.to_record().unwrap();
    let cylinder = make_cylinder([0.;3], 5., 12.).unwrap();
    let (cyl, cyl_order) = cylinder.to_record().unwrap();
    let mut counts: Vec<_> = (0..cyl.edges.len()).map(|e| (0..cyl.faces.len()).filter(|&f|
        cap::edges_lie_on_face(&cylinder,&cyl_order,f,&cylinder,&cyl_order,&[e],1e-6).unwrap()).count()).collect();
    counts.sort_unstable();
    super::row("prism-cut-cylinder-incidence", counts.into_iter().map(|n| n as f64));
    let distant = make_cylinder([100.,0.,0.], 5., 12.).unwrap();
    let (outer, outer_order) = distant.to_record().unwrap();
    let edges = (0..outer.edges.len()).collect::<Vec<_>>();
    super::row("prism-cut-distant", (0..bx.faces.len()).map(|i|
        f64::from(cap::edges_lie_on_face(&box_body,&order,i,&distant,&outer_order,&edges,1e-6).unwrap())));

    let on = |face, edges: &[usize], tol| cap::edges_lie_on_face(&box_body,&order,face,&box_body,&order,edges,tol);
    let (kept, other) = ((0..bx.faces.len()).find(|&f| on(f,&[0],1e-6).unwrap()).unwrap(),
        (0..bx.faces.len()).find(|&f| !on(f,&[0],1e-6).unwrap()).unwrap());
    let cut = PrismCut { origin: [0.;3], normal: [0.,0.,1.], start: 0., far: 100.,
        cap_tolerance: 1e-6, section_tolerance: 1e-6 };
    let plane = |z, direction| PlanarFace { origin: [1.,1.,z], normal: [0.,0.,direction] };
    let section = [0];
    let cases = [
        (kept,vec![plane(0.,1.)],section.as_slice()),
        (kept,vec![plane(5.,1.)],&section),
        (kept,vec![plane(0.,1.),plane(100.,1.)],&section),
        (other,vec![plane(0.,1.)],&section),
        (kept,vec![plane(0.,1.)],&[]),
        (kept,vec![plane(0.5e-6,-1.)],&section),
        (kept,vec![plane(2e-6,1.)],&section),
        (bx.faces.len(),vec![plane(5.,1.)],&section),
    ];
    super::row("prism-cut-classification", cases.into_iter().map(|(face, planes, section)|
        match cap::prism_part(&box_body,&order,face,&box_body,&order,&planes,section,&cut).unwrap() {
            PrismPart::Dropped => 0., PrismPart::ReachesPast => 1., PrismPart::Kept => 2.,
        }));
    super::row("prism-cut-validation", [
        if on(0,&[],1e-6).unwrap() { 1. } else { 0. },
        if on(bx.faces.len(),&[],1e-6).is_err() { -1. } else { 0. },
        if on(0,&[bx.edges.len()],1e-6).is_err() { -1. } else { 0. },
        if on(0,&[0],0.).is_err() { -1. } else { 0. },
    ]);
}
