use solidcore::{
    Brep, FaceId, Kernel, Point3, Vec3, VertexId,
    blend::{
        fillet_corner::{p1::face_by_two_edgeuses, p3::{FilletCorner, FilletCornerKind, FilletExecutiveData}},
        fillet_geom::{
            p1::{CornerLookup, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId, FilletVertex, FilletVertexType},
            p2::{SrfSrfOptions, srf_srf_intersection},
        },
        fillet_standard_solver::p1::ConstantRadiusFs,
    },
    intersect::point_class::{PointClassType, PointClassification},
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net},
    query::{api_queries::surface_closest_point, face::p2::{PointClassifyOptions, point_classify}},
    surface::{cone::Cone, extend::Continuity, side::BoxSide, surface::Surface},
    topology::{EdgeuseId, edgeuse::p1::primary_edgeuse},
    EntityRef,
};

pub(super) fn capture(k: &Kernel, target: &mut Brep, corner: VertexId, extending: EdgeuseId, side_use: EdgeuseId,
    side_face: FaceId, support: &Surface) -> Result<(), Box<dyn std::error::Error>>
{
    let tolerance = 1e-6;
    let angle = 0.007;
    let side = support.extended_sides(k, &BoxSide::ALL, Continuity::Tangent, 5.625)?.surface;
    let mut executive = FilletExecutiveData::default();
    executive.extended_surfaces_map.insert(side_face, side.clone());
    let round_corner = FilletCorner::new(FilletCornerKind::ThreeByTwoMixed, Some(corner), None, None, tolerance, angle);
    let corner_id = FilletCornerId(0);
    let on_face = face_by_two_edgeuses(target, Some(side_use), Some(extending), None)?.ok_or("missing rail face")?;
    let on_surface = target.face(on_face)?.surface.clone().ok_or("missing rail support")?;

    let plane = |y0, y1, z0, z1| BSplineSurface::create_bilinear_surface(
        Point3::new(58., y0, z0), Point3::new(62., y0, z0),
        Point3::new(58., y1, z1), Point3::new(62., y1, z1),
    );
    let mut cylinder = Cone::new_cylinder_bounded(Point3::new(58., 19., 14.), Vec3::Y, Vec3::Z, 1.,
        0., 90., 4., false, false, false);
    cylinder.make_nurb(k)?;
    let controls = [(63., 11., 14.), (55., 12., 17.), (63., 13., 20.)].into_iter().map(|(x, z0, z1)|
        vec![CPoint::new(x, 16., z0, NOW), CPoint::new(x, 20., z1, NOW)]).collect();
    let ribbon = BSplineSurface::from_nurb(Net::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.],
        vec![0., 0., 1., 1.])?, false);

    for (name, round) in [
        ("line", Surface::from(plane(16., 20., 12., 14.)?)),
        ("cylinder", Surface::from(cylinder)),
        ("outside-trim", Surface::from(plane(20., 20., 23., 26.)?)),
        ("off-face", Surface::from(plane(16., 18., 12., 14.)?)),
        ("two-branches", Surface::from(ribbon)),
    ] {
        let result = srf_srf_intersection(k, None, None, None, None, &round, &side, tolerance, angle,
            SrfSrfOptions::default())?;
        let curve = result.curve_3d.ok_or("expected an untrimmed section")?;
        let domain = curve.natural_interval();
        let mut pseudo = FilletBrep::new();
        let solver = ConstantRadiusFs::from_edgeuse(k, target, &mut pseudo, FilletSolverId(0), tolerance, angle, angle,
            0.75, 0.75, extending)?;
        let geom = solver.solver.first_fillet_geom()?;
        pseudo.geom_mut(geom)?.set_fillet_surface(Some(round));
        let initial = target.vertex(corner)?.point;
        let candidate = pseudo.brep_mut().add_vertex(initial)?;
        let neighbor = pseudo.brep_mut().add_vertex(initial + Vec3::X)?;
        let mut vertex = FilletVertex::new(k, Some(corner_id));
        vertex.set_fillet_vertex_type(FilletVertexType::RailXExtendedEdgeuse);
        vertex.set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(side_use)));
        pseudo.insert_fillet_vertex(candidate, vertex);
        pseudo.insert_fillet_vertex(neighbor, FilletVertex::new(k, Some(corner_id)));
        let section = pseudo.make_fillet_edge(Some(candidate), Some(neighbor), Some(corner_id))?;
        pseudo.fillet_edge_mut(section)?.set_fillet_edge_type(FilletEdgeType::CrossSection);
        let primary = primary_edgeuse(pseudo.brep(), section)?.ok_or("missing section use")?;
        pseudo.set_edgeuse_fillet_geom(primary, Some(geom))?;
        let lookup = CornerLookup::of_corner(Some(corner_id), &round_corner, &executive);
        let placement = pseudo.calc_rail_int_extended_edgeuse(k, candidate, lookup, &[solver.solver], target);
        let (accepted, point) = match placement {
            Ok(()) => (true, pseudo.vertex_point(candidate)?),
            Err(e) if name == "off-face" && e.blend_failure().is_some() => (false, initial),
            Err(e) => return Err(e.into()),
        };
        let mut inside = false;
        if accepted {
            let drop = surface_closest_point(k, &on_surface, point)?;
            let mut classification = PointClassification::new(tolerance * 10.);
            point_classify(k, target, on_face, drop.uvs[0], &mut classification, PointClassifyOptions::default())?;
            inside = matches!(classification.point_class(), PointClassType::Face | PointClassType::Edge | PointClassType::Vertex);
        }
        print!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}", u8::from(accepted), point.x, point.y, point.z);
        for t in [domain.min(), domain.evaluate(0.5), domain.max()] {
            let p = curve.evaluate_point(k, t)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
        println!("\t{}", u8::from(inside));
    }
    Ok(())
}
