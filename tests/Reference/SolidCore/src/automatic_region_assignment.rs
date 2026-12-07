use solidcore::{
    Kernel, Point3, Vec2, Vec3,
    blend::fillet_executive::api::create_face_from_surface,
    boolean::api_brep::boolean_difference,
    curve::{curve::Curve, line::Line},
    geom::{extent1d::Extent1d, extent2d::Extent2d},
    primitive::api_primitives::create_box,
    surface::{plane::Plane, surface::Surface},
    topology::{brep::{p2::ArenaNotifyState, p5::create_wire_edge_from_curve, p9::make_shell_vertex},
        edge, edgeuse::p1 as edgeuse, vertex},
};
use solidcore_ops::{Body, session, stitch::stitch};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn main() -> Result<()> {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    for (key, cap) in [("open-pocket", false), ("closed-pocket", true)] {
        let outer = create_box(&mut k, Point3::ZERO, 10., 10., 10.)?;
        let cut = create_box(&mut k, Point3::new(3., 3., 5.), 4., 4., 6.)?;
        let mut body = boolean_difference(&mut k, outer, cut)?;
        let mut point_state = ArenaNotifyState::new(&body);
        for x in [4., 11.] {
            make_shell_vertex(&mut body, None, Point3::new(x, 4., 8.), &mut point_state.env(None))?;
            let line = Line::create_line_segment(3, Point3::new(x, 5., 8.), Point3::new(x, 6., 8.), None)?;
            create_wire_edge_from_curve(&mut k, &mut body, Curve::from(line), Extent1d::from_min_max(0., 1.))?;
        }
        if cap {
            let plane = Plane::new(Point3::new(3., 3., 10.), Vec3::X, Vec3::Y, Vec2::new(1., 1.),
                &Extent2d::from_bounds(0., 0., 4., 4.));
            create_face_from_surface(&mut k, &mut body, &Surface::from(plane))?;
        }
        body.refresh_cached_topology();
        let (result, closed) = stitch(Body::from_kernel(body), 1e-6)?;
        let b = result.kernel();
        print!("{key}\t{}\t{}\t{}", u8::from(closed), b.regions().len(), b.shells().len());
        for x in [4., 11.] {
            let point = Point3::new(x, 4., 8.);
            let point_id = b.vertices().iter().find(|(_, v)| v.point.distance(point) < 1e-9).unwrap().0;
            let point_shells = vertex::shells(&b, point_id)?;
            assert_eq!(point_shells.len(), 1);
            let point_region = b.shell(point_shells[0])?.region.unwrap();
            let start = Point3::new(x, 5., 8.);
            let wire_id = b.edges().iter().find(|(id, _)| {
                edge::is_wire(&b, *id).unwrap_or(false) &&
                    edge::start_end_vertices(&b, *id).unwrap().0.is_some_and(|v| b.vertex(v).unwrap().point.distance(start) < 1e-9)
            }).unwrap().0;
            let wire_owner = edgeuse::shell(&b, edgeuse::primary_edgeuse(&b, wire_id)?.unwrap())?.unwrap();
            let wire_region = b.shell(wire_owner)?.region.unwrap();
            for region in [point_region, wire_region] {
                print!("\t{}\t{}", u8::from(b.infinite_region() == Some(region)), b.region(region)?.is_void());
            }
        }
        println!();
    }
    Ok(())
}
