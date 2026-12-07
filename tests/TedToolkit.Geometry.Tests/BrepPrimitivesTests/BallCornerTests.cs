using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BallCornerTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_two_solidcore_ball_patches_at_a_rounded_pyramid_apex(bool solveFromSupports)
    {
        var observations = await SolidCoreReference.ReadObservations("ball_corners", "TEDTOOLKIT_BALL_CORNERS_SOLIDCORE_REFERENCE");
        const double radius = 2;
        var center = new Point3d(0, 0, 30 - radius * double.Hypot(1.5, 1));
        Vector3d[] contacts = [new(0, 1.5, 1), new(-1.5, 0, 1), new(0, -1.5, 1), new(1.5, 0, 1)];
        Brep? corner;
        var built = solveFromSupports
            ? ExactRoundBuilder.TryCreateBallCorner(contacts.Select(n => MakeSupport(new(0, 0, 30), n, -radius)).ToArray(), center, out corner)
            : BrepPrimitives.TryCreateBallCorner(center, radius, contacts, out corner);
        await Assert.That(built).IsTrue();
        await CheckTopology(corner!, faces: 2, vertices: 4, boundaryEdges: 4, area: PolygonArea(contacts, radius));
        await CheckNativePatches(corner!, "pyramid", center, radius, observations);
    }

    [Test]
    public async Task Should_match_the_three_solidcore_ball_patches_at_a_sharp_apex()
    {
        var observations = await SolidCoreReference.ReadObservations("ball_corners", "TEDTOOLKIT_BALL_CORNERS_SOLIDCORE_REFERENCE");
        var apex = new Point3d(10, 10, 25);
        const double radius = 1.75;
        var contacts = WideContacts();
        var center = apex.Along(new(0, 0, -1), radius / contacts[0].Z);
        var supports = contacts.Select(n => MakeSupport(apex, n, -radius)).ToArray();
        await Assert.That(ExactRoundBuilder.TryCreatePlanarBallCorner(supports, out var corner)).IsTrue();
        await CheckNativePatches(corner!, "wide", center, radius, observations);
    }

    [Test]
    [Arguments("sphere")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    public async Task Should_match_solidcore_rounding_a_sector_with_a_curved_support(string type)
    {
        var observations = await SolidCoreReference.ReadObservations("ball_corners", "TEDTOOLKIT_BALL_CORNERS_SOLIDCORE_REFERENCE");
        var ySide = MakeSupport(default, new(0, -1, 0), -1);
        RollingBallSupport[] supports;
        Point3d center;
        if (type == "sphere")
        {
            supports = [ySide, MakeSupport(default, new(-1, 0, 0), -1), new(new SphereSurface3d(Frame3d.Identity, 10), -1)];
            center = new(1, 1, Math.Sqrt(79));
        }
        else
        {
            const double height = 19;
            var top = new RollingBallSupport(new PlanarSurface3d(new(0, 0, 20), new(1, 0, 0), new(0, 1, 0)), -1);
            var slope = type == "cone" ? -.15 : 0;
            ISurface3d radial = type == "cone" ? new ConeSurface3d(Frame3d.Identity, 10, Math.Atan(slope))
                : new CylinderSurface3d(Frame3d.Identity, 10);
            var section = 10 + height * slope - double.Hypot(slope, 1);
            center = new(Math.Sqrt(section * section - 1), 1, height);
            supports = [new(radial, -1), ySide, top];
        }
        var hint = center.Along(new(.4, -.12, .17), 1);
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, hint, out var corner)).IsTrue();
        await CheckNativePatches(corner!, type, center, 1, observations);
        await CheckTangency(corner!, center, supports);
        var contacts = corner!.Vertices.ToArray().Select(v => v.Point.OffsetFrom(center)).ToArray();
        await CheckTopology(corner, faces: 1, vertices: 3, boundaryEdges: 3, area: PolygonArea(contacts, 1));
    }

    [Test]
    [Arguments("one-plane")]
    [Arguments("three-spheres")]
    public async Task Should_match_solidcore_at_a_certified_corner_of_a_sphere_intersection(string type)
    {
        var observations = await SolidCoreReference.ReadObservations("ball_corners", "TEDTOOLKIT_BALL_CORNERS_SOLIDCORE_REFERENCE");
        var first = SphereSupport(default, 10, -1);
        var second = SphereSupport(new(5, 0, 0), 10, -1);
        RollingBallSupport[] supports;
        Point3d center;
        if (type == "one-plane")
        {
            supports = [new(new PlanarSurface3d(default, new(0, 1, 0), new(1, 0, 0)), -1), first, second];
            center = new(2.5, Math.Sqrt(73.75), 1);
        }
        else
        {
            supports = [second, first, SphereSupport(new(0, 5, 0), 10, -1)];
            center = new(2.5, 2.5, Math.Sqrt(68.5));
        }
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, center.Along(new(.04, -.02, .09), 1), out var corner)).IsTrue();
        await CheckNativePatches(corner!, type, center, 1, observations);
        await CheckTangency(corner!, center, supports);
        var contacts = corner!.Vertices.ToArray().Select(v => v.Point.OffsetFrom(center)).ToArray();
        await CheckTopology(corner, faces: 1, vertices: 3, boundaryEdges: 3, area: PolygonArea(contacts, 1));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_each_isolated_meeting_of_three_spheres_from_its_own_hint(bool opposite)
    {
        var p = new Point3d(1e-4, -2e-4, 3e-4);
        var center = opposite ? p.Along(new(1, 1, 1), 2d / 3) : p;
        RollingBallSupport[] supports =
        [
            SphereSupport(p.Along(new(1, 0, 0), 1), 2, -1),
            SphereSupport(p.Along(new(0, 1, 0), 1), 2, -1),
            SphereSupport(p.Along(new(0, 0, 1), 1), 2, -1),
        ];
        var hint = opposite ? center.Along(new(-.02, .01, -.03), 1) : default;
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, hint, out var corner)).IsTrue();
        await Close(((BallPatchLabel)corner!.Faces[0].SurfaceLabel!).Center.OffsetFrom(center).Length, 0, 1e-12);
        await CheckTangency(corner, center, supports);
    }

    [Test]
    public async Task Should_decline_to_certify_tangent_or_coincident_quadric_offsets()
    {
        var p = new Point3d(1e-4, -2e-4, 3e-4);
        var z = new Vector3d(0, 0, 1);
        RollingBallSupport[] supports =
        [
            SphereSupport(p.Along(z, 1), 2, -1), SphereSupport(p.Along(z, 2), 3, -1), SphereSupport(p.Along(new(1, 0, 0), 1), 2, -1),
        ];
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, default, out _)).IsFalse();
        supports[1] = supports[0];
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, p, out _)).IsFalse();
    }

    [Test]
    [Arguments(1d)]
    [Arguments(1024d)]
    public async Task Should_certify_three_different_quadrics_at_a_translated_corner(double radius)
    {
        var center = new Point3d(1024, -1890, 3072);
        const double slope = .3;
        var section = (5 - double.Hypot(slope, 1)) * radius;
        var sphereOrigin = center.Along(new(0, 0, 1), 10 * radius);
        var cylinderFrame = Frame3d.Identity.Translate(center.Along(new(-1, 0, 0), 4 * radius).OffsetFrom(default));
        var coneFrame = Frame3d.Identity.Translate(center.Along(new(0, -1, 0), section).OffsetFrom(default));
        RollingBallSupport[] supports =
        [
            SphereSupport(sphereOrigin, 11 * radius, -radius),
            new(new CylinderSurface3d(cylinderFrame, 5 * radius), -radius),
            new(new ConeSurface3d(coneFrame, 5 * radius, Math.Atan(slope)), -radius),
        ];
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, center.Along(new(.07, -.04, .03), radius), out var corner)).IsTrue();
        await Close(((BallPatchLabel)corner!.Faces[0].SurfaceLabel!).Center.OffsetFrom(center).Length, 0);
        await CheckTangency(corner, center, supports);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_select_the_nearest_sphere_root_even_with_a_distant_hint(bool lower)
    {
        var z = lower ? -Math.Sqrt(79) : Math.Sqrt(79);
        RollingBallSupport[] supports =
        [
            MakeSupport(default, new(0, -1, 0), -1),
            new(new SphereSurface3d(Frame3d.Identity, 10), -1),
            MakeSupport(default, new(-1, 0, 0), -1),
        ];
        var hint = new Point3d(80, -130, Math.CopySign(1e12, z));
        var center = new Point3d(1, 1, z);
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, hint, out var corner)).IsTrue();
        var ball = (BallPatchLabel)corner!.Faces[0].SurfaceLabel!;
        await Close(ball.Center.OffsetFrom(center).Length, 0);
        await CheckTangency(corner, center, supports);
    }

    [Test]
    public async Task Should_find_the_single_crossing_along_a_direction_parallel_to_a_cone_generator()
    {
        const double slope = .5;
        var radiusAtCenter = 5 + 4 * slope - double.Hypot(slope, 1);
        var center = new Point3d(radiusAtCenter / 2, radiusAtCenter * Math.Sqrt(3) / 2, 4);
        var first = new Vector3d(0, -1, 0);
        var second = new Vector3d(1, 0, -slope).Divide(double.Hypot(slope, 1));
        RollingBallSupport[] supports =
        [
            MakeSupport(center.Along(first, 1), first, -1),
            MakeSupport(center.Along(second, 1), second, -1),
            new(new ConeSurface3d(Frame3d.Identity, 5, Math.Atan(slope)), -1),
        ];
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, center.Along(new(slope, 0, 1), 3), out var corner)).IsTrue();
        await Close(((BallPatchLabel)corner!.Faces[0].SurfaceLabel!).Center.OffsetFrom(center).Length, 0);
        await CheckTangency(corner, center, supports);
    }

    [Test]
    public async Task Should_ignore_the_other_cone_nappe_when_selecting_the_nearest_usable_center()
    {
        const double slope = .5;
        var intercept = 3 - double.Hypot(slope, 1);
        var section = Math.Sqrt(2);
        var center = new Point3d(1, 1, (section - intercept) / slope);
        var otherNappe = new Point3d(1, 1, (-section - intercept) / slope);
        RollingBallSupport[] supports =
        [
            MakeSupport(default, new(-1, 0, 0), -1),
            MakeSupport(default, new(0, -1, 0), -1),
            new(new ConeSurface3d(Frame3d.Identity, 3, Math.Atan(slope)), -1),
        ];
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, otherNappe, out var corner)).IsTrue();
        await Close(((BallPatchLabel)corner!.Faces[0].SurfaceLabel!).Center.OffsetFrom(center).Length, 0);
        await CheckTangency(corner, center, supports);
    }

    [Test]
    public async Task Should_refuse_missed_tangent_coincident_and_collapsed_offset_intersections()
    {
        var xSide = MakeSupport(new(-1, 0, 0), new(-1, 0, 0), -1);
        var ySide = MakeSupport(new(0, 1, 0), new(0, -1, 0), -1);
        RollingBallSupport[] supports = [xSide, ySide, new(new SphereSurface3d(Frame3d.Identity, 1.5), -1)];
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, default, out _)).IsFalse();
        supports[2] = new(new SphereSurface3d(Frame3d.Identity, 3), -1);
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, default, out _)).IsFalse();
        supports[2] = new(new CylinderSurface3d(Frame3d.Identity, 3), -1);
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, default, out _)).IsFalse();
        supports[2] = new(new SphereSurface3d(Frame3d.Identity, 1), -1);
        await Assert.That(ExactRoundBuilder.TryCreateBallCorner(supports, default, out _)).IsFalse();
    }

    private static async Task CheckTangency(Brep corner, Point3d center, RollingBallSupport[] supports)
    {
        var vertices = corner.Vertices.ToArray();
        foreach (var support in supports)
        {
            var projector = new SurfaceProjector(support.Surface);
            var found = false;
            foreach (var vertex in vertices)
            {
                if (!projector.TryProject(vertex.Point, out var projection, 1e-8) ||
                    projection.Point.OffsetFrom(vertex.Point).Length > 1e-9)
                    continue;
                var (_, u, v) = support.Surface.EvaluateWithDerivatives(projection.Parameters.X, projection.Parameters.Y);
                await Assert.That(u.Cross(v).TryNormalizeDirection(out var normal)).IsTrue();
                await Close(center.OffsetFrom(vertex.Point).Dot(normal), support.SignedOffset);
                await Close(center.OffsetFrom(vertex.Point).Cross(normal).Length, 0);
                found = true;
                break;
            }
            await Assert.That(found).IsTrue();
        }
    }

    private static async Task CheckNativePatches(Brep corner, string key, Point3d center, double radius,
        IReadOnlyDictionary<string, double[]> observations)
    {
        await Assert.That(corner.Faces.ToArray().All(face => face.SurfaceLabel is BallPatchLabel label &&
            label.Center.OffsetFrom(center).Length < 1e-9 && label.Radius == radius)).IsTrue();
        var seen = new HashSet<int>();
        foreach (var (name, data) in observations)
        {
            if (!name.StartsWith(key + "-", StringComparison.Ordinal))
                continue;
            await Close(center.OffsetFrom(ReadPoint(data, 0)).Length, 0);
            await Close(radius, data[3]);
            var index = Array.FindIndex(corner.Faces.ToArray(), face => MatchesChart(face.Surface, data));
            await Assert.That(index).IsGreaterThanOrEqualTo(0);
            await Assert.That(seen.Add(index)).IsTrue();
            var surface = corner.Faces[index].Surface;
            for (var i = 13; i < data.Length; i += 11)
            {
                var (point, du, dv) = surface.EvaluateWithDerivatives(data[i], data[i + 1]);
                await Close(point.OffsetFrom(ReadPoint(data, i + 2)).Length, 0);
                await Close(du.Subtract(ReadPoint(data, i + 5).OffsetFrom(default)).Length, 0);
                await Close(dv.Subtract(ReadPoint(data, i + 8).OffsetFrom(default)).Length, 0);
            }
        }
        await Assert.That(seen.Count).IsEqualTo(corner.Faces.Length);
    }

    [Test]
    public async Task Should_solve_translated_planar_supports_with_mixed_signed_offsets()
    {
        var center = new Point3d(1024, -1870, 768);
        const double radius = 1.25;
        Vector3d[] normals = [new(1, .15, 0), new(0, 1, .1), new(.2, 0, 1)];
        var outward = normals.Select(n => n.Divide(n.Length)).ToArray();
        var contacts = outward.Select(n => center.Along(n, radius)).ToArray();
        RollingBallSupport[] supports =
        [
            MakeSupport(contacts[0], normals[0], -radius),
            MakeSupport(contacts[1], normals[1].Scale(-1), radius),
            MakeSupport(contacts[2], normals[2], -radius),
        ];
        await Assert.That(ExactRoundBuilder.TryCreatePlanarBallCorner(supports, out var corner)).IsTrue();
        foreach (var contact in contacts)
            await Close(corner!.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(contact).Length), 0);
        await Close(BrepOperations.Measure(BrepConverter.ToRecord(corner!), 1e-9).SurfaceArea, PolygonArea(outward, radius));
    }

    [Test]
    public async Task Should_refuse_three_offset_planes_that_meet_along_a_line()
    {
        const double radius = 1.25;
        var diagonal = 1 / Math.Sqrt(2);
        Vector3d[] normals = [new(1, 0, 0), new(0, 1, 0), new(diagonal, diagonal, 0)];
        var supports = normals.Select(n => MakeSupport(default(Point3d).Along(n, radius), n, -radius)).ToArray();
        await Assert.That(ExactRoundBuilder.TryCreatePlanarBallCorner(supports, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_fourth_plane_that_does_not_touch_the_same_ball()
    {
        Point3d vertex = new(1, 2, 3);
        RollingBallSupport[] supports =
        [
            MakeSupport(vertex, new(1, 0, 1), -1),
            MakeSupport(vertex, new(0, 1, 1), -1),
            MakeSupport(vertex, new(-1, 0, 1), -1),
            MakeSupport(vertex, new(0, -1, 1), -1),
        ];
        await Assert.That(ExactRoundBuilder.TryCreatePlanarBallCorner(supports, out _)).IsTrue();
        supports[3] = MakeSupport(vertex.Along(new(0, -1, 0), .01), new(0, -1, 1), -1);
        await Assert.That(ExactRoundBuilder.TryCreatePlanarBallCorner(supports, out _)).IsFalse();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_a_wide_triangle_at_an_interior_pole_and_preserve_it_through_step(bool inward)
    {
        var center = new Point3d(2, -3, 4);
        const double radius = 1.75;
        var contacts = WideContacts();
        if (inward)
            Array.Reverse(contacts);

        await Assert.That(BSplineSurface.TryCreateSphericalTriangle(center, radius, contacts[0], contacts[1], contacts[2], out _)).IsFalse();
        await Assert.That(BrepPrimitives.TryCreateBallCorner(center, radius, contacts, out var corner, inwardNormals: inward)).IsTrue();
        var area = PolygonArea(contacts, radius);
        await CheckTopology(corner!, faces: 3, vertices: 4, boundaryEdges: 3, area: area);
        var pole = center.Along(new(0, 0, 1), radius);
        var record = BrepConverter.ToRecord(corner!);
        foreach (var face in corner!.Faces.ToArray())
        {
            await Close(face.Surface.Evaluate(.36, 0).OffsetFrom(pole).Length, 0);
            foreach (var (u, v) in new[] { (.23, .15), (.35, .8), (.8, .6) })
            {
                var (point, du, dv) = face.Surface.EvaluateWithDerivatives(u, v);
                var radial = point.OffsetFrom(center);
                await Close(radial.Length, radius);
                await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
                await Close(normal.Dot(radial), inward ? -radius : radius);
            }
        }

        var file = new StepPart21Writer();
        var items = new StepGeometryWriter(file).AddBrep(record);
        var exchange = StepPart21.Parse(file.WriteFile("ball-corner.stp", "AUTOMOTIVE_DESIGN"));
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "PCURVE")).IsEqualTo(9);
        var restored = new StepGeometryReader(exchange).ReadSurfaceModel(items.SurfaceModel!.Value).Single();
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Loops.All(loop => loop.Trims.Count(trim => trim.SingularVertex.HasValue) == 1)).IsTrue();
        await Close(BrepOperations.Measure(restored, 1e-9).SurfaceArea, area);
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.015) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo(1);
        await Close(observed.Area, area, .012);
    }

    [Test]
    public async Task Should_accept_an_octant_and_reject_invalid_contact_loops()
    {
        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, [x, y, z], out var octant)).IsTrue();
        await CheckTopology(octant!, faces: 1, vertices: 3, boundaryEdges: 3, area: Math.Tau);
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, [x, y], out _)).IsFalse();
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, [x, y, x], out _)).IsFalse();
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, [x, y, default], out _)).IsFalse();
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, [x, y, x.Scale(-1)], out _)).IsFalse();
        Vector3d[] crossed = [new(1, 0, 1), new(-1, 0, 1), new(0, 1, 1), new(0, -1, 1)];
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, crossed, out _)).IsFalse();
        Vector3d[] concave = [new(1, 0, 1), new(0, 1, 1), new(-1, 0, 1), new(0, .2, 1), new(0, -1, 1)];
        await Assert.That(BrepPrimitives.TryCreateBallCorner(default, 2, concave, out _)).IsFalse();
    }

    private static async Task CheckTopology(Brep body, int faces, int vertices, int boundaryEdges, double area)
    {
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.Vertices.Length).IsEqualTo(vertices);
        await Assert.That(restored.Faces.Length).IsEqualTo(faces);
        await Assert.That(restored.Shells.Length).IsEqualTo(1);
        await Assert.That(restored.IsManifoldSolid).IsFalse();
        await Assert.That(record.Faces.All(face => face.SurfaceLabel is BallPatchSurfaceRecord)).IsTrue();
        await Assert.That(record.Loops.All(loop => loop.Trims.Count(trim => trim.SingularVertex.HasValue) == 1)).IsTrue();

        var uses = new List<bool>[restored.Edges.Length];
        for (var i = 0; i < uses.Length; i++)
            uses[i] = [];
        foreach (var face in restored.Faces.ToArray())
        {
            var loop = restored.Loops[face.Loops[0].Index];
            foreach (var use in loop.Edges.ToArray())
            {
                uses[use.Edge.Index].Add(use.IsReversed);
                var edge = restored.Edges[use.Edge.Index];
                foreach (var t in new[] { 0, .18, .53, .86, 1 })
                {
                    var uv = use.ParameterCurve.Evaluate(t);
                    var point = face.Surface.Evaluate(uv.X, uv.Y);
                    await Close(point.OffsetFrom(edge.Curve.Evaluate(t)).Length, 0);
                }
            }
        }
        await Assert.That(uses.Count(use => use.Count == 1)).IsEqualTo(boundaryEdges);
        await Assert.That(uses.All(use => use.Count == 1 || use.Count == 2 && use[0] != use[1])).IsTrue();
        await Assert.That(vertices - uses.Length + faces).IsEqualTo(1);
        await Close(BrepOperations.Measure(record, 1e-9).SurfaceArea, area);
    }

    private static double PolygonArea(Vector3d[] contacts, double radius)
    {
        var dirs = contacts.Select(direction => direction.Divide(direction.Length)).ToArray();
        var a = dirs[0];
        var area = 0d;
        for (var i = 1; i < dirs.Length - 1; i++)
        {
            var b = dirs[i];
            var c = dirs[i + 1];
            area += 2 * Math.Atan2(Math.Abs(a.Dot(b.Cross(c))), 1 + a.Dot(b) + b.Dot(c) + c.Dot(a));
        }
        return area * radius * radius;
    }

    private static bool MatchesChart(BSplineSurface surface, double[] data) =>
        surface.Evaluate(0, 0).OffsetFrom(ReadPoint(data, 4)).Length < 1e-9 &&
        surface.Evaluate(0, 1).OffsetFrom(ReadPoint(data, 7)).Length < 1e-9 &&
        surface.Evaluate(1, 1).OffsetFrom(ReadPoint(data, 10)).Length < 1e-9;

    private static RollingBallSupport MakeSupport(Point3d point, Vector3d normal, double offset)
    {
        var u = new Vector3d(normal.Y, -normal.X, 0);
        return new(new PlanarSurface3d(point, u, normal.Cross(u)), offset);
    }

    private static RollingBallSupport SphereSupport(Point3d center, double radius, double offset) =>
        new(new SphereSurface3d(Frame3d.Identity.Translate(center.OffsetFrom(default)), radius), offset);

    private static Vector3d[] WideContacts()
    {
        var z = Math.Sqrt((1 + 2 * Math.Cos(116 * Math.PI / 180)) / 3);
        var r = Math.Sqrt(1 - z * z);
        return Enumerable.Range(0, 3).Select(i =>
        {
            var angle = Math.Tau * i / 3;
            return new Vector3d(r * Math.Cos(angle), r * Math.Sin(angle), z);
        }).ToArray();
    }

    private static Point3d ReadPoint(double[] data, int i) => new(data[i], data[i + 1], data[i + 2]);

    private static async Task Close(double actual, double expected, double tolerance = 1e-9) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance * Math.Max(1, Math.Abs(expected)));
}
