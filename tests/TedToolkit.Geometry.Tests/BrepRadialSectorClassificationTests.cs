namespace TedToolkit.Geometry.Tests;

internal sealed class BrepRadialSectorClassificationTests
{
    private static readonly Point3d Contact = new(5, 0, 4);
    private static readonly Point3d SheetOrigin = new(0, 0, 4);
    private static readonly BrepFaceUse Front = new(new(0), false);
    private static readonly Bounds2d SheetBounds = new(0, 0, 10, 3);

    [Test]
    [Arguments("first")]
    [Arguments("second")]
    public async Task Should_identify_either_boundary_and_its_opposite_side_on_the_same_edge(string boundary)
    {
        var (body, edge, sector, sectorSide) = Box();
        var use = boundary == "first" ? sector : body.GetRadialEdgeUses(edge).ToArray().Single(use => use.Face != sector.Face);
        var side = MaterialSide(body, use.Face);
        var row = (await CurvatureSampleReference.Read())[$"radial-class-shared-{boundary}"];

        await Assert.That(body.TryClassifyFaceInRadialSector(sector, sectorSide, .5, use, side, out var same)).IsTrue();
        await Assert.That((int)same).IsEqualTo((int)row[0]);
        await Assert.That(body.TryClassifyFaceInRadialSector(sector, sectorSide, .5, use, Reverse(side), out var mate)).IsTrue();
        await Assert.That((int)mate).IsEqualTo((int)row[1]);
    }

    [Test]
    [Arguments("inside")]
    [Arguments("outside")]
    [Arguments("first")]
    [Arguments("second")]
    [Arguments("near-inside")]
    [Arguments("near-outside")]
    [Arguments("near-coincident")]
    public async Task Should_project_between_snapshots_and_classify_both_face_senses(string name)
    {
        var (body, _, sector, sectorSide) = Box();
        var candidate = Sheet(Direction(name));
        var occurrence = candidate.GetRadialEdgeUses(new(0))[0];
        var row = (await CurvatureSampleReference.Read())[$"radial-class-other-{name}"];
        var sides = new[] { (sectorSide, Front), (sectorSide, Reverse(Front)), (Reverse(sectorSide), Front) };

        for (var i = 0; i < sides.Length; i++)
        {
            var (wedge, faceSide) = sides[i];
            await Assert.That(body.TryClassifyFaceInRadialSector(sector, wedge, .5, occurrence, faceSide, out var actual, candidate))
                .IsTrue();
            await Assert.That((int)actual).IsEqualTo((int)row[i]);
        }
        await Assert.That(candidate.GetEdge(new(0)).Interval).IsEqualTo(new ParameterInterval(2, 8));
    }

    [Test]
    [Arguments("toward-material", -.5)]
    [Arguments("away-from-material", .5)]
    public async Task Should_follow_a_tangent_spline_until_it_parts_from_the_sector_boundary(string name, double bend)
    {
        const double tolerance = 1e-4;
        var (body, _, sector, sectorSide) = Box(tolerance);
        var candidate = Sheet(new(0, 1, 0), bend, tolerance);
        var occurrence = candidate.GetRadialEdgeUses(new(0))[0];
        var row = (await CurvatureSampleReference.Read())[$"radial-class-tangent-{name}"];

        await Assert.That(body.TryClassifyFaceInRadialSector(sector, sectorSide, .5, occurrence, Front, out var actual, candidate)).IsTrue();
        await Assert.That((int)actual).IsEqualTo((int)row[0]);
    }

    [Test]
    [Arguments("inside")]
    [Arguments("outside")]
    [Arguments("first")]
    [Arguments("second")]
    [Arguments("parallel")]
    public async Task Should_classify_a_directed_curve_and_apply_the_coincidence_policy(string name)
    {
        var (body, edge, sector, side) = Box();
        var endpoint = Contact.Along(Direction(name), 1);
        var row = (await CurvatureSampleReference.Read())[$"radial-class-curve-{name}"];
        var parameter = body.GetEdge(edge).Interval.Midpoint;

        for (var i = 0; i < row.Length; i++)
        {
            var reverse = i == 1;
            var curve = reverse ? new LineSegment3d(endpoint, Contact) : new(Contact, endpoint);
            var found = body.TryClassifyCurveInRadialSector(sector, side, parameter, curve, new(0, 1), out var actual,
                reverseCurve: reverse, forceInsideOutside: i == 2);
            await Assert.That(found ? (int)actual : -1).IsEqualTo((int)row[i]);
        }
    }

    [Test]
    [Arguments("bend-inside", -.5)]
    [Arguments("bend-outside", .5)]
    public async Task Should_follow_a_tangent_curve_until_it_clears_the_boundary_tolerance(string name, double bend)
    {
        var (body, edge, sector, side) = Box();
        var row = (await CurvatureSampleReference.Read())[$"radial-class-curve-{name}"];
        var parameter = body.GetEdge(edge).Interval.Midpoint;
        Point3d[] controls = [Contact, Contact.Along(new(0, 1, 0), .5), Contact.Along(new(0, 1, bend), 1)];

        for (var i = 0; i < row.Length; i++)
        {
            var curve = new BSplineCurve(2, controls, [0, 0, 0, 1, 1, 1]);
            await Assert.That(body.TryClassifyCurveInRadialSector(sector, side, parameter, curve, new(0, 1), out var actual,
                reverseCurve: i == 1)).IsTrue();
            await Assert.That((int)actual).IsEqualTo((int)row[i]);
            Array.Reverse(controls);
        }
    }

    [Test]
    public async Task Should_classify_transverse_departures_from_a_lamina_edge()
    {
        var body = Sheet(new(0, 1, 0));
        var candidate = Sheet(new(0, 0, -1));
        var sector = body.GetRadialEdgeUses(new(0))[0];
        var use = candidate.GetRadialEdgeUses(new(0))[0];
        var curve = new LineSegment3d(Contact, Contact.Along(new(0, -1, 1), 1));
        var row = (await CurvatureSampleReference.Read())["radial-class-lamina"];

        await Assert.That(body.TryClassifyFaceInRadialSector(sector, Front, .5, use, Front, out var faceClass, candidate)).IsTrue();
        await Assert.That((int)faceClass).IsEqualTo((int)row[0]);
        await Assert.That(body.TryClassifyCurveInRadialSector(sector, Front, 5, curve, new(0, 1), out var curveClass)).IsTrue();
        await Assert.That((int)curveClass).IsEqualTo((int)row[1]);
    }

    [Test]
    [Arguments("first-side", 1d)]
    [Arguments("mate-side", -1d)]
    public async Task Should_keep_the_zero_sector_class_when_the_candidate_step_leaves_its_support(string name, double sense)
    {
        const double edgeTolerance = 1e-4;
        var sheets = BrepRadialSectorTests.JoinedSheets([new(0, 1, 0), new(0, 1, 0)]);
        var edges = sheets.Edges.ToArray();
        edges[0] = edges[0] with { Tolerance = edgeTolerance };
        var support = new BSplineSurface(1, 2, [default, new(0, .5, 0), new(0, 1, .5), new(1, 0, 0), new(1, .5, 0), new(1, 1, .5)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1]);
        var body = new Brep(sheets.Vertices.ToArray(), edges, sheets.Loops.ToArray(), [new(support, [new(0)]), new(support, [new(1)])],
            sheets.Shells.ToArray(), sheets.Regions.ToArray());
        var thin = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, sense)), new(0, 0, 1, .00025));
        var thinEdges = thin.Edges.ToArray();
        thinEdges[0] = thinEdges[0] with { Tolerance = edgeTolerance };
        var candidate = new Brep(thin.Vertices.ToArray(), thinEdges, thin.Loops.ToArray(), thin.Faces.ToArray(),
            thin.Shells.ToArray(), thin.Regions.ToArray());
        var use = body.GetRadialEdgeUses(new(0))[0];
        var candidateUse = candidate.GetRadialEdgeUses(new(0))[0];
        var row = (await CurvatureSampleReference.Read())[$"radial-class-zero-{name}"];

        for (var i = 0; i < 2; i++)
        {
            var side = new BrepFaceUse(use.Face, i == 1);
            await Assert.That(body.TryClassifyFaceInRadialSector(use, side, .5, candidateUse, Front, out var actual, candidate)).IsTrue();
            await Assert.That((int)actual).IsEqualTo((int)row[i]);
            await Assert.That(actual is BrepRadialFaceClass.ZeroSector or BrepRadialFaceClass.ZeroSectorMate).IsTrue();
        }
    }

    private static (Brep Body, BrepEdgeId Edge, BrepEdgeUseReference Use, BrepFaceUse Side) Box(double tolerance = 1e-5)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        var edge = source.ClosestEdgeTo(Contact)!.Value.Edge!.Value;
        var edges = source.Edges.ToArray();
        edges[edge.Index] = edges[edge.Index] with { Tolerance = tolerance };
        var body = new Brep(source.Vertices.ToArray(), edges, source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());
        var parameter = body.GetEdge(edge).Interval.Midpoint;
        foreach (var use in body.GetRadialEdgeUses(edge))
        {
            var side = MaterialSide(body, use.Face);
            if (body.TryGetEdgeUseBinormal(use, parameter, side, out var frame) && frame.FaceNormal.Z < -.9)
                return (body, edge, use, side);
        }
        throw new InvalidOperationException("Cannot locate the material side of the box's top face.");
    }

    private static BrepFaceUse MaterialSide(Brep body, BrepFaceId face) => body.Regions.ToArray()
        .Where(region => !region.IsVoid).SelectMany(region => region.Shells.ToArray())
        .SelectMany(shell => body.GetShell(shell).Faces.ToArray()).Single(side => side.Face == face);

    private static BrepFaceUse Reverse(BrepFaceUse side) => side with { IsReversed = !side.IsReversed };

    private static Vector3d Direction(string name) => name switch
    {
        "inside" => new(0, 1, -1),
        "outside" => new(0, -1, 1),
        "first" => new(0, 1, 0),
        "second" => new(0, 0, -1),
        "near-inside" => new(0, 1, -1e-5),
        "near-outside" => new(0, 1, 1e-5),
        "near-coincident" => new(0, 1, 1e-6),
        _ => new(1, 0, 0),
    };

    private static Brep Sheet(Vector3d ray, double? bend = null, double tolerance = 1e-5)
    {
        ray.TryNormalizeDirection(out var direction);
        var source = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(SheetOrigin, new(1, 0, 0), direction), SheetBounds);
        var edges = source.Edges.ToArray();
        var faces = source.Faces.ToArray();
        var line = (LineSegment3d)edges[0].Curve;
        edges[0] = edges[0] with { Curve = line.ToBSplineCurve().Reparameterize(new(2, 8)), Interval = new(2, 8), Tolerance = tolerance };
        if (bend is { } k)
        {
            Point3d[] net = [new(0, 0, 4), new(0, 1.5, 4), new(0, 3, 4 + 9 * k),
                new(10, 0, 4), new(10, 1.5, 4), new(10, 3, 4 + 9 * k)];
            var surface = new BSplineSurface(1, 2, net, [0, 0, 10, 10], [0, 0, 0, 3, 3, 3]);
            faces[0] = new(surface, [new(0)]);
        }
        return new(source.Vertices.ToArray(), edges, source.Loops.ToArray(), faces, source.Shells.ToArray(), source.Regions.ToArray());
    }
}
