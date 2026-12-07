namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceVertexSectorTests
{
    private const int RowLength = 13;

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_match_native_planar_vertex_sectors(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())["brep-uv-sector-plane"];
        var body = scenario switch
        {
            2 => BrepFaceLoopValidationTests.MakeFace(0),
            3 => BrepFaceVertexUseTests.MakeFace(1),
            4 => BrepFaceVertexUseTests.MakeFace(3),
            5 => BrepFaceVertexUseTests.MakeFace(2),
            _ => BrepFaceVertexUseTests.MakeFace(0),
        };
        var side = new BrepFaceUse(new(0), scenario is 1 or 5);
        var loop = new BrepLoopId(scenario is 2 or 4 ? 1 : 0);
        await Assert.That(body.TryGetFaceVertexSector(side, loop, 0, out var sector)).IsTrue();
        await Compare(sector, native, scenario * RowLength);
        await Assert.That(sector.Vertex.Index).IsEqualTo(scenario is 2 or 4 ? 4 : 0);
        if (scenario == 4)
        {
            await Assert.That(sector.Begin.EdgeParameter).IsNull();
            await Assert.That(sector.End.TrimIndex).IsNull();
        }
        else
        {
            await CheckSpatialParameters(body, side, loop, sector);
            if (scenario == 3)
                await Assert.That(body.GetLoop(loop).GetTrim(0).ParameterCurve).IsNull();
        }
    }

    [Test]
    [Arguments("sphere")]
    [Arguments("torus")]
    public async Task Should_match_native_periodic_sectors_on_each_corner(string name)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-uv-sector-{name}"];
        var body = name == "sphere" ? BrepPrimitives.CreateSphere(Frame3d.Identity, 2) :
            BrepPrimitives.CreateTorus(Frame3d.Identity, 8, 2);
        var face = body.GetFace(new(0));
        var side = new BrepFaceUse(new(0), face.FirstSideIsReversed);
        var loop = face.Loops[0];
        var domain = face.Surface.ActiveSurfaceBounds;
        var sectors = new List<BrepFaceVertexSector>();
        for (var i = 0; i < body.GetLoop(loop).TrimCount; i++)
        {
            if (body.GetLoopTrim(side, loop, i).Edge is null)
                continue;
            await Assert.That(body.TryGetFaceVertexSector(side, loop, i, out var sector)).IsTrue();
            await CheckSpatialParameters(body, side, loop, sector);
            sectors.Add(Normalize(sector, domain));
        }
        var order = sectors.OrderBy(sector => sector.Begin.Parameters.X).ThenBy(sector => sector.Begin.Parameters.Y).ToArray();
        await Assert.That(order.Length).IsEqualTo(native.Length / RowLength);
        for (var i = 0; i < order.Length; i++)
            await Compare(order[i], native, i * RowLength);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_identify_transverse_departures_through_one_or_both_torus_seams(bool both)
    {
        var native = (await CurvatureSampleReference.Read())["brep-uv-sector-torus-crossed"];
        var body = BrepPrimitives.CreateTorus(Frame3d.Identity, 8, 2);
        var face = body.GetFace(new(0));
        var side = new BrepFaceUse(new(0), face.FirstSideIsReversed);
        var loop = face.Loops[0];
        var chart = face.Surface.ActiveSurfaceBounds;
        var index = -1;
        BrepFaceVertexSector original = default;
        for (var i = 0; i < body.GetLoop(loop).TrimCount; i++)
        {
            if (!body.TryGetFaceVertexSector(side, loop, i, out var candidate) ||
                candidate.Begin.Parameters.OffsetFrom(chart.Min).Length > 1e-9)
                continue;
            (index, original) = (i, candidate);
            break;
        }
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var (point, du, dv) = face.Surface.EvaluateWithDerivatives(chart.Min.X, chart.Min.Y);
        var edges = body.Edges.ToArray();
        ReplaceArm(original.Begin, du.Add(dv));
        ReplaceArm(original.End, both ? du.Add(dv).Scale(-1) : dv.Subtract(du));
        var changed = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);
        await Assert.That(changed.TryGetFaceVertexSector(side, loop, index, out var sector)).IsTrue();
        await Compare(Normalize(sector, chart), native, both ? RowLength : 0);
        await Assert.That(sector.MissingSeams).IsEqualTo(both ? SurfaceSeamDirections.Both : SurfaceSeamDirections.U);
        var validation = changed.CheckFaceSeams(new(0));
        await Assert.That(validation.Missing & sector.MissingSeams).IsEqualTo(sector.MissingSeams);
        var vertex = changed.CheckVertex(sector.Vertex);
        await Assert.That((vertex.Issues & BrepVertexIssues.MissingSectorSeam) != 0).IsTrue();
        await Assert.That(vertex.MissingSeams!.Value.Directions & sector.MissingSeams).IsEqualTo(sector.MissingSeams);

        void ReplaceArm(BrepFaceSectorArm arm, Vector3d departure)
        {
            var edge = arm.Edge!.Value.Index;
            var other = point.Along(departure, 1);
            var curve = arm.EdgeParameter == edges[edge].Interval.Min ? new LineSegment3d(point, other) : new(other, point);
            edges[edge] = edges[edge] with { Curve = curve, Interval = new(0, 1) };
        }
    }

    [Test]
    public async Task Should_refine_the_pole_representative_for_an_off_meridian_edge_direction()
    {
        var native = (await CurvatureSampleReference.Read())["brep-uv-sector-sphere-turned"];
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var edges = body.Edges.ToArray();
        var first = edges[0].Curve.Evaluate(edges[0].Interval.Min);
        var last = edges[0].Curve.Evaluate(edges[0].Interval.Max);
        var curve = new BSplineCurve(3, [first, first.Along(new(0, 1, 0), 1), last.Along(new(0, 1, 0), 1), last],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        edges[0] = edges[0] with { Curve = curve, Interval = new(0, 1) };
        var changed = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);
        var face = changed.GetFace(new(0));
        var side = new BrepFaceUse(new(0), face.FirstSideIsReversed);
        var loop = face.Loops[0];
        var sectors = new List<BrepFaceVertexSector>();
        for (var i = 0; i < changed.GetLoop(loop).TrimCount; i++)
        {
            if (changed.GetLoopTrim(side, loop, i).Edge is null)
                continue;
            await Assert.That(changed.TryGetFaceVertexSector(side, loop, i, out var sector)).IsTrue();
            sectors.Add(Normalize(sector, face.Surface.ActiveSurfaceBounds));
        }
        var ordered = sectors.OrderBy(sector => sector.Begin.Parameters.Y).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(native.Length / RowLength);
        for (var i = 0; i < ordered.Length; i++)
        {
            // SolidCore's repaired pole basis has a small longitudinal component even for a meridional departure.
            await Compare(ordered[i], native, i * RowLength, directionTolerance: 2e-5);
            await Assert.That(ordered[i].Begin.Direction.X).IsEqualTo(0).Within(2e-8);
            await Assert.That(ordered[i].End.Direction.X).IsEqualTo(0).Within(2e-8);
        }
    }

    [Test]
    public async Task Should_observe_cancellation_before_projecting_the_sector()
    {
        var body = BrepFaceVertexUseTests.MakeFace(0);
        using var source = new CancellationTokenSource();
        source.Cancel();
        await Assert.That(() => body.TryGetFaceVertexSector(new(new(0), false), new(0), 0, out _, source.Token))
            .Throws<OperationCanceledException>();
    }

    private static async Task CheckSpatialParameters(Brep body, BrepFaceUse side, BrepLoopId loop, BrepFaceVertexSector sector)
    {
        var start = body.GetLoopTrim(side, loop, sector.Begin.TrimIndex!.Value);
        var end = body.GetLoopTrim(side, loop, sector.End.TrimIndex!.Value);
        var startEdge = body.GetEdge(start.Edge!.Value);
        var endEdge = body.GetEdge(end.Edge!.Value);
        await Assert.That(sector.Begin.Edge).IsEqualTo(start.Edge);
        await Assert.That(sector.End.Edge).IsEqualTo(end.Edge);
        await Assert.That(sector.Begin.EdgeParameter).IsEqualTo(start.IsReversed ? startEdge.Interval.Max : startEdge.Interval.Min);
        await Assert.That(sector.End.EdgeParameter).IsEqualTo(end.IsReversed ? endEdge.Interval.Min : endEdge.Interval.Max);
    }

    private static BrepFaceVertexSector Normalize(BrepFaceVertexSector sector, Bounds2d domain) => sector with
    {
        Begin = sector.Begin with { Parameters = Scale(sector.Begin.Parameters, domain) },
        End = sector.End with { Parameters = Scale(sector.End.Parameters, domain) },
    };

    private static Point2d Scale(Point2d parameters, Bounds2d domain) => new(
        Canonical((parameters.X - domain.Min.X) / domain.Width), Canonical((parameters.Y - domain.Min.Y) / domain.Height));

    private static double Canonical(double value) => Math.Abs(value - Math.Round(value)) < 1e-10 ? Math.Round(value) : value;

    private static async Task Compare(BrepFaceVertexSector value, double[] native, int offset, double directionTolerance = 2e-8)
    {
        await Assert.That(value.Begin.Edge.HasValue && value.End.Edge.HasValue).IsEqualTo(native[offset] != 0);
        await Assert.That(value.AngleRadians).IsEqualTo(native[offset + 1]).Within(2e-8);
        await Assert.That((int)value.Seams).IsEqualTo((int)native[offset + 2]);
        await Assert.That((int)value.MissingSeams).IsEqualTo((int)native[offset + 3]);
        await Assert.That(value.Begin.Parameters.X).IsEqualTo(native[offset + 4]).Within(2e-8);
        await Assert.That(value.Begin.Parameters.Y).IsEqualTo(native[offset + 5]).Within(2e-8);
        await Assert.That(value.End.Parameters.X).IsEqualTo(native[offset + 6]).Within(2e-8);
        await Assert.That(value.End.Parameters.Y).IsEqualTo(native[offset + 7]).Within(2e-8);
        await Assert.That(value.Begin.Direction.X).IsEqualTo(native[offset + 8]).Within(directionTolerance);
        await Assert.That(value.Begin.Direction.Y).IsEqualTo(native[offset + 9]).Within(directionTolerance);
        await Assert.That(value.End.Direction.X).IsEqualTo(native[offset + 10]).Within(directionTolerance);
        await Assert.That(value.End.Direction.Y).IsEqualTo(native[offset + 11]).Within(directionTolerance);
        await Assert.That(value.IsOnPole).IsEqualTo(native[offset + 12] != 0);
    }
}
