using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ThickenSheetTests
{
    private const double Tolerance = 1e-5;

    /// <summary>Compares closed shell topology, area and volume with the pinned Rust operation.</summary>
    [Test]
    [Arguments("parabola-in", 2d, false)]
    [Arguments("parabola-out", -2d, false)]
    [Arguments("two-spans", 5d, false)]
    [Arguments("symmetric", 2d, true)]
    [Arguments("rational", 1d, false)]
    [Arguments("trimmed-hole", -2d, false)]
    [Arguments("split-plane", 1d, false)]
    [Arguments("closed-ring", 1d, false)]
    public async Task Should_thicken_a_portable_sheet(string scenario, double thickness, bool symmetric)
    {
        var basis = scenario switch
        {
            "two-spans" => TryFindOffsetSingularityTests.Extrusion([new(-10, 0), new(-5, 5), new(5, 5), new(10, 0)],
                [0, 0, 0, .5, 1, 1, 1]),
            "rational" => TryFindOffsetSingularityTests.Extrusion([new(10, 0), new(10, 10), new(0, 10)],
                [0, 0, 0, 1, 1, 1], [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1]),
            _ => Parabola(),
        };
        var sheet = scenario switch
        {
            "trimmed-hole" => TrimmedAnalyticOffsetTests.CreateTrimmedSheet(basis, hole: true),
            "split-plane" => CreateSplitPlane(),
            "closed-ring" => BrepPrimitives.CreateSurfaceSheet(
                SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 4).ToBSplineSurface()),
            _ => BrepPrimitives.CreateSurfaceSheet(basis),
        };
        var source = BrepConverter.ToRecord(sheet);
        var thickened = BrepOperations.ThickenSheet(source, thickness, symmetric);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(thickened))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged);
        var expected = (await Native())[scenario];
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(ReadOpenEdgeCount(body)).IsEqualTo((int)expected[3]);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[4]).Within(.002);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[5]).Within(.001);
        await CheckWallTrims(body);

        var vertices = body.Vertices.ToArray();
        for (var i = 6; i < expected.Length; i += 3)
        {
            var point = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
            await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length)).IsLessThan(2 * Tolerance);
        }
        if (scenario == "symmetric")
        {
            var arcLength = 10 * (Math.Sqrt(2) + Math.Asinh(1));
            await Assert.That(body.GetVolume(1e-8)).IsEqualTo(20 * Math.Abs(thickness) * arcLength).Within(.002);
        }
        if (scenario == "closed-ring")
        {
            var rings = body.Faces.ToArray().Where(face => face.Plane is not null).ToArray();
            await Assert.That(rings.Length).IsEqualTo(2);
            await Assert.That(rings.All(face => face.Loops.Length == 2)).IsTrue();
        }
    }

    /// <summary>Checks the nonlinear UV parameter of a straight connector beside rational source rails.</summary>
    [Test]
    public async Task Should_keep_shared_rulings_affine_when_rail_weights_differ()
    {
        var basis = new BSplineSurface(2, 1, [new(-10, 0, 0), new(-10, 2, 20), new(0, 10, 0),
            new(0, 11, 20), new(10, 0, 0), new(10, -1, 20)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1.7, 1.7, .9, .9, 1.2, 1.2]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(basis);
        var result = sheet.ThickenSheet(.5);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(ReadOpenEdgeCount(result)).IsEqualTo(0);
        await CheckWallTrims(result);
        var walls = result.Faces[2..].ToArray();
        var connectorTrims = walls.Where(wall => wall.Plane is null).SelectMany(wall => result.GetLoop(wall.Loops[0]).Edges.ToArray())
            .Where(trim => trim.Edge.Index >= 2 * sheet.Edges.Length);
        await Assert.That(connectorTrims.Any(trim => Math.Abs(trim.ParameterCurve.Evaluate(.5).Y - .5) > .01)).IsTrue();
    }

    /// <summary>Checks that a closed spherical sheet uses its two caps and retains one enclosed void.</summary>
    [Test]
    public async Task Should_classify_the_void_inside_a_closed_sheet()
    {
        var sphere = SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 3).ToBSplineSurface();
        var sheet = BrepPrimitives.CreateSurfaceSheet(sphere);
        var body = sheet.ThickenSheet(.5);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(4 * Math.PI / 3 * (3.5 * 3.5 * 3.5 - 27)).Within(1e-5);
    }

    /// <summary>Refuses an offset fold and preserves the input snapshot when construction stops.</summary>
    [Test]
    public async Task Should_refuse_folds_and_invalid_thickness()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(Parabola());
        var before = JsonSerializer.Serialize(BrepConverter.ToRecord(sheet));
        await Assert.That((await Native())["fold-refusal"][0]).IsEqualTo(1d);
        await Assert.That(() => sheet.ThickenSheet(11)).Throws<InvalidOperationException>();
        await Assert.That(() => sheet.ThickenSheet(Tolerance)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.ThickenSheet(2, cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(sheet))).IsEqualTo(before);
    }

    private static BSplineSurface Parabola() =>
        TryFindOffsetSingularityTests.Extrusion([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);

    internal static Brep CreateSplitPlane()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        Point2d[] uv = [new(0, 0), new(4, 0), new(10, 0), new(10, 20), new(0, 20)];
        var vertices = Array.ConvertAll(uv, p => new BrepVertex(plane.Evaluate(p.X, p.Y)));
        var edges = new BrepEdge[uv.Length];
        var trims = new BrepEdgeUse[uv.Length];
        for (var i = 0; i < uv.Length; i++)
        {
            var next = (i + 1) % uv.Length;
            edges[i] = new(new LineSegment3d(vertices[i].Point, vertices[next].Point), new(0, 1), new(i), new(next));
            trims[i] = new(new(i), false, new BSplineCurve2d(1, [uv[i], uv[next]], [0, 0, 1, 1]));
        }
        return new(vertices, edges, [new(trims)], [new(plane, new(0, 0, 10, 20), [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
    }

    private static int ReadOpenEdgeCount(Brep body) =>
        Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length == 1);

    private static async Task CheckWallTrims(Brep body)
    {
        foreach (var face in body.Faces.ToArray())
        foreach (var loopId in face.Loops.ToArray())
        foreach (var trim in body.GetLoop(loopId).Edges.ToArray())
        {
            var edge = body.GetEdge(trim.Edge);
            var curveDomain = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
            foreach (var fraction in new[] { 0d, .17, .53, .89, 1 })
            {
                var uv = trim.ParameterCurve.Evaluate(curveDomain.Evaluate(fraction));
                var actual = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(lifted.OffsetFrom(actual).Length).IsLessThan(Tolerance);
            }
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("sheet_thicken", "TEDTOOLKIT_SHEET_THICKEN_REFERENCE");
}
