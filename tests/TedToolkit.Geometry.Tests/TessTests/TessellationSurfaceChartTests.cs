using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class TessellationSurfaceChartTests
{
    private static readonly FrameRecord Frame = new(new(2, -1, 3.5), new(.6, .8, 0), new(0, 0, 1));

    [Test]
    [Arguments("plane")]
    [Arguments("plane-points")]
    [Arguments("cylinder")]
    [Arguments("empty-height")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus-phase")]
    [Arguments("spline")]
    [Arguments("rational")]
    [Arguments("placed-profile-first")]
    [Arguments("placed-angle-first")]
    public async Task Should_match_the_native_chart_and_derivatives(string name)
    {
        var evidence = await SolidCoreReference.ReadObservations("tessellation_surface_chart",
            "TEDTOOLKIT_TESSELLATION_SURFACE_CHART_REFERENCE");
        var row = evidence[name];
        var domain = new Bounds2d(row[0], row[2], row[1], row[3]);
        var surface = Surface(name);
        if (row[4] == 0)
        {
            await Assert.That(() => TessellationSurfaceChart.Create(surface, domain)).Throws<ArgumentException>();
            return;
        }

        var chart = TessellationSurfaceChart.Create(surface, domain);
        var authored = SurfaceConverter.ToKernel(surface);
        await Assert.That(chart.Domain).IsEqualTo(new Bounds2d(chart.MapParameters(domain.Min), chart.MapParameters(domain.Max)));
        for (var index = 5; index < row.Length; index += 16)
        {
            var uv = new Point2d(row[index], row[index + 1]);
            var mapped = chart.MapParameters(uv);
            await Assert.That(mapped.X).IsEqualTo(row[index + 2]).Within(4e-14);
            await Assert.That(mapped.Y).IsEqualTo(row[index + 3]).Within(4e-14);
            await Assert.That(chart.Domain.Contains(mapped, tolerance: 4e-14)).IsTrue();

            var (point, du, dv) = chart.Evaluator.EvaluateWithDerivatives(mapped.X, mapped.Y);
            var expectedPoint = new Point3d(row[index + 4], row[index + 5], row[index + 6]);
            var expectedDu = new Vector3d(row[index + 7], row[index + 8], row[index + 9]);
            var expectedDv = new Vector3d(row[index + 10], row[index + 11], row[index + 12]);
            var expectedNormal = new Vector3d(row[index + 13], row[index + 14], row[index + 15]);
            var normal = Normal(du, dv);
            await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThan(6e-12);
            await Assert.That(du.Subtract(expectedDu).Length).IsLessThan(6e-12);
            await Assert.That(dv.Subtract(expectedDv).Length).IsLessThan(6e-12);
            await Assert.That(normal.Subtract(expectedNormal).Length).IsLessThan(6e-12);

            var (authoredPoint, authoredU, authoredV) = authored.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(authoredPoint).Length).IsLessThan(6e-12);
            await Assert.That(normal.Subtract(Normal(authoredU, authoredV)).Length).IsLessThan(6e-12);
        }
    }

    [Test]
    public async Task Should_mesh_with_the_authored_chart_when_an_analytic_label_is_present()
    {
        var record = CoonsFaceGridTests.TrapezoidSheet(curved: true);
        var face = record.Faces[0] with { SurfaceLabel = new CylinderSurfaceRecord(Frame, 2.5) };
        var chart = TessellationSurfaceChart.Create(face);
        var uv = new Point2d(5, 1);
        await Assert.That(chart.MapParameters(uv)).IsEqualTo(uv);
        await Assert.That(chart.Evaluator.Evaluate(uv.X, uv.Y).OffsetFrom(new(5, 1, 1.25)).Length).IsLessThan(1e-12);

        var options = new BrepTessellationOptions(.025, maximumEdgeLength: 1.25) { UseStructuredFaceGrids = true };
        var baseline = BrepTessellator.TessellateAll(record, options);
        var mesh = BrepTessellator.TessellateAll(record with { Faces = [face] }, options);
        await Assert.That(mesh.Vertices.SequenceEqual(baseline.Vertices)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(baseline.Triangles)).IsTrue();
        await Assert.That(mesh.Vertices.Length).IsGreaterThan(mesh.EdgeVertices.SelectMany(edge => edge).Distinct().Count());
        foreach (var point in mesh.Vertices)
            await Assert.That(point.Z).IsEqualTo(.05 * point.X * point.X).Within(1e-10);
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).InvalidEdges).IsEqualTo(0);
    }

    private static Vector3d Normal(Vector3d du, Vector3d dv) =>
        du.Cross(dv).TryGetLengthAndDirection(out var length, out var unit) && length > 1e-9 ? unit : default;

    private static SurfaceRecord Surface(string name) => name switch
    {
        "plane" => new PlaneSurfaceRecord(new(2, -3, 4), new(2, 1, -.25), new(.75, -1, 1)),
        "plane-points" => new PlaneThroughPointsRecord(new(2, -3, 4), new(4, -2, 3.75), new(2.75, -4, 5)),
        "cylinder" or "empty-height" => new CylinderSurfaceRecord(Frame, 2.5),
        "cone" => new ConeSurfaceRecord(Frame, 2, -.25),
        "sphere" => new SphereSurfaceRecord(Frame, 3.25),
        "torus-phase" => new TorusSurfaceRecord(Frame, 5, 1.25, .43),
        "spline" => new SplineSurfaceRecord(1, 1, [new(0, 0, 0), new(0, 2, .1), new(1, 0, .2), new(1, 2, .6)],
            [0, 0, 1, 1], [0, 0, 1, 1], []),
        "rational" => new HomogeneousSplineSurfaceRecord(1, 1,
            [new(default, 1), new(new(0, 1, .05), .5), new(new(1, 0, .2), 1), new(new(1.5, 3, .9), 1.5)],
            [0, 0, 1, 1], [0, 0, 1, 1]),
        "placed-profile-first" or "placed-angle-first" => new PlacedRevolutionSurfaceRecord(
            new SplineCurveRecord(1, [new(3, 0, 1), new(2, 0, 4)], [-2, -2, 3, 3], []), default, new(0, 0, 1),
            [1.1, .2, 0, 0, .1, .8, .3, 0, 0, .15, 1.05, 0, 2.4, -1.5, .7, 1], name == "placed-profile-first"),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };
}
