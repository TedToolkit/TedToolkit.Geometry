using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceChartPolesTests
{
    [Test]
    [Arguments("near-apex")]
    [Arguments("far-apex")]
    [Arguments("near-rim")]
    [Arguments("far-rim")]
    [Arguments("near-corner")]
    [Arguments("far-corner")]
    [Arguments("zero-speed")]
    [Arguments("wrapped")]
    [Arguments("wrapped-off")]
    [Arguments("invalid")]
    public async Task Should_match_native_range_admission_and_preserve_the_first_refusal(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("tessellation_pole_ranges", "TEDTOOLKIT_TESSELLATION_POLE_RANGES_REFERENCE");
        var expected = observations[name];
        var surface = Cone(expected[0] == 1);
        var periodic = PeriodicFaceChart.FromSurface(surface);
        var query = name == "invalid" ? new Point2d(double.NaN, 0) : new(expected[2], expected[3]);
        var chart = new SurfaceChartPoles(surface, periodic, expected[1]);

        var admitted = chart.TryClassify(query, SurfaceParameterAxis.V, 0, out var collapsed);

        await Assert.That(admitted).IsEqualTo(expected[5] == 0);
        await Assert.That(collapsed).IsEqualTo(expected[4] == 1);
        if (admitted)
        {
            var edited = periodic.Wrap(query, surface.ActiveSurfaceBounds);
            var on = new Point2d(Math.Clamp(edited.X, 0, 1), Math.Clamp(edited.Y, 0, expected[0] == 1 ? 4 : 1));
            await Assert.That(chart.TryNormalize(query, out var normalized)).IsTrue();
            await Assert.That(normalized).IsEqualTo(on);
            await Assert.That(chart.TryClassify(on, SurfaceParameterAxis.V, 0, out var canonical)).IsTrue();
            await Assert.That(canonical).IsEqualTo(collapsed);
            if (periodic != default)
            {
                await Assert.That(chart.TryNormalizeChart(query, out var lifted)).IsTrue();
                await Assert.That(lifted.Y).IsEqualTo(query.Y);
            }
            await Assert.That(chart.FirstRefusal.HasValue).IsFalse();
            return;
        }
        var refusal = chart.FirstRefusal!.Value;
        await Assert.That(refusal.Parameters).IsEqualTo(query);
        await Assert.That(refusal.Kind).IsEqualTo(expected[6] >= 0
            ? SurfaceChartPoles.RefusalKind.OffRange : SurfaceChartPoles.RefusalKind.InvalidQuery);
        if (expected[6] >= 0)
            await Assert.That(refusal.Distance).IsEqualTo(expected[6]).Within(expected[6] * .0005);
        await Assert.That(chart.TryClassify(new(.5, .5), SurfaceParameterAxis.V, 0, out _)).IsTrue();
        await Assert.That(chart.TryClassify(new(2, 0), SurfaceParameterAxis.V, 0, out _)).IsFalse();
        await Assert.That(chart.FirstRefusal!.Value).IsEqualTo(refusal);
    }

    [Test]
    [Arguments(0d, 0d, false)]
    [Arguments(.0002, 0d, true)]
    [Arguments(0d, .0002, true)]
    public async Task Should_use_incident_record_tolerance_and_keep_the_spatial_edges(double edgeTolerance,
        double vertexTolerance, bool accepted)
    {
        var baseline = CoonsFaceGridTests.TrapezoidSheet(curved: true);
        var loop = baseline.Loops[0];
        var shifted = baseline with
        {
            Loops = [loop with { Trims = [.. loop.Trims.Select(Shift)] }],
            Edges = baseline.Edges.SetItem(2, baseline.Edges[2] with { Tolerance = edgeTolerance }),
            Vertices = baseline.Vertices.SetItem(2, baseline.Vertices[2] with { Tolerance = vertexTolerance }),
        };
        var settings = new BrepTessellationOptions(.025, maximumEdgeLength: 1.25) { UseStructuredFaceGrids = true };

        if (!accepted)
        {
            await Assert.That(() => BrepTessellator.TessellateAll(shifted, settings)).Throws<NotSupportedException>()
                .WithMessageMatching("*face 0*off the surface's parameter range*face tolerance*");
            return;
        }

        var expected = BrepTessellator.TessellateAll(baseline, settings);
        var result = BrepTessellator.TessellateAll(shifted, settings);
        var measured = HollowCylinderTests.MeasureMesh(result);
        var projected = 0d;
        foreach (var t in result.Triangles)
        {
            var (a, b, c) = (result.Vertices[t.A], result.Vertices[t.B], result.Vertices[t.C]);
            projected += .5 * Math.Abs((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
        }
        await Assert.That(projected).IsEqualTo(16).Within(1e-10);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        for (var i = 0; i < result.EdgeVertices.Length; i++)
        {
            var original = expected.EdgeVertices[i].Select(index => expected.Vertices[index]);
            var actual = result.EdgeVertices[i].Select(index => result.Vertices[index]);
            await Assert.That(actual.SequenceEqual(original)).IsTrue();
        }

        static TrimRecord Shift(TrimRecord trim)
        {
            var spline = (SplineCurve2dRecord)trim.ParameterCurve;
            return trim with { ParameterCurve = spline with
            {
                Controls = [.. spline.Controls.Select(p => p.X == 0 ? p with { X = -.0001 } : p)],
            } };
        }
    }

    private static BSplineSurface Cone(bool whole)
    {
        Point2d[] arc = [new(1, 0), new(1, 1), new(0, 1), new(-1, 1), new(-1, 0), new(-1, -1), new(0, -1),
            new(1, -1), new(1, 0)];
        var count = whole ? 9 : 3;
        var controls = new Point3d[2 * count];
        var weights = new double[controls.Length];
        for (var i = 0; i < count; i++)
        {
            weights[i] = weights[i + count] = (i & 1) == 0 ? 1 : Math.Sqrt(.5);
            controls[i + count] = new(arc[i].X, arc[i].Y, 2);
        }
        double[] knots = whole ? [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4] : [0, 0, 0, 1, 1, 1];
        return new(1, 2, controls, [0, 0, 1, 1], knots, weights);
    }
}
