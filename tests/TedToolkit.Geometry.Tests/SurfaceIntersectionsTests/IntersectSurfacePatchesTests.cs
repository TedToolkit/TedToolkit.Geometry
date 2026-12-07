using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.SurfaceIntersectionsTests.TorusPairAssertions;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectSurfacePatchesTests
{
    private const double Tolerance = 1e-6;
    private static readonly FaceDomainRecord Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("crossing", 1, 1, 0)]
    [Arguments("closed-loop", 2, 1, 0)]
    [Arguments("isolated-tangent", 3, 0, 1)]
    [Arguments("saddle-vertex", 5, 4, 0)]
    [Arguments("separated", 6, 0, 0)]
    public async Task Should_export_both_lifts_and_match_the_archived_native_sections(string fixture, int kind,
        int expectedCurves, int expectedPoints)
    {
        var a = IntersectSplinesTests.Graph(0);
        var b = IntersectSplinesTests.Graph(kind);
        var first = SurfaceOperations.CreateIntersectionPatch(SurfaceConverter.ToRecord(a), Unit);
        var second = SurfaceOperations.CreateIntersectionPatch(SurfaceConverter.ToRecord(b), Unit);
        var result = SurfaceOperations.IntersectPatches(first, second, Tolerance);
        var json = JsonSerializer.Serialize(result);
        var record = JsonSerializer.Deserialize<SurfaceIntersectionRecord>(json)!;
        await Assert.That(json.Contains("\"TouchingCurves\"", StringComparison.Ordinal)).IsEqualTo(expectedPoints > 0);
        await Assert.That(record.Curves.Length).IsEqualTo(expectedCurves);
        await Assert.That(record.Points.Length).IsEqualTo(expectedPoints);
        await Assert.That(record.Junctions.Length).IsEqualTo(kind == 5 ? 1 : 0);
        if (expectedPoints > 0)
        {
            await VerifyTouchingCurve(record.TouchingCurves.Single(), record.Points.Single());

            var oldJson = JsonSerializer.Serialize(result with { TouchingCurves = default });
            await Assert.That(oldJson.Contains("\"TouchingCurves\"", StringComparison.Ordinal)).IsFalse();
            var oldRecord = JsonSerializer.Deserialize<SurfaceIntersectionRecord>(oldJson)!;
            await Assert.That(oldRecord.TouchingCurves.IsDefault).IsTrue();
            await Assert.That(oldRecord.Points.Single()).IsEqualTo(record.Points.Single());
        }
        else
            await Assert.That(record.TouchingCurves.IsDefault).IsTrue();

        foreach (var section in record.Curves)
        {
            await Assert.That(section.Kind).IsEqualTo(SurfaceIntersectionCurveKind.Crossing);
            await VerifyLifts(section, a, b);
        }

        foreach (var point in record.Points.Concat(record.Junctions))
        {
            var spatial = new Point3d(point.Point.X, point.Point.Y, point.Point.Z);
            await Assert.That(a.Evaluate(point.FirstParameters.X, point.FirstParameters.Y).OffsetFrom(spatial).Length)
                .IsLessThanOrEqualTo(Tolerance);
            await Assert.That(b.Evaluate(point.SecondParameters.X, point.SecondParameters.Y).OffsetFrom(spatial).Length)
                .IsLessThanOrEqualTo(Tolerance);
        }

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = $"spline-pair-{fixture}";
        await Assert.That(record.Points.Length).IsEqualTo((int)native[name][1]);
        if (expectedPoints > 0)
            await Assert.That(native[$"{name}-0"][0]).IsEqualTo(2d);
        var curves = record.Curves.Select(section => (BSplineCurve)CurveConverter.ToKernel(section.Curve)).ToArray();
        if (kind == 2)
        {
            var loop = curves.Single();
            await Assert.That(loop.Evaluate(loop.DomainStart).OffsetFrom(loop.Evaluate(loop.DomainEnd)).Length)
                .IsLessThanOrEqualTo(Tolerance);
        }
        for (var i = 0; i < (int)(native[name][0] + native[name][1]); i++)
        {
            var row = native[$"{name}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var point = new Point3d(row[j], row[j + 1], row[j + 2]);
                var gap = curves.Select(curve => SpatialGap(curve, point))
                    .Concat(record.Points.Select(sample => point.OffsetFrom(new(sample.Point.X, sample.Point.Y, sample.Point.Z)).Length))
                    .DefaultIfEmpty(double.PositiveInfinity).Min();
                await Assert.That(gap).IsLessThanOrEqualTo(2e-5);
            }
        }
    }

    [Test]
    public async Task Should_store_an_isolated_touch_in_both_charts_original_coordinates()
    {
        var a = IntersectSplinesTests.Graph(0);
        var b = IntersectSplinesTests.Graph(3).Reparameterize(new(2, -3, 4, -1));
        var first = (SplineSurfaceRecord)SurfaceConverter.ToRecord(a);
        var second = (SplineSurfaceRecord)SurfaceConverter.ToRecord(b);
        var result = SurfaceOperations.IntersectPatches(first, second, Tolerance);

        var point = result.Points.Single();
        await Assert.That(point.FirstParameters.X).IsEqualTo(.5).Within(Tolerance);
        await Assert.That(point.FirstParameters.Y).IsEqualTo(.5).Within(Tolerance);
        await Assert.That(point.SecondParameters.X).IsEqualTo(3d).Within(Tolerance);
        await Assert.That(point.SecondParameters.Y).IsEqualTo(-2d).Within(Tolerance);
        var contact = result.TouchingCurves.Single();
        await VerifyTouchingCurve(contact, point);

        var xyz = CurveConverter.ToKernel(contact.Curve);
        var firstUv = UvCurveConverter.ToKernel(contact.FirstParameters);
        var secondUv = UvCurveConverter.ToKernel(contact.SecondParameters);
        foreach (var parameter in new[] { 0d, .5, 1d })
        {
            var spatial = xyz.Evaluate(parameter);
            var uv = firstUv.Evaluate(parameter);
            var st = secondUv.Evaluate(parameter);
            await Assert.That(a.Evaluate(uv.X, uv.Y).OffsetFrom(spatial).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(b.Evaluate(st.X, st.Y).OffsetFrom(spatial).Length).IsLessThanOrEqualTo(Tolerance);
        }
    }

    [Test]
    public async Task Should_keep_a_skew_planes_original_coordinates_and_clip_its_intersection()
    {
        var skew = new PlaneSurfaceRecord(default, new(2, 0, 0), new(.5, 1, 0));
        var transverse = new PlaneSurfaceRecord(new(2, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var first = SurfaceOperations.CreateIntersectionPatch(skew, new(.5, .25, 1, .75));
        var second = SurfaceOperations.CreateIntersectionPatch(transverse, new(-1, -1, 1, 1));
        var a = (BSplineSurface)SurfaceConverter.ToKernel(first);
        var b = (BSplineSurface)SurfaceConverter.ToKernel(second);
        await Assert.That(a.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(.5, .25, 1, .75));
        var section = SurfaceOperations.IntersectPatches(first, second).Curves.Single();
        var curve = CurveConverter.ToKernel(section.Curve);
        var endpoints = new[] { curve.Evaluate(curve.DomainStart), curve.Evaluate(curve.DomainEnd) };
        await Assert.That(endpoints.Min(point => point.Y)).IsEqualTo(.25).Within(Tolerance);
        await Assert.That(endpoints.Max(point => point.Y)).IsEqualTo(.75).Within(Tolerance);
        await VerifyLifts(section, a, b);
    }

    [Test]
    public async Task Should_intersect_a_bounded_rational_cylinder_chart()
    {
        var cylinder = new CylinderSurfaceRecord(new(default, new(1, 0, 0), new(0, 1, 0)), 2);
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 0, 1));
        var first = SurfaceOperations.CreateIntersectionPatch(cylinder, new(-.6, -.25, .7, 1.75));
        var second = SurfaceOperations.CreateIntersectionPatch(plane, new(1, .2, 3, 1.5));
        var result = SurfaceOperations.IntersectPatches(first, second);
        var section = result.Curves.Single();
        var curve = CurveConverter.ToKernel(section.Curve);
        var endpoints = new[] { curve.Evaluate(curve.DomainStart), curve.Evaluate(curve.DomainEnd) };
        await Assert.That(endpoints.All(point => Math.Abs(point.X - 2) <= Tolerance && Math.Abs(point.Y) <= Tolerance)).IsTrue();
        await Assert.That(endpoints.Min(point => point.Z)).IsEqualTo(.2).Within(Tolerance);
        await Assert.That(endpoints.Max(point => point.Z)).IsEqualTo(1.5).Within(Tolerance);
        await VerifyLifts(section, (BSplineSurface)SurfaceConverter.ToKernel(first), (BSplineSurface)SurfaceConverter.ToKernel(second));
    }

    [Test]
    public async Task Should_export_rectangular_common_regions_and_reject_invalid_windows_and_tolerance()
    {
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var first = SurfaceOperations.CreateIntersectionPatch(plane, Unit);
        var second = SurfaceOperations.CreateIntersectionPatch(plane, new(.2, .3, 2, 3));
        var overlap = SurfaceOperations.IntersectPatches(first, second).Overlaps.Single();
        await Assert.That(overlap.FirstDomain.UStart).IsEqualTo(.2).Within(Tolerance);
        await Assert.That(overlap.SecondDomain.VEnd).IsEqualTo(1).Within(Tolerance);
        await Assert.That(() => SurfaceOperations.CreateIntersectionPatch(plane, new(1, 0, 0, 1)))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.IntersectPatches(first, second, double.NaN))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static async Task VerifyTouchingCurve(SurfaceTouchingCurveRecord contact, SurfaceIntersectionSampleRecord point)
    {
        double[] knots = [0, 0, 1, 1];
        await Assert.That(contact.Interval).IsEqualTo(new TrimIntervalRecord(0, 1));
        await Assert.That((contact.Curve.Degree, contact.FirstParameters.Degree, contact.SecondParameters.Degree)).IsEqualTo((1, 1, 1));
        await Assert.That(contact.Curve.Weights.IsEmpty).IsTrue();
        await Assert.That(contact.Curve.Knots.AsSpan().SequenceEqual(knots)).IsTrue();
        await Assert.That(contact.FirstParameters.Knots.AsSpan().SequenceEqual(knots)).IsTrue();
        await Assert.That(contact.SecondParameters.Knots.AsSpan().SequenceEqual(knots)).IsTrue();
        await Assert.That(contact.Curve.Controls.AsSpan().SequenceEqual(new[] { point.Point, point.Point })).IsTrue();
        await Assert.That(contact.FirstParameters.Controls.AsSpan().SequenceEqual(new[] { point.FirstParameters, point.FirstParameters })).IsTrue();
        await Assert.That(contact.SecondParameters.Controls.AsSpan().SequenceEqual(new[] { point.SecondParameters, point.SecondParameters })).IsTrue();

        var spatial = CurveConverter.ToKernel(contact.Curve);
        var first = UvCurveConverter.ToKernel(contact.FirstParameters);
        var second = UvCurveConverter.ToKernel(contact.SecondParameters);
        foreach (var parameter in new[] { 0d, .5, 1d })
        {
            await Assert.That(spatial.Evaluate(parameter)).IsEqualTo(new Point3d(point.Point.X, point.Point.Y, point.Point.Z));
            await Assert.That(first.Evaluate(parameter)).IsEqualTo(new Point2d(point.FirstParameters.X, point.FirstParameters.Y));
            await Assert.That(second.Evaluate(parameter)).IsEqualTo(new Point2d(point.SecondParameters.X, point.SecondParameters.Y));
        }
    }

    private static async Task VerifyLifts(SurfaceSectionRecord section, BSplineSurface a, BSplineSurface b)
    {
        var curve = CurveConverter.ToKernel(section.Curve);
        var first = UvCurveConverter.ToKernel(section.FirstParameters);
        var second = UvCurveConverter.ToKernel(section.SecondParameters);
        await Assert.That(first.DomainStart).IsEqualTo(curve.DomainStart);
        await Assert.That(second.DomainEnd).IsEqualTo(curve.DomainEnd);
        await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        for (var i = 0; i <= 8; i++)
        {
            var t = i == 8 ? curve.DomainEnd : curve.DomainStart + (curve.DomainEnd - curve.DomainStart) * (i / 8d);
            var uv = first.Evaluate(t);
            var st = second.Evaluate(t);
            var p = curve.Evaluate(t);
            await Assert.That(a.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(b.Evaluate(st.X, st.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(Tolerance);
        }
    }
}
