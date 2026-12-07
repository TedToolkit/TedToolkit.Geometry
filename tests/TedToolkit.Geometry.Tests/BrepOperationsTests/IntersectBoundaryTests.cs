using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class IntersectBoundaryTests
{
    /// <summary>Verifies sections and isolated contacts for transverse, contacting, separate, and identical boundaries.</summary>
    [Test]
    [Arguments("crossing")]
    [Arguments("shared-face")]
    [Arguments("shared-edge")]
    [Arguments("shared-vertex")]
    [Arguments("disjoint")]
    [Arguments("self")]
    public async Task Should_match_the_pinned_boundary_geometry(string scenario)
    {
        var offset = scenario switch
        {
            "crossing" => new Vector3d(1, 1, 1),
            "shared-face" => new(2, 0, 0),
            "shared-edge" => new(2, 2, 0),
            "shared-vertex" => new(2, 2, 2),
            "disjoint" => new(3, 3, 3),
            _ => default,
        };
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var second = scenario == "self" ? first : BrepPrimitives.CreateBox(Frame3d.Identity.Translate(offset), 2, 2, 2);
        var a = BrepConverter.ToRecord(first);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToRecord(second);
        var hit = BrepOperations.IntersectBoundary(a, b);
        var expected = (await CurvatureSampleReference.Read())[$"brep-boundary-{scenario}"];
        await CheckSpatialGeometry(hit.Curves.ToArray().Select(section => (section.Curve, section.Interval)).ToArray(),
            hit.Points.ToArray().Select(p => p.Point).ToArray(), expected);
        foreach (var section in hit.Curves.ToArray())
            await CheckTrace(first, second, section);
        foreach (var point in hit.Points.ToArray())
        {
            await Assert.That(first.GetFace(point.FirstFace).Surface.Evaluate(point.FirstParameters.X, point.FirstParameters.Y)
                .OffsetFrom(point.Point).Length).IsLessThanOrEqualTo(1e-8);
            await Assert.That(second.GetFace(point.SecondFace).Surface.Evaluate(point.SecondParameters.X, point.SecondParameters.Y)
                .OffsetFrom(point.Point).Length).IsLessThanOrEqualTo(1e-8);
        }
    }

    /// <summary>Verifies that a face-pair query retains the two source IDs and both UV traces on a common outline.</summary>
    [Test]
    public async Task Should_return_paired_traces_for_coincident_selected_faces()
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 0, 0)), 2, 2, 2);
        Point3d interior = new(2, 1, 1);
        var a = first.ClassifyPoint(interior).Boundary!.Value.Face!.Value;
        var b = second.ClassifyPoint(interior).Boundary!.Value.Face!.Value;
        var hit = BrepOperations.IntersectBoundary(BrepConverter.ToRecord(first), a, BrepConverter.ToRecord(second), b);
        await Assert.That(hit.Curves.Length).IsGreaterThanOrEqualTo(4);
        foreach (var section in hit.Curves.ToArray())
        {
            await Assert.That(section.IsCoincidentBoundary).IsTrue();
            await Assert.That(section.FirstFace).IsEqualTo(a);
            await Assert.That(section.SecondFace).IsEqualTo(b);
            await CheckTrace(first, second, section);
        }
    }

    /// <summary>Verifies the two closed sections where a slab crosses a cylindrical wall.</summary>
    [Test]
    public async Task Should_preserve_the_closed_curve_and_face_witnesses_of_each_cylindrical_section()
    {
        var first = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-3, -3, 1)), 6, 6, 2);
        var result = BrepOperations.IntersectBoundary(BrepConverter.ToRecord(first), BrepConverter.ToRecord(second));
        var native = (await CurvatureSampleReference.Read())["brep-boundary-curved"];
        var rows = new List<double[]>();
        foreach (var section in result.Curves.ToArray())
        {
            await CheckTrace(first, second, section);
            var a = section.Curve.Evaluate(section.Interval.Min);
            var m = section.Curve.Evaluate(section.Interval.Midpoint);
            var b = section.Curve.Evaluate(section.Interval.Max);
            rows.Add([a.Z, double.Hypot(a.X, a.Y), m.Z, double.Hypot(m.X, m.Y), b.Z, double.Hypot(b.X, b.Y), a.OffsetFrom(b).Length]);
        }
        await SurfaceControlNetEditTests.CheckValues([rows.Count, result.Points.Length, .. rows.OrderBy(row => row[0]).SelectMany(row => row)], native, 1e-8);
    }

    internal static async Task CheckSpatialGeometry((ICurve3d Curve, ParameterInterval Interval)[] curves, Point3d[] points, double[] native,
        double tolerance = 1e-8)
    {
        await Assert.That(curves.Length + points.Length > 0).IsEqualTo(native[0] > 0);
        await Assert.That(curves.Length).IsEqualTo((int)native[1]);
        await Assert.That(points.Length).IsEqualTo((int)native[2]);
        var expected = Enumerable.Range(0, curves.Length).Select(i =>
            (Start: ReadPoint(native, 3 + i * 6), End: ReadPoint(native, 6 + i * 6))).ToList();
        foreach (var (curve, interval) in curves)
        {
            var a = curve.Evaluate(interval.Min);
            var b = curve.Evaluate(interval.Max, SplineKnotSide.Left);
            var pair = expected.FindIndex(item => (Near(a, item.Start) && Near(b, item.End)) || (Near(a, item.End) && Near(b, item.Start)));
            await Assert.That(pair).IsGreaterThanOrEqualTo(0);
            expected.RemoveAt(pair);
        }
        var expectedPoints = Enumerable.Range(0, points.Length).Select(i => ReadPoint(native, 3 + curves.Length * 6 + i * 3)).ToList();
        foreach (var p in points)
        {
            var match = expectedPoints.FindIndex(expected => Near(expected, p));
            await Assert.That(match).IsGreaterThanOrEqualTo(0);
            expectedPoints.RemoveAt(match);
        }

        bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= tolerance;
        static Point3d ReadPoint(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);
    }

    private static async Task CheckTrace(Brep first, Brep second, BrepBoundaryCurve section)
    {
        var a = first.GetFace(section.FirstFace).Surface;
        var b = second.GetFace(section.SecondFace).Surface;
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var parameter = section.Interval.Evaluate(fraction);
            var point = section.Curve.Evaluate(parameter);
            var u = section.FirstParameters.Evaluate(parameter);
            var v = section.SecondParameters.Evaluate(parameter);
            await Assert.That(a.Evaluate(u.X, u.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-8);
            await Assert.That(b.Evaluate(v.X, v.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-8);
        }
    }
}
