using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class FoldedParameterCurveTests
{
    private static readonly ParameterInterval Unit = new(0, 1);
    private static readonly ParameterInterval Chain = new(0, 2);

    [Test]
    public async Task Should_read_the_spatial_chain_from_each_side_of_its_joint()
    {
        var source = Corner();
        var native = (await ReadRust())["corner-jets"];
        var s = Math.Sqrt(2);
        Point3d[][] expected =
        [
            [new(0, 2, 0), new(-2 * s, 0, 0), new(4 * s - 4, -4, 0), new(12 * (2 - s), 12 * (2 - s), 0)],
            [new(0, 2, 0), new(0, 0, 3), default, default],
        ];
        SplineKnotSide[] sides = [SplineKnotSide.Left, SplineKnotSide.Right];
        for (var side = 0; side < 2; side++)
        {
            var jet = source.EvaluateJet(1, sides[side]);
            Point3d[] terms = [jet.Position, AsPoint(jet.FirstDerivative), AsPoint(jet.SecondDerivative), AsPoint(jet.ThirdDerivative!.Value)];
            for (var order = 0; order < terms.Length; order++)
            {
                var index = 12 * side + 3 * order;
                await Assert.That(Distance(terms[order], expected[side][order])).IsLessThan(1e-13);
                await Assert.That(Distance(terms[order], new(native[index], native[index + 1], native[index + 2]))).IsLessThan(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_preserve_the_folded_parameter_jet_from_each_side_of_the_corner()
    {
        var rust = await ReadRust();
        var label = new CylinderFaceLabel(default, 2);
        var surface = new CylinderSurface3d(default, 2);
        var edge = new SurfaceBoundaryEdge(Corner(), Chain, true);
        if (!SurfaceParameterCurves.TryRecoverFoldedEdge(label, edge, out var curve))
            throw new InvalidOperationException("The cylinder chain needs a folded curve.");
        await Compare(curve, rust["cylinder-corner"]);
        await Assert.That(curve.Knots.ToArray().Count(knot => knot == 1)).IsEqualTo(7);
        var typed = (ICurve3d)UvCurveConverter.ToKernel(UvCurveConverter.ToRecord(curve));
        var left = typed.EvaluateJet(1, SplineKnotSide.Left);
        var right = typed.EvaluateJet(1, SplineKnotSide.Right);
        var s = Math.Sqrt(2);
        await Assert.That(left.Position.X).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(right.Position).IsEqualTo(left.Position);
        await Assert.That(left.FirstDerivative.X).IsEqualTo(s).Within(1e-11);
        await Assert.That(left.SecondDerivative.X).IsEqualTo(2 - 2 * s).Within(1e-11);
        await Assert.That(left.ThirdDerivative!.Value.X).IsEqualTo(-12 + 8 * s).Within(1e-8);
        await Assert.That(right.FirstDerivative.Y).IsEqualTo(3d).Within(1e-11);
        await Assert.That(right.SecondDerivative.Y).IsEqualTo(0d).Within(1e-12);
        await AssertLift(surface, edge.Curve, Chain, curve, 3e-7);
        if (!SurfaceParameterCurves.TryRecoverFittedLoop(surface, [new(edge)], out var fitted))
            throw new InvalidOperationException("The fitted loop path should use the folded construction.");
        await Assert.That(((BSplineCurve2d)fitted[0]).Degree).IsEqualTo(7);
    }

    [Test]
    public async Task Should_cut_the_cone_form_at_the_quarter_crossing_inside_a_spatial_span()
    {
        var native = await ReadRust();
        var stations = native["cone-curve"];
        var form = ConeForm();
        var range = new ParameterInterval(.15, .85);
        var edge = ConicRamp(2.7, 4.8, 2, .2, 1, 3);
        if (!BrepConverter.TryRecoverFoldedParameterCurve(form, WriteEdge(edge, range, 0, 1), out var record))
            throw new InvalidOperationException("The conical edge needs a folded curve on the form.");
        var curve = (BSplineCurve2d)UvCurveConverter.ToKernel(record);
        await Compare(curve, native["cone-quarter-form"]);
        var knots = curve.Knots.ToArray();
        var crossing = knots.First(t => t > range.Min && t < range.Max && Math.Abs(curve.Evaluate(t).X - 2) < 1e-10);
        await Assert.That(knots.Count(t => t == crossing)).IsEqualTo(7);
        var jet = (ICurve3d)curve;
        var left = jet.EvaluateJet(crossing, SplineKnotSide.Left);
        var right = jet.EvaluateJet(crossing, SplineKnotSide.Right);
        await Assert.That(left.FirstDerivative.X).IsEqualTo(right.FirstDerivative.X).Within(5e-11);
        await Assert.That(Math.Abs(left.SecondDerivative.X - right.SecondDerivative.X)).IsGreaterThan(.1);
        for (var i = 0; i < stations.Length; i += 7)
        {
            var t = stations[i];
            var source = edge.EvaluateJet(t);
            await Assert.That(Distance(source.Position, new(stations[i + 1], stations[i + 2], stations[i + 3])))
                .IsLessThan(1e-12);
            await Assert.That(Distance(AsPoint(source.FirstDerivative), new(stations[i + 4], stations[i + 5], stations[i + 6])))
                .IsLessThan(1e-11);
        }
        await AssertLift(form.Spline, edge, range, curve, 3e-7);
    }

    [Test]
    public async Task Should_merge_a_crossing_near_the_endpoint_and_decline_an_off_surface_edge()
    {
        var rust = await ReadRust();
        var label = new CylinderFaceLabel(default, 2);
        var form = SurfaceSplineForm.Create(label, new(-.05, 0, .7, 4));
        var near = ConicRamp(-2e-12, .6, 2, 0, 1, 1);
        if (!SurfaceParameterCurves.TryRecoverFoldedEdge(form, new(near, Unit), out var result))
            throw new InvalidOperationException("A near-quarter edge should fit.");
        await Compare(result, rust["near-quarter"]);
        var knots = result.Knots.ToArray().Distinct().ToArray();
        await Assert.That(knots.Zip(knots.Skip(1), (a, b) => b - a).Min()).IsGreaterThan(.01);
        var ruling = new BSplineCurve(1, [new(0, 2, 0), new(0, 2, 3)], [0, 0, 2, 2]);
        if (!SurfaceParameterCurves.TryRecoverFoldedEdge(label, new(ruling, Chain), out var polynomial))
            throw new InvalidOperationException("A polynomial ruling on the cylinder should lift.");
        await Compare(polynomial, rust["polynomial-ruling"]);
        await Assert.That(rust["off-support"][0]).IsEqualTo(0d);
        await Assert.That(SurfaceParameterCurves.TryRecoverFoldedEdge(new CylinderFaceLabel(default, 2.03),
            new(Corner(), Chain), out var refused)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(SurfaceParameterCurves.TryRecoverFoldedEdge(new SphereFaceLabel(default, 2), new(near, Unit), out _)).IsFalse();
    }

    [Test]
    public async Task Should_round_trip_and_mesh_a_cone_face_with_two_folded_trims()
    {
        var form = ConeForm();
        var low = ConicRamp(2.7, 4.8, 2, .2, 1, 3);
        var high = ConicRamp(2.7, 4.8, 2, .2, 1.5, 3.5);
        Point3d[] points = [low.Evaluate(0), low.Evaluate(1), high.Evaluate(1), high.Evaluate(0)];
        EdgeRecord[] edges =
        [
            WriteEdge(low, Unit, 0, 1), new(new SegmentRecord(At(points[1]), At(points[2])), 0, 1, 1, 2, false, null),
            WriteEdge(high, Unit, 3, 2), new(new SegmentRecord(At(points[0]), At(points[3])), 0, 1, 0, 3, false, null),
        ];
        if (!BrepConverter.TryRecoverFoldedParameterCurve(form, edges[0], out var p0) ||
            !BrepConverter.TryRecoverFoldedParameterCurve(form, edges[2], out var p2))
            throw new InvalidOperationException("Both curved sides need a UV curve.");
        ParameterLoopUse[] uses = [new(0, AuthoredCurve: p0), new(1), new(2, true, p2), new(3, true)];
        if (!BrepConverter.TryRecoverExactParameterLoop(form.Spline, edges, uses, out var loop, faceDomain: form.ModeledDomain))
            throw new InvalidOperationException("The folded trims should join the straight sides.");
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [.. points.Select(p => new VertexRecord(At(p), null))], [.. edges], [loop], [BrepConverter.CreateAnalyticFace(form, [0])],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var area = .5 * (4.8 - 2.7) * (2 + .2 * 2.25) * double.Hypot(1, .2);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(area).Within(3e-6);
        var mesh = BrepTessellator.TessellateAll(record, 64);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(10);
        foreach (var point in mesh.Vertices)
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(2 + .2 * point.Z).Within(4e-11);
    }

    private static async Task Compare(BSplineCurve2d curve, double[] native)
    {
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(curve.Degree).IsEqualTo((int)native[1]);
        await Assert.That(curve.DomainStart).IsEqualTo(native[3]);
        await Assert.That(curve.DomainEnd).IsEqualTo(native[^5]);
        for (var i = 3; i < native.Length; i += 5)
        {
            var t = native[i];
            var side = t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var (point, derivative) = curve.EvaluateWithDerivative(t, side);
            await Assert.That(Math.Abs(point.X - native[i + 1])).IsLessThan(5e-7);
            await Assert.That(Math.Abs(point.Y - native[i + 2])).IsLessThan(5e-7);
            await Assert.That(Math.Abs(derivative.X - native[i + 3])).IsLessThan(2e-5);
            await Assert.That(Math.Abs(derivative.Y - native[i + 4])).IsLessThan(2e-5);
        }
    }

    private static async Task AssertLift(ISurface3d surface, ICurve3d edge, ParameterInterval range, ICurve2d curve, double tolerance)
    {
        for (var i = 0; i <= 256; i++)
        {
            var parameter = range.Evaluate(i / 256d);
            var uv = curve.Evaluate(parameter);
            await Assert.That(Distance(surface.Evaluate(uv.X, uv.Y), edge.Evaluate(parameter))).IsLessThanOrEqualTo(tolerance);
        }
    }

    private static SurfaceSplineForm ConeForm() =>
        SurfaceSplineForm.Create(new ConeFaceLabel(default, 2, Math.Atan(.2)), new(2.6, 0, 5, 4));

    private static HomogeneousBSplineCurve Corner()
    {
        var w = Math.Sqrt(.5);
        return new(2, [new(new(2, 0, 0), 1), new(new(2 * w, 2 * w, 0), w), new(new(0, 2, 0), 1),
            new(new(0, 2, 1.5), 1), new(new(0, 2, 3), 1)], [0, 0, 0, 1, 1, 2, 2, 2]);
    }

    private static HomogeneousBSplineCurve ConicRamp(double start, double end, double radius, double slope, double z0, double z1)
    {
        var middle = (start + end) / 2;
        (double X, double Y, double W)[] arc =
        [
            (Math.Cos(start), Math.Sin(start), 1),
            (Math.Cos(middle), Math.Sin(middle), Math.Cos((end - start) / 2)),
            (Math.Cos(end), Math.Sin(end), 1),
        ];
        var controls = new HomogeneousPoint3d[4];
        for (var i = 0; i < controls.Length; i++)
        {
            (double X, double Y, double Z, double W) first = i < 3 ? Product(i, z0, (3d - i) / 3) : default;
            (double X, double Y, double Z, double W) second = i > 0 ? Product(i - 1, z1, i / 3d) : default;
            controls[i] = new(new(first.X + second.X, first.Y + second.Y, first.Z + second.Z), first.W + second.W);
        }
        return new(3, controls, [0, 0, 0, 0, 1, 1, 1, 1]);

        (double X, double Y, double Z, double W) Product(int index, double height, double coefficient)
        {
            var (x, y, w) = arc[index];
            var r = radius + slope * height;
            return (x * r * coefficient, y * r * coefficient, w * height * coefficient, w * coefficient);
        }
    }

    private static EdgeRecord WriteEdge(HomogeneousBSplineCurve curve, ParameterInterval range, int start, int end) =>
        new(new HomogeneousSplineCurveRecord(curve.Degree,
            [.. curve.ControlPoints.ToArray().Select(p => new HomogeneousCoordinate3(new(p.Numerator.X, p.Numerator.Y, p.Numerator.Z), p.Weight))],
            [.. curve.Knots]), range.Min, range.Max, start, end, false, null);

    private static Coordinate3 At(Point3d point) => new(point.X, point.Y, point.Z);
    private static Point3d AsPoint(Vector3d value) => new(value.X, value.Y, value.Z);
    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("folded_trims", "TEDTOOLKIT_FOLDED_TRIMS_SOLIDCORE_REFERENCE");
}
