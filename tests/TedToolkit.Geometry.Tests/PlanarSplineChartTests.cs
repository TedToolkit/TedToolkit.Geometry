using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSplineChartTests
{
    private static readonly ImmutableArray<double> Unit = [0d, 0d, 1d, 1d];
    private static readonly ImmutableArray<double> Knots = [-2d, -2d, 3d, 3d];
    private static readonly Bounds2d Square = new(-1, -1, 1, 1);

    [Test]
    public async Task Should_match_native_frame_and_project_rational_controls_in_their_original_parameters()
    {
        var native = await ReadNative();
        var source = Source();
        var surface = SurfaceConverter.ToKernel(source.Faces[0].Surface!);
        if (!PlanarSplineChart.TryCreate(surface, out var chart))
            throw new InvalidOperationException("A planar tensor should produce a plane chart.");
        await SplineSpaceTests.Match(Frame(chart.Plane), native["frame"], "native plane chart");
        var edge = CurveConverter.ToKernel(source.Edges[0].Curve);
        var projected = (HomogeneousBSplineCurve2d)chart.ProjectCurve(edge);
        var controls = projected.ControlPoints.ToArray().SelectMany(c => new[] { c.Numerator.X, c.Numerator.Y, c.Weight });
        await SplineSpaceTests.Match([.. projected.Knots, .. controls], native["projection"], "rational UV controls");
        await SplineSpaceTests.Match(Values(projected), native["values"], "spatial parameter identity");
        foreach (var t in new[] { -2d, 0d, 3d })
        {
            var actual = projected.Evaluate(t);
            var lifted = chart.Plane.Evaluate(actual.X, actual.Y);
            var expected = edge.Evaluate(t);
            await Assert.That(lifted.OffsetFrom(expected).Length).IsLessThan(1e-13);
        }

        var homogeneous = new HomogeneousBSplineSurface(1, 1,
            [H(2, 3, 4, 1), H(2, 5, 4, 2), H(4, 3, 4, 3), H(4, 5, 4, 4)], Unit.AsSpan(), Unit.AsSpan());
        await Assert.That(PlanarSplineChart.TryCreate(homogeneous, out var rationalChart)).IsTrue();
        await Assert.That(rationalChart!.Plane.Origin.Z).IsEqualTo(4).Within(1e-14);
        var signed = new HomogeneousBSplineSurface(1, 1,
            [H(2, 3, 4, 1), H(2, 5, 4, 2), H(4, 3, 4, 3), H(4, 5, 4, -1)], Unit.AsSpan(), Unit.AsSpan());
        await Assert.That(PlanarSplineChart.TryCreate(signed, out _)).IsFalse();
        await Assert.That(PlanarSplineChart.TryCreate(surface, out _, new Bounds2d(-1, 0, 1, 1))).IsFalse();

        static HomogeneousPoint3d H(double x, double y, double z, double w) => new(new(x * w, y * w, z * w), w);
    }

    [Test]
    public async Task Should_rechart_a_record_face_and_keep_boundary_geometry_and_traversal()
    {
        var native = await ReadNative();
        var original = Source();
        var result = Adopt(original);
        var face = result.Faces[0];
        var plane = (PlanarSurface3d)SurfaceConverter.ToKernel(face.Plane!);
        var box = face.ModeledDomain!.Value;
        await SplineSpaceTests.Match([.. Frame(plane), box.UStart, box.UEnd, box.VStart, box.VEnd], native["adopted"],
            "native analytic face and domain");
        var trims = result.Loops[face.Loops[0]].Trims;
        await SplineSpaceTests.Match(trims.SelectMany(t => new[] { (double)t.Edge!.Value, Value(!t.IsReversed) }).ToArray(),
            native["loop-order"], "loop order and orientation");
        await SplineSpaceTests.Match(trims.SelectMany(t => Values(UvCurveConverter.ToKernel((UvCurveRecord)t.ParameterCurve))).ToArray(),
            native["trim-values"], "native trim positions");
        await SplineSpaceTests.Match([Value(BrepOperations.HasRectangularFaceTrim(result, 0, Square))], native["rectangle"],
            "native rectangle selection");
        var reversed = face with { Plane = new PlaneSurfaceRecord(new(3, 4, 4), new(0, 1, 0), new(1, 0, 0)) };
        await SplineSpaceTests.Match([Value(BrepOperations.HaveOpposedFaceOrientations(face, face)!.Value),
            Value(BrepOperations.HaveOpposedFaceOrientations(face, reversed)!.Value)], native["orientation"], "natural orientation");
        await Assert.That(BrepOperations.HaveOpposedFaceOrientations(face, face with { FirstSideIsReversed = true })!.Value).IsFalse();

        await Assert.That(result.Edges == original.Edges && result.Vertices == original.Vertices && result.Shells == original.Shells).IsTrue();
        await Assert.That(original.Faces[0].Plane is null && face.Surface is null).IsTrue();
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!, validateTopology: true);
        await Assert.That(body.GetFace(new(0)).Plane is not null).IsTrue();
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(4).Within(1e-9);
    }

    [Test]
    public async Task Should_use_edge_parameters_for_partial_trims_and_keep_other_face_charts()
    {
        var native = await ReadNative();
        var original = Source();
        var extension = new SplineCurveRecord(1, [new(1.6, 3, 4), new(4.4, 3, 4)], [-3, -3, 4, 4], []);
        original = original with { Edges = original.Edges.SetItem(0, original.Edges[0] with { Curve = extension }) };
        var result = Adopt(original);
        var trim = result.Loops[0].Trims[0];
        await Assert.That(trim.ParameterInterval).IsEqualTo(new TrimIntervalRecord(-2, 3));
        var curve = (BSplineCurve2d)UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
        await Assert.That(curve.DomainStart).IsEqualTo(-3);
        await Assert.That(curve.DomainEnd).IsEqualTo(4);
        var box = result.Faces[0].ModeledDomain!.Value;
        await Assert.That(box.UStart).IsEqualTo(-1.4).Within(1e-14);
        var first = curve.Evaluate(-2);
        var last = curve.Evaluate(3);
        await SplineSpaceTests.Match([trim.ParameterInterval!.Value.Start, trim.ParameterInterval.Value.End,
            box.UStart, box.UEnd, box.VStart, box.VEnd, .. curve.Knots, first.X, first.Y, last.X, last.Y],
            native["partial-edge"], "spatial edge's native interval and full trim hull");
        result.ValidateTopology(requireMatchingTrimParameters: true);

        var shared = original with { Faces = [original.Faces[0], original.Faces[0]] };
        var recharted = Adopt(shared);
        await Assert.That(recharted.Faces[0].Loops[0]).IsEqualTo(1);
        await Assert.That(recharted.Faces[1].Loops[0]).IsEqualTo(0);
        await Assert.That(ReferenceEquals(recharted.Loops[0], shared.Loops[0])).IsTrue();
    }

    [Test]
    public async Task Should_match_native_face_and_hull_refusals()
    {
        var native = await ReadNative();
        var source = Source();
        var face = source.Faces[0];
        var raised = face.Surface! with { Controls = face.Surface!.Controls.SetItem(3, new(4, 5, 4.001)) };
        var warped = source with { Faces = [face with { Surface = raised }] };
        var vertex = source with { Faces = [face with { Loops = [0, 1] }], Loops = [source.Loops[0], LoopRecord.FromVertex(0)] };
        var line = source with { Edges = source.Edges.SetItem(0, source.Edges[0] with { Curve = new SegmentRecord(new(2, 3, 4), new(4, 3, 4)) }) };
        var missing = source with { Loops = [source.Loops[0] with
            { Trims = source.Loops[0].Trims.SetItem(0, source.Loops[0].Trims[0] with { Edge = 9 }) }] };
        await SplineSpaceTests.Match([Value(!BrepOperations.TryUsePlanarFaceSupport(warped, 0, out _)),
            Value(Rejects<NotSupportedException>(vertex)), Value(Rejects<NotSupportedException>(line)),
            Value(Rejects<ArgumentException>(missing))], native["face-refusals"], "native face refusals");

        var diagonal = new BSplineCurve2d(1, [new(0, 0), new(1, 2)], Knots.AsSpan());
        await Assert.That(PlanarSplineChart.TryGetTrimBounds([diagonal], out var bounds)).IsTrue();
        await SplineSpaceTests.Match([bounds.Min.X, bounds.Max.X, bounds.Min.Y, bounds.Max.Y], native["hull-bounds"], "control hull");
        var overflow = new HomogeneousBSplineCurve2d(1, [new(new(0, 0), 1), new(new(double.MaxValue, 0), Math.ScaleB(1, -1022))], Knots.AsSpan());
        var negative = new HomogeneousBSplineCurve2d(1, [new(new(0, 0), 1), new(new(-1, -1), -1)], Knots.AsSpan());
        Action invalid = () => _ = new BSplineCurve2d(1, [new(0, 0), new(1, double.NaN)], Knots.AsSpan());
        await Assert.That(invalid).Throws<ArgumentException>();
        await SplineSpaceTests.Match([Value(!PlanarSplineChart.TryGetTrimBounds([overflow], out _)),
            Value(!PlanarSplineChart.TryGetTrimBounds([negative], out _)), 1, Value(!PlanarSplineChart.TryGetTrimBounds([], out _))],
            native["hull-refusals"], "native invalid hulls");
    }

    [Test]
    public async Task Should_match_native_rectangular_trim_requirements()
    {
        var native = await ReadNative();
        var adopted = Adopt(Source());
        var curves = adopted.Loops[0].Trims.Select(t => UvCurveConverter.ToKernel((UvCurveRecord)t.ParameterCurve)).ToArray();
        var near = (ICurve2d[])curves.Clone();
        var curved = (ICurve2d[])curves.Clone();
        near[0] = Inward(1e-6);
        curved[0] = Inward(1e-4);
        var hole = adopted with { Faces = [adopted.Faces[0] with { Loops = [0, 0] }] };
        await SplineSpaceTests.Match([Value(PlanarSplineChart.IsRectangularTrim(near, Square)),
            Value(!PlanarSplineChart.IsRectangularTrim(curved, Square)), Value(!PlanarSplineChart.IsRectangularTrim(curves.AsSpan(0, 3), Square)),
            Value(!BrepOperations.HasRectangularFaceTrim(hole, 0, Square))], native["trim-refusals"], "native complete sides");

        static BSplineCurve2d Inward(double height) => new(2, [new(-1, -1), new(0, -1 + height), new(1, -1)], [0, 0, 0, 1, 1, 1]);
    }

    private static double[] Frame(PlanarSurface3d plane) =>
        [plane.Origin.X, plane.Origin.Y, plane.Origin.Z, plane.AxisU.X, plane.AxisU.Y, plane.AxisU.Z,
            plane.AxisV.X, plane.AxisV.Y, plane.AxisV.Z];

    private static double[] Values(ICurve2d curve) => new[] { -2d, 0d, 3d }.SelectMany(t =>
    {
        var uv = curve.Evaluate(t);
        return new[] { uv.X, uv.Y };
    }).ToArray();

    private static double Value(bool value) => value ? 1 : 0;

    private static BrepRecord Adopt(BrepRecord record) => BrepOperations.TryUsePlanarFaceSupport(record, 0, out var result)
        ? result
        : throw new InvalidOperationException("The planar face should admit an analytic support.");

    private static bool Rejects<TException>(BrepRecord record) where TException : Exception
    {
        try
        {
            _ = BrepOperations.TryUsePlanarFaceSupport(record, 0, out _);
            return false;
        }
        catch (TException)
        {
            return record.Faces[0].Plane is null;
        }
    }

    private static BrepRecord Source()
    {
        Coordinate3[] points = [new(2, 3, 4), new(4, 3, 4), new(4, 5, 4), new(2, 5, 4)];
        var edge = new HomogeneousSplineCurveRecord(1, [new(points[0], 1), new(new(8, 6, 8), 2)], Knots);
        var net = new SplineSurfaceRecord(1, 1, [points[0], points[3], points[1], points[2]], Unit, Unit, []);
        EdgeRecord[] edges =
        [
            new(edge, -2, 3, 0, 1, false, null),
            new(new SplineCurveRecord(1, [points[1], points[2]], Knots, []), -2, 3, 1, 2, false, null),
            new(new SplineCurveRecord(1, [points[3], points[2]], Knots, []), -2, 3, 3, 2, false, null),
            new(new SplineCurveRecord(1, [points[3], points[0]], Knots, []), -2, 3, 3, 0, false, null),
        ];
        var placeholder = new SplineCurve2dRecord(1, [new(0, 0), new(1, 1)], Knots);
        var trims = Enumerable.Range(0, 4).Select(i => new TrimRecord(i, null, i == 2, placeholder)).ToImmutableArray();
        return new(BrepRecord.CurrentVersion, [.. points.Select(p => new VertexRecord(p, null))], [.. edges], [new(trims)],
            [new(net, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("planar_spline_chart", "TEDTOOLKIT_PLANAR_SPLINE_CHART_REFERENCE");
}
