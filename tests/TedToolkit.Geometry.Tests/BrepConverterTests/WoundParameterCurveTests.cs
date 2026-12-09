using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class WoundParameterCurveTests
{
    private const double Radius = 4.2;
    private const double Pitch = 1.25;
    private const double Tolerance = .02;
    private static readonly ParameterInterval Unit = new(0, 1);

    [Test]
    public async Task Should_follow_the_same_turns_as_solidcore_on_full_and_cut_rational_helices()
    {
        var rust = await SolidCoreReference.ReadObservations("wound_trims", "TEDTOOLKIT_WOUND_TRIMS_SOLIDCORE_REFERENCE");
        foreach (var (name, count) in new[] { ("short-strip", 12), ("long-strip", 66), ("clipped-strip-a", 66), ("clipped-strip-b", 66) })
        {
            var expected = rust[name];
            var range = new ParameterInterval(expected[0], expected[1]);
            var frame = count == 12 ? Frame3d.Identity : Oblique();
            var helix = Helix(frame, 0, count);
            var (form, startAngle, _) = Form(frame, helix, range, count);
            var trace = Trace(form.Label, helix, range, name);
            var curve = UvCurveConverter.ToKernel(UvCurveConverter.ToRecord(trace));
            await Assert.That(curve.DomainStart).IsEqualTo(range.Min);
            await Assert.That(curve.DomainEnd).IsEqualTo(range.Max);

            var offset = curve.Evaluate(range.Min).X;
            for (var i = 0; i <= 32; i++)
            {
                var t = range.Evaluate(i / 32d);
                var uv = curve.Evaluate(t);
                await Assert.That(Math.Abs(uv.X - offset - expected[2 + 2 * i])).IsLessThan(.001).Because(name);
                await Assert.That(Math.Abs(uv.Y - expected[3 + 2 * i])).IsLessThan(Tolerance / 10).Because(name);
            }
            await AssertLift(form, helix, range, curve, startAngle);
        }
    }

    [Test]
    public async Task Should_fit_on_an_oblique_axis_and_keep_the_whole_strip_on_one_open_form()
    {
        const int count = 66;
        var frame = Oblique();
        var lower = Helix(frame, 0, count);
        var upper = Helix(frame, .3, count);
        ParameterInterval[] ranges = [new(.0176, .7958), new(.0855, .877), Unit];
        foreach (var range in ranges)
        {
            var (form, startAngle, endAngle) = Form(frame, lower, range, count);
            var trace = Trace(form.Label, lower, range, "oblique cut");
            var start = trace.Evaluate(range.Min);
            var end = trace.Evaluate(range.Max, SplineKnotSide.Left);
            await Assert.That(Math.Abs(end.X - start.X - ConicSplineForm.ParameterAtAngle(endAngle) +
                ConicSplineForm.ParameterAtAngle(startAngle))).IsLessThan(1e-9);
            await AssertLift(form, lower, range, trace, startAngle);
        }
        var (full, _, _) = Form(frame, lower, Unit, count);
        var right = new LineSegment3d(lower.Evaluate(1), upper.Evaluate(1));
        var left = new LineSegment3d(lower.Evaluate(0), upper.Evaluate(0));
        SurfaceParameterEdgeUse[] strip = [Use(lower, Unit), Use(right, Unit), Use(upper, Unit, true), Use(left, Unit, true)];
        if (!SurfaceParameterCurves.TryRecoverWoundLoops(full, [strip], out var curves, Tolerance))
            throw new InvalidOperationException("The 11-turn helical strip should be recovered.");
        for (var i = 0; i < strip.Length; i++)
        {
            var current = curves[0][i];
            var next = curves[0][(i + 1) % strip.Length];
            var end = current.Evaluate(strip[i].Edge.IsReversed ? current.DomainStart : current.DomainEnd);
            var start = next.Evaluate(strip[(i + 1) % strip.Length].Edge.IsReversed ? next.DomainEnd : next.DomainStart);
            await Assert.That(double.Hypot(end.X - start.X, end.Y - start.Y)).IsLessThan(1e-10);
        }
        await Assert.That(curves[0][0].Evaluate(1).X - curves[0][0].Evaluate(0).X).IsEqualTo(44d).Within(1e-10);
    }

    [Test]
    public async Task Should_put_the_hole_on_its_unique_turn_and_refuse_an_ambiguous_or_open_loop()
    {
        var form = SurfaceSplineForm.CreateWound(new CylinderFaceLabel(default, 3), new(0, 0, 2 * Math.Tau, 3));
        var strip = Polygon([new(0, 0), new(8, 2), new(8, 3), new(0, 1)]);
        foreach (var (height, expected) in new[] { (.4, .5), (1.4, 4.5) })
        {
            var hole = Polygon([new(.5, height), new(.75, height), new(.75, height + .2), new(.5, height + .2)]);
            if (!SurfaceParameterCurves.TryRecoverWoundLoops(form, [hole, strip], out var loops))
                throw new InvalidOperationException("The hole should have exactly one placement even when listed before the outer loop.");
            await Assert.That(loops[0][0].Evaluate(0)).IsEqualTo(new Point2d(expected, height));
            await Assert.That(loops[1][0].Evaluate(0)).IsEqualTo(default(Point2d));
        }
        var wide = Polygon([new(0, 0), new(8, 0), new(8, 3), new(0, 3)]);
        var ambiguous = Polygon([new(.5, 1.4), new(.75, 1.4), new(.75, 1.6), new(.5, 1.6)]);
        await Assert.That(SurfaceParameterCurves.TryRecoverWoundLoops(form, [wide, ambiguous], out var rejected)).IsFalse();
        await Assert.That(rejected).IsNull();
        await Assert.That(SurfaceParameterCurves.TryRecoverWoundLoops(form, [[strip[0]]], out _)).IsFalse();
    }

    [Test]
    public async Task Should_lift_a_conical_trace_and_refuse_a_curve_that_meets_the_axis()
    {
        const double halfAngle = .2;
        var frame = Oblique();
        var cone = new ConeFaceLabel(frame, 3, halfAngle);
        var height = 2d;
        var ring = new Circle3d(frame.Translate(Scale(frame.ZAxis, height)), 3 + height * Math.Tan(halfAngle));
        var range = new ParameterInterval(.2, 1.8 * Math.Tau);
        var mapped = Trace(cone, ring, range, "conical circle");
        var form = SurfaceSplineForm.CreateWound(cone, new(range.Min, 1, range.Max, 3), Tolerance);
        await AssertLift(form, ring, range, mapped, range.Min);
        var onAxis = new LineSegment3d(frame.Origin, frame.ToWorld(new Point3d(0, 0, 2)));
        await Assert.That(SurfaceParameterCurves.TryTraceWoundEdge(cone, new(onAxis, Unit), out var rejected, Tolerance)).IsFalse();
        await Assert.That(rejected).IsNull();
    }

    [Test]
    public async Task Should_keep_the_two_one_sided_slopes_at_a_spatial_spline_corner()
    {
        var label = new CylinderFaceLabel(default, 3);
        var edge = new BSplineCurve(1, [new(3, 0, 0), new(2, 2, 1), new(1, 3, 3)], [0, 0, .5, 1, 1]);
        var trace = Trace(label, edge, Unit, "piecewise-linear edge");
        var left = trace.EvaluateWithDerivative(.5, SplineKnotSide.Left);
        var right = trace.EvaluateWithDerivative(.5, SplineKnotSide.Right);
        await GeometryAssert.Close(left.Point.X, right.Point.X, "UV position at corner");
        await GeometryAssert.Close(left.Point.Y, right.Point.Y, "height at corner");
        await GeometryAssert.Close(left.Derivative.Y, 2, "left height derivative");
        await GeometryAssert.Close(right.Derivative.Y, 4, "right height derivative");
    }

    [Test]
    public async Task Should_round_trip_and_mesh_a_wound_strip_from_spatial_edges()
    {
        var low = Helix(default, 0, 12);
        var high = Helix(default, .3, 12);
        var form = SurfaceSplineForm.CreateWound(new CylinderFaceLabel(default, Radius), new(0, 0, 2 * Math.Tau, 2.8), Tolerance);
        Point3d[] corners = [low.Evaluate(0), low.Evaluate(1), high.Evaluate(1), high.Evaluate(0)];
        EdgeRecord[] edges =
        [
            new(Write(low), 0, 1, 0, 1, false, null),
            new(new SegmentRecord(At(corners[1]), At(corners[2])), 0, 1, 1, 2, false, null),
            new(Write(high), 0, 1, 3, 2, false, null),
            new(new SegmentRecord(At(corners[0]), At(corners[3])), 0, 1, 0, 3, false, null),
        ];
        ParameterLoopUse[] uses = [new(0), new(1), new(2, true), new(3, true)];
        if (!BrepConverter.TryRecoverWoundParameterLoops(form, edges, [uses], out var loops, Tolerance))
            throw new InvalidOperationException("Cannot assemble the two-turn strip.");
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. corners.Select(p => new VertexRecord(At(p), null))],
            [.. edges], [.. loops], [BrepConverter.CreateAnalyticFace(form, [0])],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(Radius * 2 * Math.Tau * .3).Within(.003);

        var mesh = BrepTessellator.TessellateAll(record, 128);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(100);
        foreach (var vertex in mesh.Vertices)
            await GeometryAssert.Close(double.Hypot(vertex.X, vertex.Y), Radius, "mesh vertex lies on the cylinder");

        static Coordinate3 At(Point3d point) => new(point.X, point.Y, point.Z);
        static HomogeneousSplineCurveRecord Write(HomogeneousBSplineCurve curve) => new(curve.Degree,
            [.. curve.ControlPoints.ToArray().Select(p => new HomogeneousCoordinate3(new(p.Numerator.X, p.Numerator.Y, p.Numerator.Z), p.Weight))],
            [.. curve.Knots]);
    }

    [Test]
    public async Task Should_partition_long_boundaries_before_tracing_and_share_all_split_vertices_after_exchange()
    {
        const double tight = 2e-5;
        var frame = Oblique();
        var (record, form, boundaries) = MakeLongStrips(frame);
        var single = new IReadOnlyList<ParameterLoopUse>[] { boundaries[0] };
        if (!BrepConverter.TryRecoverWoundParameterLoops(form, record.Vertices, record.Edges, single,
                out var prepared, tight))
            throw new InvalidOperationException("The long boundary should be subdivided before tracing.");
        await Assert.That(prepared.EdgePieces[0].Length).IsGreaterThan(1);
        await Assert.That(prepared.EdgePieces[1].Length).IsGreaterThan(1);
        await Assert.That(prepared.Loops[0].Trims.Length).IsGreaterThan(4);
        var standalone = (record with
        {
            Vertices = prepared.Vertices,
            Edges = prepared.Edges,
            Loops = prepared.Loops,
            Faces = [record.Faces[0]],
            Shells = [new([new(0, false)], [])],
        }).CreateCanonicalPart().Record;
        await Assert.That(standalone.Faces.Length).IsEqualTo(1);
        await Assert.That(standalone.Edges.Length).IsLessThan(prepared.Edges.Length);

        var authored = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(record, validateTopology: true));
        var split = BrepConverter.SplitLongWoundEdges(authored, tight);
        split.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(split.Edges.Length).IsGreaterThan(authored.Edges.Length);
        await Assert.That(split.Vertices.Length - authored.Vertices.Length).IsEqualTo(split.Edges.Length - authored.Edges.Length);
        var shared = Enumerable.Range(0, split.Edges.Length).Where(i => split.Edges[i].Uses is { Length: 2 })
            .OrderBy(i => split.Edges[i].Start).ToArray();
        await Assert.That(shared.Length).IsGreaterThan(1);
        await Assert.That(shared[0]).IsEqualTo(1);
        await Assert.That(split.Edges[shared[0]].Start).IsEqualTo(0d);
        await Assert.That(split.Edges[shared[^1]].End).IsEqualTo(1d);
        for (var i = 0; i < shared.Length; i++)
        {
            var edge = split.Edges[shared[i]];
            var uses = edge.Uses!.Value;
            await Assert.That(uses[0].Face).IsEqualTo(0);
            await Assert.That(uses[0].IsUpper).IsTrue();
            await Assert.That(uses[1].Face).IsEqualTo(1);
            await Assert.That(uses[1].IsUpper).IsFalse();
            foreach (var use in uses)
            {
                var trim = split.Loops[split.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
                await Assert.That(trim.Edge).IsEqualTo(shared[i]);
                await Assert.That(trim.ParameterInterval).IsEqualTo(new TrimIntervalRecord(edge.Start, edge.End));
            }
            if (i > 0)
            {
                var earlier = split.Edges[shared[i - 1]];
                await Assert.That(earlier.EndVertex).IsEqualTo(edge.StartVertex);
                await Assert.That(earlier.End).IsEqualTo(edge.Start);
            }
        }
        var json = JsonSerializer.Serialize(split);
        var decoded = JsonSerializer.Deserialize<BrepRecord>(json)!;
        var body = BrepConverter.ToKernel(decoded, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(json);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(Radius * 11 * Math.Tau * .6).Within(.02);
        await Assert.That(ReferenceEquals(BrepConverter.SplitLongWoundEdges(split, tight), split)).IsTrue();

        var rust = (await SolidCoreReference.ReadObservations("wound_trims", "TEDTOOLKIT_WOUND_TRIMS_SOLIDCORE_REFERENCE"))["shared-split"];
        await Assert.That((int)rust[0]).IsEqualTo(decoded.Faces.Length);
        await Assert.That((int)rust[1] - 6).IsEqualTo((int)rust[2] - 7);
        await Assert.That(rust[3]).IsGreaterThan(1);
        await Assert.That(rust.Length).IsEqualTo(4 + 14 * (int)rust[3]);
        for (var i = 4; i < rust.Length; i += 14)
        {
            if (i > 4)
            {
                await Assert.That(rust[i]).IsEqualTo(rust[i - 13]);
                await Assert.That(rust[i + 2]).IsEqualTo(rust[i - 11]);
            }
            await Assert.That(rust[i + 10]).IsEqualTo(0d);
            await Assert.That(rust[i + 11]).IsEqualTo(0d);
            await Assert.That(rust[i + 12]).IsEqualTo(1d);
            await Assert.That(rust[i + 13]).IsEqualTo(1d);
            await GeometryAssert.Close(Distance(AtParameter(rust[i]).Position, new(rust[i + 4], rust[i + 5], rust[i + 6])), 0, "Rust split start");
            await GeometryAssert.Close(Distance(AtParameter(rust[i + 1]).Position, new(rust[i + 7], rust[i + 8], rust[i + 9])), 0, "Rust split end");
        }
        var mesh = BrepTessellator.TessellateAll(decoded, 128);
        for (var face = 0; face < 2; face++)
        {
            var indices = mesh.Triangles.Where(t => t.Face == face).SelectMany(t => new[] { t.A, t.B, t.C }).ToHashSet();
            foreach (var index in shared)
                await Assert.That(mesh.EdgeVertices[index].All(indices.Contains)).IsTrue();
        }

        CurveDerivatives3d AtParameter(double t)
        {
            var index = shared.First(i => split.Edges[i].Start <= t && split.Edges[i].End >= t);
            return body.GetEdge(new(index)).Curve.EvaluateJet(t, t == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
        }
    }

    [Test]
    public async Task Should_cut_a_legacy_trim_in_its_authored_parameter_units()
    {
        var (record, _, _) = MakeLongStrips(Oblique());
        var loop = record.Loops[0];
        var trim = loop.Trims[2];
        var uv = (SplineCurve2dRecord)trim.ParameterCurve;
        var legacy = new SplineCurveRecord(uv.Degree, [.. uv.Controls.Select(p => new Coordinate3(p.X, p.Y, 0))],
            [.. uv.Knots.Select(t => 10 + 15 * t)], []);
        var legacyBody = record with { Loops = record.Loops.SetItem(0, loop with
        {
            Trims = loop.Trims.SetItem(2, trim with { ParameterCurve = legacy }),
        }) };
        var subdivided = BrepConverter.SplitLongWoundEdges(legacyBody, 2e-5);
        var authored = BrepConverter.ToKernel(legacyBody, validateTopology: true);
        var decoded = BrepConverter.ToKernel(subdivided, validateTopology: true);
        var trims = subdivided.Loops[0].Trims;
        var matched = 0;
        for (var i = 0; i < trims.Length; i++)
        {
            if (!ReferenceEquals(trims[i].ParameterCurve, legacy) || trims[i].Edge is not { } index)
                continue;
            matched++;
            var range = subdivided.Edges[index];
            await Assert.That(trims[i].ParameterInterval).IsEqualTo(new TrimIntervalRecord(10 + 15 * range.Start, 10 + 15 * range.End));
            var read = decoded.GetLoopTrim(new(new(0), false), new(0), i);
            var original = authored.GetLoopTrim(new(new(0), false), new(0), 2);
            var start = decoded.EvaluateParameterTrim(read, 0);
            var expected = authored.EvaluateParameterTrim(original, 1 - range.End);
            await GeometryAssert.Close(double.Hypot(start.X - expected.X, start.Y - expected.Y), 0, "legacy reversed trim start");
        }
        await Assert.That(matched).IsGreaterThan(1);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(decoded))).IsEqualTo(JsonSerializer.Serialize(subdivided));
    }

    private static (BrepRecord Record, SurfaceSplineForm Form, ParameterLoopUse[][] Boundaries) MakeLongStrips(Frame3d frame)
    {
        HomogeneousBSplineCurve[] helices = [Helix(frame, 0, 66), Helix(frame, .3, 66), Helix(frame, .6, 66)];
        var form = SurfaceSplineForm.CreateWound(new CylinderFaceLabel(frame, Radius), new(0, -.1, 11 * Math.Tau, 14.5), Tolerance);
        var vertices = ImmutableArray.CreateBuilder<VertexRecord>(6);
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>(7);
        for (var i = 0; i < helices.Length; i++)
        {
            var curve = helices[i];
            vertices.Add(new(At(curve.Evaluate(0)), null));
            vertices.Add(new(At(curve.Evaluate(1)), null));
            var support = new HomogeneousSplineCurveRecord(curve.Degree,
                [.. curve.ControlPoints.ToArray().Select(p => new HomogeneousCoordinate3(new(p.Numerator.X, p.Numerator.Y, p.Numerator.Z), p.Weight))],
                [.. curve.Knots]);
            edges.Add(new(support, 0, 1, 2 * i, 2 * i + 1, false, null));
        }
        for (var i = 0; i < 4; i++)
            edges.Add(new(new SegmentRecord(vertices[i].Point, vertices[i + 2].Point), 0, 1, i, i + 2, false, null));
        var table = edges.MoveToImmutable();
        ParameterLoopUse[][] bounds = [[new(0), new(4), new(1, true), new(3, true)], [new(1), new(6), new(2, true), new(5, true)]];
        var loops = ImmutableArray.CreateBuilder<LoopRecord>(2);
        foreach (var uses in bounds)
        {
            if (!BrepConverter.TryRecoverWoundParameterLoops(form, table, [uses], out var recovered, Tolerance))
                throw new InvalidOperationException("The initial wound strip should be recoverable.");
            loops.Add(recovered[0]);
        }
        var result = new BrepRecord(BrepRecord.CurrentVersion, vertices.MoveToImmutable(), table, loops.MoveToImmutable(),
            [BrepConverter.CreateAnalyticFace(form, [0]), BrepConverter.CreateAnalyticFace(form, [1])],
            [new([new(0, false), new(1, false)], [])], [new(true, false, [new(0, false)])]);
        return (result, form, bounds);

        static Coordinate3 At(Point3d point) => new(point.X, point.Y, point.Z);
    }

    private static async Task AssertLift(SurfaceSplineForm form, ICurve3d spatial, ParameterInterval range, ICurve2d curve, double startAngle)
    {
        var offset = ConicSplineForm.ParameterAtAngle(startAngle) - curve.Evaluate(range.Min).X;
        var domain = form.Spline.DomainU;
        for (var i = 0; i <= 512; i++)
        {
            var t = range.Evaluate(i / 512d);
            var uv = curve.Evaluate(t);
            var lift = form.Spline.Evaluate(Math.Clamp(uv.X + offset, domain.Start, domain.End), uv.Y);
            await Assert.That(Distance(spatial.Evaluate(t), lift)).IsLessThan(Tolerance / 10);
        }
    }

    private static (SurfaceSplineForm Form, double Start, double End) Form(Frame3d frame, ICurve3d curve, ParameterInterval range, int count)
    {
        double Angle(double t)
        {
            var p = frame.ToLocal(curve.Evaluate(t));
            var wrapped = Math.Atan2(p.Y, p.X);
            return wrapped + Math.Tau * Math.Round((count * t * (Math.Tau / 6) - wrapped) / Math.Tau);
        }
        var start = Angle(range.Min);
        var end = Angle(range.Max);
        var form = SurfaceSplineForm.CreateWound(new CylinderFaceLabel(frame, Radius), new(start, -1, end, 20), Tolerance);
        return (form, start, end);
    }

    private static BSplineCurve2d Trace(IBrepFaceLabel label, ICurve3d curve, ParameterInterval range, string name) =>
        SurfaceParameterCurves.TryTraceWoundEdge(label, new(curve, range), out var trace, Tolerance)
            ? trace : throw new InvalidOperationException($"Cannot trace {name}.");

    private static HomogeneousBSplineCurve Helix(Frame3d frame, double height, int count)
    {
        var step = Math.Tau / 6;
        var w = Math.Cos(step / 2);
        var controls = new List<HomogeneousPoint3d> { Control(0, Radius, 1) };
        var knots = new List<double> { 0, 0, 0 };
        for (var i = 0; i < count; i++)
        {
            controls.Add(Control(step * (i + .5), Radius / w, w));
            controls.Add(Control(step * (i + 1), Radius, 1));
            knots.Add((i + 1d) / count);
            knots.Add((i + 1d) / count);
        }
        knots.Add(1);
        return new(2, controls.ToArray(), knots.ToArray());

        HomogeneousPoint3d Control(double a, double r, double weight) =>
            HomogeneousPoint3d.FromCartesian(frame.ToWorld(new Point3d(r * Math.Cos(a), r * Math.Sin(a), height + Pitch * a / Math.Tau)), weight);
    }

    private static SurfaceParameterEdgeUse[] Polygon(Point2d[] corners)
    {
        var placeholder = new LineSegment3d(default, new(0, 0, 1));
        return [.. corners.Select((p, i) => new SurfaceParameterEdgeUse(new(placeholder, Unit),
            new BSplineCurve2d(1, [p, corners[(i + 1) % corners.Length]], [0, 0, 1, 1])))];
    }

    private static SurfaceParameterEdgeUse Use(ICurve3d curve, ParameterInterval range, bool reversed = false) => new(new(curve, range, reversed));

    private static Frame3d Oblique() => Frame3d.TryCreate(new(141.1, 21.6, 20.6),
        new(-0.8782368178554358, -0.37189181212119427, 0.3006602265687502),
        new(0.2849778621323743, 0.0978993153874308, 0.9535215478116548), out var frame)
        ? frame : throw new InvalidOperationException("The reference axes define an orthogonal frame.");
    private static Vector3d Scale(Vector3d a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
