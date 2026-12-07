using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SegmentedSweepBodyToleranceTests
{
    private const double HalfWidth = 1.999999;
    private const double ModelTolerance = 1e-7;
    private static readonly Vector3d Axis = new(0, 0, 1);

    /// <summary>Publishes the requested tolerance on a valid capless solid with narrow corner faces.</summary>
    [Test]
    public async Task Should_keep_the_tighter_tolerance_when_capless_walls_form_a_valid_solid()
    {
        var body = BrepPrimitives.CreateSegmentedSweep(Section(), RoundedRectangle(), capEnds: false,
            modelTolerance: ModelTolerance).Body;
        await CheckSolid(body);

        var record = BrepConverter.ToRecord(body);
        await Assert.That(record.Tolerance).IsEqualTo((double?)ModelTolerance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await CheckSolid(rebuilt);

        var (edgeUses, maximumLiftGap) = MeasureTrimLifts(rebuilt);
        await Assert.That(edgeUses.All(count => count == 2)).IsTrue();
        await Assert.That(maximumLiftGap).IsLessThan(1e-10);
    }

    /// <summary>Uses the valid sewn walls when the portable Follow operation requires the tighter tolerance.</summary>
    [Test]
    public async Task Should_adopt_the_tighter_capless_walls_when_the_portable_curve_route_fails_validation()
    {
        var profile = Array.ConvertAll(Section(), CurveConverter.ToRecord);
        var path = Array.ConvertAll(RoundedRectangle(), ToRange);
        var result = BrepOperations.SweepPlaced(profile, path, modelTolerance: ModelTolerance);

        await Assert.That(result.Route).IsEqualTo(SweepRoute.Segmented);
        await Assert.That(result.Body.Tolerance).IsEqualTo((double?)ModelTolerance);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await CheckSolid(BrepConverter.ToKernel(result.Body, validateTopology: true));
    }

    /// <summary>Keeps the previous snapshot when a real terminal gap prevents the tighter validation.</summary>
    [Test]
    public async Task Should_retain_the_original_body_tolerance_when_the_terminal_gap_is_not_roundoff()
    {
        const double terminalGap = 5e-10;
        var body = BrepPrimitives.CreateSegmentedSweep(Section(), RoundedRectangle(terminalGap), capEnds: false,
            modelTolerance: ModelTolerance).Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((36, 72, 36));
        await Assert.That(body.Tolerance).IsEqualTo(Brep.DefaultTolerance);

        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsFalse();
        await Assert.That(validation.ToleranceGaps!.MaximumVertexEdgeGap).IsEqualTo(terminalGap).Within(1e-13);
    }

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.Tolerance).IsEqualTo(ModelTolerance);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((36, 72, 36));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(2 * HalfWidth * (104 + 4 * Math.PI)).Within(1e-8);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static (int[] EdgeUses, double MaximumGap) MeasureTrimLifts(Brep body)
    {
        var edgeUses = new int[body.Edges.Length];
        var maximum = 0d;
        for (var faceIndex = 0; faceIndex < body.Faces.Length; faceIndex++)
        {
            var faceUse = new BrepFaceUse(new(faceIndex), false);
            var face = body.Faces[faceIndex];
            foreach (var loop in face.Loops)
            for (var trimIndex = 0; trimIndex < body.GetLoop(loop).TrimCount; trimIndex++)
            {
                var trim = body.GetLoopTrim(faceUse, loop, trimIndex);
                if (trim.Edge is not { } edge)
                    continue;
                edgeUses[edge.Index]++;
                var use = new BrepEdgeUse(edge, trim.IsReversed, trim.ParameterCurve);
                foreach (var fraction in new[] { 0d, .23, .68, 1d })
                {
                    var spatial = body.EvaluateEdgeUse(use, fraction);
                    var uv = body.EvaluateParameterTrim(trim, fraction);
                    maximum = Math.Max(maximum, face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(spatial).Length);
                }
            }
        }
        return (edgeUses, maximum);
    }

    private static ICurve3d[] Section()
    {
        Point3d outer = new(0, -10 - HalfWidth, 0);
        Point3d inner = new(0, -10 + HalfWidth, 0);
        Point3d upperInner = inner with { Z = 1 };
        Point3d upperOuter = outer with { Z = 1 };
        return
        [
            new LineSegment3d(outer, inner), new LineSegment3d(inner, upperInner),
            new LineSegment3d(upperInner, upperOuter), new LineSegment3d(upperOuter, outer)
        ];
    }

    private static SweepPathSegment[] RoundedRectangle(double terminalX = 0)
    {
        // Adapts a_closed_sweep_whose_inner_edge_lies_on_the_corner_centres_is_a_solid
        // in solidcore-ops/tests/sweep.rs with a narrow positive inner corner radius.
        return
        [
            Line(new(0, -10, 0), new(18, -10, 0)),
            Arc(new(18, -10, 0), new(18, -8, 0)),
            Line(new(20, -8, 0), new(20, 8, 0)),
            Arc(new(20, 8, 0), new(18, 8, 0)),
            Line(new(18, 10, 0), new(-18, 10, 0)),
            Arc(new(-18, 10, 0), new(-18, 8, 0)),
            Line(new(-20, 8, 0), new(-20, -8, 0)),
            Arc(new(-20, -8, 0), new(-18, -8, 0)),
            Line(new(-18, -10, 0), new(terminalX, -10, 0))
        ];
    }

    private static SweepPathSegment Line(Point3d start, Point3d end) => new(new LineSegment3d(start, end));

    private static SweepPathSegment Arc(Point3d start, Point3d center) =>
        new(new SweepPathRotation(start, center, Axis, Math.PI / 2));

    private static SweepCurveRange ToRange(SweepPathSegment segment)
    {
        if (segment.Line is { } line)
            return new(CurveConverter.ToRecord(line), 0, 1);
        if (segment.Rotation is not { } turn ||
            !Frame3d.TryCreateFromStep(turn.Center, turn.Axis, turn.Start.OffsetFrom(turn.Center), out var frame))
            throw new InvalidOperationException("The path needs an authored circle frame.");
        var circle = new Circle3d(frame, turn.Start.OffsetFrom(turn.Center).Length);
        return new(CurveConverter.ToRecord(circle), 0, turn.AngleRadians);
    }
}
