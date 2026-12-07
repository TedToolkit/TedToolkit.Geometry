using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class FreeformOffsetChainTests
{
    [Test]
    [Arguments("spline-line-inset", -1d, true, true)]
    [Arguments("reversed-line-arc-conic", .75, false, false)]
    [Arguments("periodic-oval", -3d, true, false)]
    [Arguments("mixed-corners-and-stationary-tail", 1.26, true, true)]
    [Arguments("open-hairpin", .6, false, true)]
    [Arguments("closed-notch", 1.26, true, true)]
    public async Task Should_build_the_same_offset_geometry_as_solidcraft(string name, double distance, bool closed, bool trimmed)
    {
        var native = NativeCase.Read(name);
        var geometry = Build(name, distance);
        await Match(geometry, geometry.SolveAttachments(), native.Stages[0]);
        await Assert.That(geometry.IsClosed).IsEqualTo(closed);
        await Assert.That(geometry.IsTrimmed).IsEqualTo(trimmed);
        if (closed)
        {
            var ends = geometry.Outputs.SelectMany(curve => new[] { curve.Start, curve.End });
            await Assert.That(ends.GroupBy(index => index).All(node => node.Count() == 2)).IsTrue();
        }
    }

    [Test]
    [Arguments("rounded-spline-line-refresh", 1d)]
    [Arguments("spline-line-inset", -1d)]
    public async Task Should_keep_curve_and_endpoint_addresses_with_their_attachments_when_the_distance_changes(string name, double distance)
    {
        var native = NativeCase.Read(name);
        var source = ArchAndLine(out var chain);
        var old = Build(chain, source, distance);
        var attached = old.Outputs[0].Start;
        var authored = new SketchSolveRequest2d
        {
            PointConstraints = [new(PointConstraintKind.Coincident, 4, attached)],
        };
        if (!chain.TryRefresh(source, 2 * distance, old, authored, out var updated, out var solved))
            throw new InvalidOperationException("The offset chain with an attachment was refused.");
        var kept = updated.Outputs.SequenceEqual(old.Outputs);
        var witness = solved.Points[4].Position;
        var conflict = new SketchSolveRequest2d
        {
            PointConstraints = [new(PointConstraintKind.Coincident, 0, attached)],
        };
        var rejected = !chain.TryRefresh(source, 2 * distance, old, conflict, out var conflicted, out var failed);
        var topologyChanged = !chain.TryRefresh(source, -distance, old, authored, out var reshaped, out _);

        await Match(old, old.SolveAttachments(), native.Stages[0]);
        await Match(updated, solved, native.Stages[1]);
        await Assert.That(kept).IsTrue();
        await Assert.That(witness).IsEqualTo(updated.Points[attached].Position);
        await Assert.That(rejected && conflicted is null && failed is null).IsTrue();
        await Assert.That(topologyChanged && reshaped is null).IsTrue();
        await Assert.That(old.Distance).IsEqualTo(distance);
    }

    [Test]
    public async Task Should_refuse_a_gap_without_creating_partial_geometry()
    {
        var native = NativeCase.Read("refuses-gap");
        var chain = new SketchFreeformOffsetChain2d([new(new(SketchCurveKind2d.Segment, 0)), new(new(SketchCurveKind2d.Segment, 1))]);
        var request = new SketchSolveRequest2d([new(new(0, 0)), new(new(8, 0)), new(new(9, 0)), new(new(15, 1))])
        {
            Segments = [new(0, 1), new(2, 3)],
        };
        var success = chain.TryBuild(request, .5, out var result);
        var unchanged = request.Points[2].Position == new Point2d(9, 0);

        await Assert.That(success).IsEqualTo(native.Accepted);
        await Assert.That(result is null && unchanged).IsTrue();
    }

    private static SketchFreeformOffsetChainGeometry2d Build(string name, double distance)
    {
        SketchSolveRequest2d request;
        SketchFreeformOffsetChain2d chain;
        switch (name)
        {
            case "spline-line-inset":
                request = ArchAndLine(out chain);
                break;
            case "reversed-line-arc-conic":
                request = Reversed(out chain);
                break;
            case "periodic-oval":
                request = ClosedCubics(out chain,
                    [(30, 0), (30, 8), (14, 16), (0, 16)],
                    [(0, 16), (-12, 16), (-30, 10), (-30, 0)],
                    [(-30, 0), (-30, -9), (-14, -16), (0, -16)],
                    [(0, -16), (16, -16), (30, -12), (30, 0)]);
                break;
            case "mixed-corners-and-stationary-tail":
                request = ClosedCubics(out chain,
                    [(0, 0), (10, -5), (20, -5), (30, 0)],
                    [(30, 0), (35, 10), (35, 20), (30, 30)],
                    [(30, 30), (25.0002, 40), (10, 40), (5, 35)],
                    [(5, 35), (4, 31), (8, 20), (8, 20)],
                    [(8, 20), (0, 15), (-5, 5), (0, 0)]);
                break;
            case "closed-notch":
                chain = new([new(new(SketchCurveKind2d.FitSpline, 0))]);
                request = new(new SketchPoint2d[] { new(new(0, 0)), new(new(-1.6, 12.8)), new(new(-7.4, 23.4)),
                    new(new(-4.8, 26.6)), new(new(-8.6, 39)), new(new(2.8, 41.6)), new(new(4.2, 36)), new(new(11.8, 43.2)),
                    new(new(17.2, 43.2)), new(new(37.2, 24.6)), new(new(38.6, 23)), new(new(35.8, 16.4)),
                    new(new(35.8, 0)), new(new(24.2, 0)), new(new(9.6, 0)), new(new(0, 0)) })
                {
                    FitSplines = new SketchFitSpline2d[] { new([.. Enumerable.Range(0, 16)], IsPeriodic: true) },
                };
                break;
            default:
                chain = new([new(new(SketchCurveKind2d.FitSpline, 0))]);
                request = new(new SketchPoint2d[] { new(new(-25, -26)), new(new(2.6, 3)), new(new(10.9, 10.7)), new(new(-13.9, -3.8)) })
                {
                    FitSplines = new SketchFitSpline2d[] { new([0, 1, 2, 3]) },
                };
                break;
        }
        return Build(chain, request, distance);
    }

    private static SketchFreeformOffsetChainGeometry2d Build(SketchFreeformOffsetChain2d chain, SketchSolveRequest2d request, double distance) =>
        chain.TryBuild(request, distance, out var geometry) ? geometry :
            throw new InvalidOperationException("The directed chain could not be certified.");

    private static SketchSolveRequest2d ArchAndLine(out SketchFreeformOffsetChain2d chain)
    {
        chain = new([new(new(SketchCurveKind2d.FitSpline, 0)), new(new(SketchCurveKind2d.Segment, 0))]);
        return new(new SketchPoint2d[] { new(new(-20, 0)), new(new(-10, 15)), new(new(10, 15)), new(new(20, 0)), new(new(-30, -7)) })
        {
            Segments = new SketchSegment2d[] { new(3, 0) },
            FitSplines = new SketchFitSpline2d[] { new([0, 1, 2, 3]) },
        };
    }

    private static SketchSolveRequest2d Reversed(out SketchFreeformOffsetChain2d chain)
    {
        chain = new([new(new(SketchCurveKind2d.Conic, 0), false), new(new(SketchCurveKind2d.Arc, 0), false),
            new(new(SketchCurveKind2d.Segment, 0), false)]);
        return new(new SketchPoint2d[] { new(new(-8, 0)), new(new(0, 0)), new(new(0, 4)), new(new(4, 4)),
            new(new(4, 8)), new(new(8, 8)) })
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            Arcs = new SketchArc2d[] { new(2, 1, 3) },
            Conics = new SketchConic2d[] { new(3, 4, 5, .5) },
        };
    }

    private static SketchSolveRequest2d ClosedCubics(out SketchFreeformOffsetChain2d chain, params (double X, double Y)[][] controls)
    {
        var points = new List<SketchPoint2d> { new(new(controls[0][0].X, controls[0][0].Y)) };
        var curves = new List<SketchControlSpline2d>();
        var order = new List<SketchOffsetSource2d>();
        var anchor = 0;
        foreach (var cubic in controls)
        {
            var first = points.Count;
            points.Add(new(new(cubic[1].X, cubic[1].Y)));
            points.Add(new(new(cubic[2].X, cubic[2].Y)));
            var end = 0;
            if (curves.Count + 1 < controls.Length)
            {
                end = points.Count;
                points.Add(new(new(cubic[3].X, cubic[3].Y)));
            }
            order.Add(new(new(SketchCurveKind2d.ControlSpline, curves.Count)));
            curves.Add(new([anchor, first, first + 1, end], 3));
            anchor = end;
        }
        chain = new(order.ToArray());
        return new(points.ToArray()) { ControlSplines = curves.ToArray() };
    }

    private static async Task Match(SketchFreeformOffsetChainGeometry2d geometry, SketchSolveResult2d solve, NativeStage native)
    {
        await Assert.That(solve.Succeeded).IsTrue();
        var outputs = geometry.Outputs;
        var kinds = outputs.Select(output => output.Curve.Kind == SketchCurveKind2d.Arc ? "arc" : "spline").ToArray();
        var periodic = false;
        var witnessError = 0d;
        var curves = outputs.Select(output => Geometry(output.Curve)).ToArray();
        foreach (var sample in native.Witnesses)
        {
            var point = new Point3d(sample[0], sample[1], 0);
            var nearest = curves.Min(curve => curve.DropPoint(point).Solution is { } foot ?
                double.Hypot(foot.Point.X - point.X, foot.Point.Y - point.Y) : double.PositiveInfinity);
            witnessError = Math.Max(nearest, witnessError);
        }
        await Assert.That(kinds.SequenceEqual(native.Kinds)).IsTrue();
        await Assert.That(periodic).IsEqualTo(native.Periodic);
        await Assert.That(witnessError).IsLessThan(.004);

        BSplineCurve Geometry(SketchCurveRef2d address)
        {
            if (address.Kind == SketchCurveKind2d.FitSpline)
            {
                periodic |= solve.FitSplines[address.Index].IsPeriodic;
                return solve.GetFitSpline(address.Index);
            }
            var arc = solve.Arcs[address.Index];
            var center = solve.Points[arc.Center].Position;
            var start = solve.Points[arc.Start].Position;
            var angle = Math.Atan2(start.Y - center.Y, start.X - center.X);
            var (radius, _, sweep, _) = solve.GetArcDimensions(address.Index);
            var circle = new Circle3d(Frame3d.Identity.Translate(new(center.X, center.Y, 0)), radius);
            return new CircularArc3d(circle, angle, angle + Math.Abs(sweep)).ToBSplineCurve();
        }
    }

    private sealed record NativeStage(string[] Kinds, bool Periodic, double[][] Witnesses);

    private sealed record NativeCase(string Name, bool Accepted, NativeStage[] Stages)
    {
        public static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "freeform_chain_offsets.solidcraft.json");
            using var document = JsonDocument.Parse(File.ReadAllText(path));
            var root = document.RootElement;
            if (root.GetProperty("commit").GetString() != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The offset reference must match the SolidCraft pin.");
            return root.GetProperty("cases").Deserialize<NativeCase[]>(JsonSerializerOptions.Web)!.Single(test => test.Name == name);
        }
    }
}
