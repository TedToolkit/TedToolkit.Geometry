using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ClosedSegmentedSweepSewingTests
{
    private static readonly Vector3d Axis = new(0, 0, 1);

    [Test]
    public async Task A_section_reaching_the_four_corner_axes_sews_as_a_valid_capless_solid()
    {
        // Source: a_closed_sweep_whose_inner_edge_lies_on_the_corner_centres_is_a_solid.
        var sweep = BrepPrimitives.CreateSegmentedSweep(Section(0).Cast<ICurve3d>().ToArray(), RoundedRectangle(), capEnds: false);
        var body = sweep.Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((32, 60, 28));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(4 * (104 + 4 * Math.PI)).Within(1e-8);
        await Assert.That(sweep.Placements.End.Origin.OffsetFrom(default).Length).IsLessThan(1e-12);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var vertices = body.Vertices.ToArray();
        await Assert.That(vertices.Any(vertex => vertex.Tolerance > 0)).IsTrue();
        await Assert.That(vertices.Max(vertex => vertex.Tolerance)).IsLessThan(2e-13);
        await Assert.That(MaximumCornerVertexError(vertices)).IsLessThan(2e-13);

        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var decoded = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(decoded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var (counts, maximumLiftGap) = MeasureTrimLifts(decoded);
        await Assert.That(counts.All(count => count == 2)).IsTrue();
        await Assert.That(maximumLiftGap).IsLessThan(2e-13);
    }

    [Test]
    public async Task An_independent_quarter_at_the_axis_retains_valid_open_wall_geometry()
    {
        var body = BrepPrimitives.CreateRotationalSweep(Section(18).Select(line => line.ToBSplineCurve()).ToArray(),
            new(18, -8, 0), Axis, 90, capEnds: false);
        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 8, 6));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var (_, maximumLiftGap) = MeasureTrimLifts(body);
        await Assert.That(maximumLiftGap).IsLessThan(2e-13);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1e6)]
    public async Task A_larger_sewn_seam_keeps_the_original_vertex_zones(double height)
    {
        const double seamGap = 5e-10;
        var body = BrepPrimitives.CreateSegmentedSweep(Section(0, height).Cast<ICurve3d>().ToArray(),
            RoundedRectangle(seamGap, height), capEnds: false).Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((32, 60, 28));
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsFalse();

        var gaps = validation.ToleranceGaps!.Issues.ToArray();
        var seam = gaps.MaxBy(gap => gap.Distance);
        await Assert.That(seam.Kind is BrepToleranceGapKind.StartVertexEdge or BrepToleranceGapKind.EndVertexEdge).IsTrue();
        await Assert.That(seam.Distance).IsEqualTo(seamGap).Within(1e-13);
        await Assert.That(seam.Limit).IsEqualTo(seamGap / 2).Within(1e-13);
        // A separate roundoff finding proves that no partial correction was published.
        await Assert.That(gaps.Any(gap => gap.Distance is > 0 and < 1e-13)).IsTrue();
    }

    private static double MaximumCornerVertexError(BrepVertex[] vertices)
    {
        (double X, double Y)[] positions =
        [
            (0, -12), (0, -8), (18, -12), (18, -8), (22, -8), (22, 8), (18, 8),
            (18, 12), (-18, 12), (-18, 8), (-22, 8), (-22, -8), (-18, -8), (-18, -12)
        ];

        var maximum = 0d;
        foreach (var (x, y) in positions)
        for (var z = 0; z <= 1; z++)
        {
            var expected = new Point3d(x, y, z);
            maximum = Math.Max(maximum, vertices.Min(vertex => vertex.Point.OffsetFrom(expected).Length));
        }
        return maximum;
    }

    private static (int[] Counts, double MaximumGap) MeasureTrimLifts(Brep body)
    {
        var counts = new int[body.Edges.Length];
        var maximum = 0d;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var faceUse = new BrepFaceUse(new(i), false);
            var face = body.Faces[i];
            foreach (var loop in face.Loops)
            for (var j = 0; j < body.GetLoop(loop).TrimCount; j++)
            {
                var trim = body.GetLoopTrim(faceUse, loop, j);
                if (trim.Edge is not { } edge)
                    continue;
                counts[edge.Index]++;
                var use = new BrepEdgeUse(edge, trim.IsReversed, trim.ParameterCurve);
                foreach (var fraction in new[] { 0d, .23, .68, 1d })
                {
                    var spatial = body.EvaluateEdgeUse(use, fraction);
                    var uv = body.EvaluateParameterTrim(trim, fraction);
                    maximum = Math.Max(maximum, face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(spatial).Length);
                }
            }
        }
        return (counts, maximum);
    }

    private static LineSegment3d[] Section(double x, double height = 0)
    {
        Point3d outer = new(x, -12, height);
        Point3d inner = new(x, -8, height);
        Point3d upperInner = new(x, -8, height + 1);
        Point3d upperOuter = new(x, -12, height + 1);
        return [new(outer, inner), new(inner, upperInner), new(upperInner, upperOuter), new(upperOuter, outer)];
    }

    private static SweepPathSegment[] RoundedRectangle(double terminalX = 0, double height = 0)
    {
        return
        [
            Line(At(0, -10), At(18, -10)),
            Arc(At(18, -10), At(18, -8)),
            Line(At(20, -8), At(20, 8)),
            Arc(At(20, 8), At(18, 8)),
            Line(At(18, 10), At(-18, 10)),
            Arc(At(-18, 10), At(-18, 8)),
            Line(At(-20, 8), At(-20, -8)),
            Arc(At(-20, -8), At(-18, -8)),
            Line(At(-18, -10), At(terminalX, -10))
        ];

        Point3d At(double x, double y) => new(x, y, height);
    }

    private static SweepPathSegment Line(Point3d from, Point3d to) => new(new LineSegment3d(from, to));

    private static SweepPathSegment Arc(Point3d start, Point3d center) =>
        new(new SweepPathRotation(start, center, Axis, Math.PI / 2));
}
