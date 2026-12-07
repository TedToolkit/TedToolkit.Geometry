using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class EasedCornerFanTests
{
    [Test]
    public async Task Should_preserve_the_quintic_halves_in_their_original_parameters()
    {
        var data = await SolidCoreReference.ReadObservations("eased_corner_fan", "TEDTOOLKIT_EASED_CORNER_FAN_REFERENCE");
        var curves = MakeLoop(0, eased: true);
        var plane = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var sides = curves.Select(curve => new CoonsCornerSide(curve, new(plane, curve.Reparameterize(new(0, 1))))).ToArray();
        var ordinary = BrepPrimitives.CreateNSidedCornerSheet(sides, tangencyToleranceRadians: .007).Sheet;
        sides[0] = sides[0] with { PreserveBoundaryCurve = true };
        var eased = BrepPrimitives.CreateNSidedCornerSheet(sides, tangencyToleranceRadians: .007).Sheet;
        var record = BrepConverter.ToRecord(eased);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var original = curves[0];
        var a = original.Evaluate(-2);
        var m = original.Evaluate(1);
        var b = original.Evaluate(4);
        var first = FindHalf(restored, a, m);
        var second = FindHalf(restored, m, b);
        var bareFirst = FindHalf(ordinary, a, m);
        var bareLast = FindHalf(ordinary, m, b);
        await Check(first, data["retained-first"]);
        await Check(second, data["retained-second"]);
        await Check(bareFirst, data["ordinary-first"], retained: false);
        await Check(bareLast, data["ordinary-second"], retained: false);
        await Assert.That(first.Edge.Interval).IsEqualTo(new ParameterInterval(-2, 1));
        await Assert.That(second.Edge.Interval).IsEqualTo(new ParameterInterval(1, 4));
        await Assert.That(ReadCurvature(first, atStart: true)).IsLessThan(1e-9);
        await Assert.That(ReadCurvature(second, atStart: false)).IsLessThan(1e-9);
        await Assert.That(ReadCurvature(first, atStart: false)).IsEqualTo(ReadCurvature(second, atStart: true)).Within(1e-9);
        await Assert.That(record.Edges.Length).IsEqualTo(15);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.004, maximumEdgeLength: .16));
        await Assert.That(mesh.GetFacesWithTriangles(5).All(covered => covered)).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_the_retained_rim_at_midpoints_and_close_the_shell(bool eased)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var top = box.ClassifyPoint(new(.5, .5, 1)).Boundary!.Value.Face!.Value;
        var curves = MakeLoop(1, eased);
        var divided = box.SplitFaceByCurves(top, curves)!.Value;
        var openingFace = divided.Regions.MinBy(region => divided.Body.GetFaceArea(region.Face)).Face;
        var retained = divided.Body.RemoveFaces([openingFace]);
        var sides = new PreparedCoonsCornerEdge[curves.Length];
        var used = new HashSet<BrepEdgeId>();
        for (var i = 0; i < curves.Length; i++)
        {
            var edge = FindHalf(retained, curves[i].Evaluate(curves[i].DomainStart), curves[i].Evaluate(curves[i].DomainEnd));
            await Assert.That(retained.IsLaminaEdge(edge.Id)).IsTrue();
            await Assert.That(used.Add(edge.Id)).IsTrue();
            sides[i] = new PreparedCoonsCornerEdge(edge.Id, edge.Reversed, IsFaceSide: true)
            {
                PreserveBoundaryCurve = eased && i == 0,
            };
        }
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        var closed = ExactRoundBuilder.TryClosePreparedNSidedCorner(retained, sides, out var solid,
            tangencyToleranceRadians: .007);
        await Assert.That(closed).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetVolume()).IsEqualTo(box.GetVolume()).Within(2e-8);
        await Assert.That(solid.Faces.Length).IsEqualTo(retained.Faces.Length + sides.Length);
        await Assert.That(retained.Edges.Length + 2 * sides.Length).IsEqualTo(solid.Edges.Length);
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        var record = BrepConverter.ToRecord(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        sides[0] = sides[1];
        await Assert.That(ExactRoundBuilder.TryClosePreparedNSidedCorner(retained, sides, out _)).IsFalse();
    }

    [Test]
    public async Task Should_close_the_four_and_five_edge_openings_together()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        Point3d[] baseCorners = [new(.25, .25, 0), new(.75, .25, 0), new(.75, .75, 0), new(.25, .75, 0)];
        var square = Enumerable.Range(0, baseCorners.Length).Select(i =>
            new LineSegment3d(baseCorners[i], baseCorners[(i + 1) % baseCorners.Length]).ToBSplineCurve()).ToArray();
        var pentagon = MakeLoop(1, eased: false);
        var retained = OpenCap(OpenCap(box, square, 0), pentagon, 1);
        var four = ReadRim(retained, square);
        var five = ReadRim(retained, pentagon);
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        await Assert.That(ExactRoundBuilder.TryClosePreparedCorners(retained, [four], out var incomplete)).IsFalse();
        await Assert.That(incomplete).IsNull();
        await Assert.That(ExactRoundBuilder.TryClosePreparedCorners(retained, [four, five, five], out var duplicate)).IsFalse();
        await Assert.That(duplicate).IsNull();
        var reversed = five.ToArray();
        reversed[2] = reversed[2] with { IsReversed = !reversed[2].IsReversed };
        await Assert.That(ExactRoundBuilder.TryClosePreparedCorners(retained, [four, reversed], out var disconnected)).IsFalse();
        await Assert.That(disconnected).IsNull();

        var closed = ExactRoundBuilder.TryClosePreparedCorners(retained, [five, four], out var solid,
            tangencyToleranceRadians: .007);
        await Assert.That(closed).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        var record = BrepConverter.ToRecord(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var data = await SolidCoreReference.ReadObservations("prepared_corner_closure", "TEDTOOLKIT_PREPARED_CORNER_CLOSURE_REFERENCE");
        var row = data["square-and-pentagon"];
        await Assert.That(restored.Faces.Length).IsEqualTo((int)row[0]);
        await Assert.That(restored.Edges.Length).IsEqualTo((int)row[1]);
        await Assert.That(restored.Vertices.Length).IsEqualTo((int)row[2]);
        await Assert.That(Enumerable.Range(0, restored.Edges.Length).Count(i => restored.IsLaminaEdge(new(i))))
            .IsEqualTo((int)row[3]);
        var area = restored.GetSurfaceArea();
        await Assert.That(area).IsEqualTo(box.GetSurfaceArea()).Within(2e-8);
        // The pinned area integral differs from the known unit-box area by about 0.00113.
        await Assert.That(area).IsEqualTo(row[4]).Within(.0012);
        await Assert.That(restored.GetVolume()).IsEqualTo(row[5]).Within(2e-8);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.004, maximumEdgeLength: .16));
        await Assert.That(mesh.GetFacesWithTriangles(restored.Faces.Length).All(covered => covered)).IsTrue();

        static Brep OpenCap(Brep body, BSplineCurve[] rim, double z)
        {
            var cap = body.ClassifyPoint(new(.5, .5, z)).Boundary!.Value.Face!.Value;
            var divided = body.SplitFaceByCurves(cap, rim.Cast<ICurve3d>().ToArray())!.Value;
            var opening = divided.Regions.MinBy(region => divided.Body.GetFaceArea(region.Face)).Face;
            return divided.Body.RemoveFaces([opening]);
        }

        static ReadOnlyMemory<PreparedCoonsCornerEdge> ReadRim(Brep body, BSplineCurve[] rim) =>
            rim.Select(curve =>
            {
                var half = FindHalf(body, curve.Evaluate(curve.DomainStart), curve.Evaluate(curve.DomainEnd));
                return new PreparedCoonsCornerEdge(half.Id, half.Reversed, IsFaceSide: true);
            }).ToArray();
    }

    private static BSplineCurve[] MakeLoop(double z, bool eased)
    {
        Point3d[] vertices = [new(.12, .1, z), new(.77, .19, z), new(.9, .48, z), new(.68, .79, z), new(.24, .75, z)];
        var curves = new BSplineCurve[vertices.Length];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = new LineSegment3d(vertices[i], vertices[(i + 1) % curves.Length]).ToBSplineCurve();
        if (eased)
        {
            var a = vertices[0];
            var b = vertices[1];
            var points = Enumerable.Range(0, 6).Select(i => new Point3d(a.X + (b.X - a.X) * (i / 5d),
                i < 3 ? a.Y : b.Y, z)).ToArray();
            curves[0] = new(5, points, [-2, -2, -2, -2, -2, -2, 4, 4, 4, 4, 4, 4]);
        }
        return curves;
    }

    private static CornerHalf FindHalf(Brep body, Point3d from, Point3d to)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.GetEdge(new(i));
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            if (a.OffsetFrom(from).Length < 1e-7 && b.OffsetFrom(to).Length < 1e-7)
                return new(new(i), edge, false);
            if (a.OffsetFrom(to).Length < 1e-7 && b.OffsetFrom(from).Length < 1e-7)
                return new(new(i), edge, true);
        }
        throw new InvalidOperationException("No edge joins the requested boundary points.");
    }

    private static async Task Check(CornerHalf half, double[] row, bool retained = true)
    {
        var curve = (BSplineCurve)half.Edge.Curve;
        await Assert.That(curve.Degree).IsEqualTo((int)row[0]);
        await Assert.That(curve.Knots.ToArray().Distinct().Count() - 1).IsEqualTo((int)row[1]);
        if (retained)
            await Assert.That(half.Edge.Interval).IsEqualTo(new ParameterInterval(row[2], row[3]));
        for (var i = 0; i < 5; i++)
        {
            var t = half.Edge.Interval.Evaluate((half.Reversed ? 4 - i : i) / 4d);
            var p = new Point3d(row[4 + i * 3], row[5 + i * 3], row[6 + i * 3]);
            await Assert.That(curve.Evaluate(t).OffsetFrom(p).Length).IsLessThan(1e-7);
        }
    }

    private static double ReadCurvature(CornerHalf half, bool atStart)
    {
        var minimum = atStart != half.Reversed;
        var jet = half.Edge.Curve.EvaluateJet(minimum ? half.Edge.Interval.Min : half.Edge.Interval.Max,
            minimum ? SplineKnotSide.Right : SplineKnotSide.Left);
        var speed = jet.FirstDerivative.Length;
        return jet.FirstDerivative.Cross(jet.SecondDerivative).Length / (speed * speed * speed);
    }

    private readonly record struct CornerHalf(BrepEdgeId Id, BrepEdge Edge, bool Reversed);
}
