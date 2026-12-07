using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PlanCylindricalSeamGapTests
{
    private static readonly double SmallRadius = Math.ScaleB(1, -10);
    private static readonly double DistantCoordinate = Math.ScaleB(1, 40);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_plan_a_gap_from_separate_rims_at_different_heights(bool reverseSelection)
    {
        var body = SplitCap(SplitCap(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4), 4, 1), 0, -1);
        var wall = Wall(body);
        var high = Pick(body, wall, 4, Math.PI / 6);
        var low = Pick(body, wall, 0, Math.PI);
        BrepEdgeId[] guides = reverseSelection ? [low, high] : [high, low];
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var original = JsonSerializer.Serialize(record);
        foreach (var edge in guides)
        {
            var uses = body.GetRadialEdgeUses(edge).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        }

        await Assert.That(BrepOperations.TryPlanCylindricalSeamInGap(record, wall, guides, out var surface, out var seam)).IsTrue();

        // The selected circular windows are 0–60 and 120–240 degrees. This derives the gap from the pinned window fold.
        await Assert.That(seam.Gap!.Value.Min).IsEqualTo(4 * Math.PI / 3).Within(1e-6);
        await Assert.That(seam.Gap!.Value.Max).IsEqualTo(Math.Tau).Within(1e-6);
        await Assert.That(seam.Angle!.Value).IsEqualTo(5 * Math.PI / 3).Within(1e-6);
        await Assert.That(surface!.Radius).IsEqualTo(2d);
        var rotated = (CylinderSurface3d)SurfaceConverter.ToKernel(surface!);
        await Assert.That(rotated.Frame.XAxis.Subtract(new(.5, -Math.Sqrt(3) / 2, 0)).Length).IsLessThan(1e-6);
        await Assert.That(rotated.Frame.ZAxis).IsEqualTo(new Vector3d(0, 0, 1));
        var chart = body.GetFace(wall).NurbsForm;
        var domain = chart.ActiveSurfaceBounds;
        foreach (var (u, v) in new[] { (.2, .8), (.45, .4), (.8, .1) })
        {
            var point = chart.Evaluate(domain.U.Evaluate(u), domain.V.Evaluate(v));
            var angle = Math.Atan2(point.Y, point.X) - seam.Angle.Value;
            await Assert.That(rotated.Evaluate(angle, point.Z).OffsetFrom(point).Length).IsLessThan(1e-9);
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    [Test]
    public async Task Should_keep_the_whole_active_major_arc_when_both_endpoints_also_define_a_shorter_arc()
    {
        var body = SplitCap(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4), 4, 1);
        var wall = Wall(body);
        var major = Pick(body, wall, 4, Math.PI);
        var record = BrepConverter.ToRecordWithRadialUses(body);

        await Assert.That(BrepOperations.TryPlanCylindricalSeamInGap(record, wall, [major], out _, out var seam)).IsTrue();
        await Assert.That(seam.Gap!.Value.Min).IsEqualTo(5 * Math.PI / 3).Within(1e-6);
        await Assert.That(seam.Gap!.Value.Max).IsEqualTo(7 * Math.PI / 3).Within(1e-6);
        await Assert.That(Math.Abs(Math.IEEERemainder(seam.Angle!.Value, Math.Tau))).IsLessThan(1e-6);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_pinned_seam_when_the_selected_rims_cover_a_full_turn(bool split)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        if (split)
            body = SplitCap(body, 4, 1);
        var wall = Wall(body);
        var edges = split
            ? new[] { Pick(body, wall, 4, Math.PI / 6), Pick(body, wall, 4, Math.PI), Pick(body, wall, 4, -Math.PI / 6) }
            : [Pick(body, wall, 4, Math.PI)];
        var native = (await CurvatureSampleReference.Read())["surface-place-seam-cylinder-band"];
        await Assert.That(native[..3].All(value => value == -1)).IsTrue();

        await Assert.That(BrepOperations.TryPlanCylindricalSeamInGap(BrepConverter.ToRecordWithRadialUses(body), wall, edges,
            out var surface, out var seam)).IsFalse();
        await Assert.That(surface).IsNull();
        await Assert.That(seam.Angle.HasValue || seam.Gap.HasValue).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_selected_ruling_or_an_edge_off_the_face()
    {
        var body = SplitCap(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4), 4, 1);
        var wall = Wall(body);
        var rim = Pick(body, wall, 4, Math.PI / 6);
        var onWall = body.GetFaceEdgeIds(wall).ToHashSet();
        var ruling = onWall.Single(id => body.ClosestPointOnEdge(id, new(2, 0, 2), 1e-8) is { Distance: <= 1e-8 });
        var chord = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id => !onWall.Contains(id));
        var record = BrepConverter.ToRecord(body);

        await Assert.That(BrepOperations.TryPlanCylindricalSeamInGap(record, wall, [rim, ruling], out _, out _)).IsFalse();
        await Assert.That(BrepOperations.TryPlanCylindricalSeamInGap(record, wall, [rim, chord], out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_cylinder_label_that_does_not_describe_the_stored_chart()
    {
        var body = SplitCap(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4), 4, 1);
        var wall = Wall(body);
        var rim = Pick(body, wall, 4, Math.PI / 6);
        var faces = body.Faces.ToArray();
        faces[wall.Index] = faces[wall.Index].WithSurfaceLabel(new CylinderFaceLabel(Frame3d.Identity, 3));
        var mislabeled = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);

        await Assert.That(BrepOperations.TryPlanCylindricalSeamInGap(BrepConverter.ToRecord(mislabeled), wall, [rim],
            out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_reversed_chart_with_the_same_starting_seam()
    {
        var body = SplitCap(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4), 4, 1);
        var wall = Wall(body);
        var rim = Pick(body, wall, 4, Math.PI / 6);
        var chart = body.GetFace(wall).NurbsForm;
        var reversed = chart.ReverseU();
        var domain = chart.ActiveSurfaceBounds;
        var start = chart.Evaluate(domain.Min.X, domain.Min.Y);
        await Assert.That(reversed.Evaluate(domain.Min.X, domain.Min.Y).OffsetFrom(start).Length).IsLessThan(1e-12);
        await Assert.That(chart.Evaluate(domain.U.Evaluate(.25), domain.Min.Y).Y).IsGreaterThan(1d);
        await Assert.That(reversed.Evaluate(domain.U.Evaluate(.25), domain.Min.Y).Y).IsLessThan(-1d);
        await Assert.That(body.TryPlanCylindricalSeamInGap(wall, [rim], out _)).IsTrue();

        var opposingChart = WithWallChart(body, wall, reversed);
        await Assert.That(opposingChart.GetEdge(rim)).IsEqualTo(body.GetEdge(rim));
        await Assert.That(opposingChart.TryPlanCylindricalSeamInGap(wall, [rim], out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_an_inflated_tangent_control_net_on_a_small_distant_cylinder()
    {
        var radius = SmallRadius;
        var coordinate = DistantCoordinate;
        var (body, wall, rim) = SmallDistantCylinderWithSplitRim();
        var edge = body.GetEdge(rim);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Min)).IsEqualTo(new Point3d(coordinate + radius, coordinate, 0));
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Max)).IsEqualTo(new Point3d(coordinate, coordinate + radius, 0));
        await Assert.That(body.TryPlanCylindricalSeamInGap(wall, [rim], out _)).IsTrue();

        var chart = body.GetFace(wall).NurbsForm;
        var controls = chart.ControlPoints.ToArray();
        for (var u = 1; u < chart.ControlPointCountU; u += 2)
            for (var v = 0; v < chart.ControlPointCountV; v++)
            {
                var index = u * chart.ControlPointCountV + v;
                var pole = controls[index];
                controls[index] = new(coordinate + 2 * (pole.X - coordinate), coordinate + 2 * (pole.Y - coordinate), pole.Z);
            }
        var inflated = new BSplineSurface(chart.DegreeU, chart.DegreeV, controls, chart.KnotsU, chart.KnotsV, chart.Weights);
        var domain = chart.ActiveSurfaceBounds;
        var midpoint = inflated.Evaluate(domain.U.Evaluate(.125), domain.V.Midpoint);
        await Assert.That(double.Hypot(midpoint.X - coordinate, midpoint.Y - coordinate)).IsGreaterThan(1.25 * radius);
        var invalid = WithWallChart(body, wall, inflated);
        await Assert.That(invalid.GetEdge(rim)).IsEqualTo(edge);
        await Assert.That(invalid.TryPlanCylindricalSeamInGap(wall, [rim], out _)).IsFalse();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_non_circular_active_rim_with_unchanged_endpoints_on_the_distant_wall(bool offPlane)
    {
        var (body, wall, rim) = SmallDistantCylinderWithSplitRim();
        var edge = body.GetEdge(rim);
        var original = (BSplineCurve)edge.Curve;
        await Assert.That(body.TryPlanCylindricalSeamInGap(wall, [rim], out _)).IsTrue();

        var controls = original.ControlPoints.ToArray();
        var tangent = controls[1];
        controls[1] = offPlane ? new(tangent.X, tangent.Y, tangent.Z + SmallRadius) :
            new(DistantCoordinate + 2 * (tangent.X - DistantCoordinate), DistantCoordinate + 2 * (tangent.Y - DistantCoordinate), tangent.Z);
        var changed = BSplineCurve.FromControlNet(original.Degree, controls, original.Knots, original.Weights);
        await Assert.That(changed.Evaluate(edge.Interval.Min)).IsEqualTo(original.Evaluate(edge.Interval.Min));
        await Assert.That(changed.Evaluate(edge.Interval.Max, SplineKnotSide.Left))
            .IsEqualTo(original.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
        var midpoint = changed.Evaluate(edge.Interval.Midpoint);
        await Assert.That(offPlane ? midpoint.Z : double.Hypot(midpoint.X - DistantCoordinate, midpoint.Y - DistantCoordinate) - SmallRadius)
            .IsGreaterThan(SmallRadius / 4);

        var edges = body.Edges.ToArray();
        edges[rim.Index] = edge with { Curve = changed };
        var changedRim = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
        await Assert.That(changedRim.CheckTopology()).IsEmpty();
        await Assert.That(changedRim.TryPlanCylindricalSeamInGap(wall, [rim], out _)).IsFalse();
    }

    private static (Brep Body, BrepFaceId Wall, BrepEdgeId Rim) SmallDistantCylinderWithSplitRim()
    {
        var local = BrepPrimitives.CreateCylinder(Frame3d.Identity, SmallRadius, 4);
        var wall = Wall(local);
        var rim = local.GetFaceEdgeIds(wall).Single(id => local.GetEdge(id) is { Curve: BSplineCurve { Degree: 2 } curve } &&
            curve.Evaluate(curve.DomainStart).Z == 0);
        var lowerRim = (BSplineCurve)local.GetEdge(rim).Curve;
        var split = lowerRim.Knots.ToArray().First(knot => knot > lowerRim.DomainStart);
        var vertex = new BrepVertexId(local.Vertices.Length);
        var cut = local.ApplyBoundarySplits([.. local.Vertices, new(lowerRim.Evaluate(split))],
            new() { [rim] = [(split, vertex)] }, default, preserveMatchedTrimParameters: true).Body;
        return (cut.Translate(new(DistantCoordinate, DistantCoordinate, 0)), wall, rim);
    }

    private static Brep WithWallChart(Brep body, BrepFaceId wall, BSplineSurface chart)
    {
        var faces = body.Faces.ToArray();
        var original = faces[wall.Index];
        faces[wall.Index] = new BrepFace(chart, original.Loops.ToArray(), original.FirstSideIsReversed,
            original.MassAttribute, original.ModeledDomain, original.SurfaceLabel).WithTolerance(original.Tolerance);
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }

    private static Brep SplitCap(Brep body, double height, double x)
    {
        var cap = Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index)).Single(id =>
            body.GetFace(id).NurbsForm.ControlPoints.ToArray().All(point => point.Z == height));
        var y = Math.Sqrt(4 - x * x);
        var cutter = new LineSegment3d(new(x, -y, height), new(x, y, height));
        return (body.SplitFaceByCurves(cap, [cutter]) ?? throw new InvalidOperationException("The cap needs two regions.")).Body;
    }

    private static BrepFaceId Wall(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
        .Single(face => body.GetFace(face).SurfaceLabel is CylinderFaceLabel);

    private static BrepEdgeId Pick(Brep body, BrepFaceId wall, double height, double angle)
    {
        var point = new Point3d(2 * Math.Cos(angle), 2 * Math.Sin(angle), height);
        return body.GetFaceEdgeIds(wall).Single(id => body.ClosestPointOnEdge(id, point, 1e-7) is { Distance: <= 1e-7 });
    }
}
