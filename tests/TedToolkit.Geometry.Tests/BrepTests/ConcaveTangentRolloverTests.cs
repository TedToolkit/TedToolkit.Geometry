using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class ConcaveTangentRolloverTests
{
    private const double Tolerance = 1e-6;
    private const double Height = 10;

    /// <summary>Verifies that the concave fillet consumes the flat strip and extends both ends with the native contact rails.</summary>
    [Test]
    [Arguments("concave-step-near", 3d, 2d, 1.1)]
    [Arguments("concave-step-medium", 3d, 2d, 1.5)]
    [Arguments("concave-step-equal-radii", 3d, 2d, 2d)]
    [Arguments("concave-step-wide", 3d, 2d, 3d)]
    [Arguments("concave-step-small-rim", 2d, 1d, 2d)]
    public async Task Should_expand_planar_caps_when_the_round_rolls_off_the_strip(string key, double width, double rim, double radius)
    {
        var flat = width - rim;
        var rimFrame = Frame3d.Identity.Translate(new(flat, -rim, 0));
        BSplineCurve[] profile =
        [
            Line(-10, -5, width, -5),
            Line(width, -5, width, -rim),
            new CircularArc3d(new(rimFrame, rim), 0, Math.PI / 2).ToBSplineCurve(),
            Line(flat, 0, 0, 0),
            Line(0, 0, 0, 5),
            Line(0, 5, -10, 5),
            Line(-10, 5, -10, -5),
        ];
        var source = BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), Height);
        var guidePoint = new Point3d(0, 0, Height / 2);
        var seamPoint = new Point3d(flat, 0, Height / 2);
        var guide = FindEdges(source, guidePoint).Single();
        var seam = FindEdges(source, seamPoint).Single();
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

        var built = ExactRoundBuilder.TryInsertOpenRound(source, guide, radius, out var result, out var round);

        await Assert.That(built).IsTrue().Because(key);
        var body = result!;
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[6] == 1);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(native[5]).Within(5 * Tolerance);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(native[0]).Within(5 * Tolerance);
        var createdArea = AddedSectionArea(flat, rim, radius);
        await Assert.That(body.GetVolume(1e-9) - source.GetVolume(1e-9)).IsEqualTo(Height * createdArea).Within(5 * Tolerance);
        await Assert.That(FindEdges(body, guidePoint)).IsEmpty();
        await Assert.That(FindEdges(body, seamPoint)).IsEmpty();
        await Assert.That(FindEdges(source, guidePoint).Single()).IsEqualTo(guide);
        await Assert.That(FindEdges(source, seamPoint).Single()).IsEqualTo(seam);
        foreach (var i in new[] { 7, 10 })
        {
            var rail = FindEdges(body, new(native[i], native[i + 1], native[i + 2])).Single();
            await Assert.That(body.GetRadialEdgeUses(rail).ToArray().Any(use => use.Face == round)).IsTrue();
            await Assert.That(body.GetEdgeSeamNormalAngle(rail) ?? double.PositiveInfinity).IsLessThan(1e-5);
        }
        foreach (var z in new[] { 0d, Height })
        {
            var before = PlaneAt(source, z);
            var after = PlaneAt(body, z);
            var area = body.GetFaceArea(after, 1e-9) - source.GetFaceArea(before, 1e-9);
            await Assert.That(area).IsEqualTo(createdArea).Within(Tolerance);
        }
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.025)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    // The signed section area from Green's theorem is independent of the sewn solid.
    private static double AddedSectionArea(double flat, double rim, double radius)
    {
        var x = radius - flat;
        var height = Math.Sqrt((radius + rim) * (radius + rim) - x * x);
        var contact = Math.Atan2(height, x);
        var added = ArcIntegral(flat, -rim, rim, Math.PI / 2, contact) +
            ArcIntegral(radius, height - rim, radius, contact - Math.PI, -Math.PI);
        return Math.Abs(added);

        static double ArcIntegral(double x, double y, double radius, double start, double end) =>
            .5 * (radius * radius * (end - start) + x * radius * (Math.Sin(end) - Math.Sin(start)) -
                y * radius * (Math.Cos(end) - Math.Cos(start)));
    }

    private static BSplineCurve Line(double ax, double ay, double bx, double by) =>
        new LineSegment3d(new(ax, ay, 0), new(bx, by, 0)).ToBSplineCurve();

    private static BrepFaceId PlaneAt(Brep body, double z) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            body.GetFace(id).Surface.ControlPoints.ToArray().All(p => Math.Abs(p.Z - z) < Tolerance));

    private static BrepEdgeId[] FindEdges(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(point).Length < Tolerance;
        }).ToArray();
}
