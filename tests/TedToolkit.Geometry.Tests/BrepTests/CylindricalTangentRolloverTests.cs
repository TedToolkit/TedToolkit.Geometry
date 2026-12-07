using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CylindricalTangentRolloverTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Matches the selected cylindrical support and tangent edge witness to the pinned reference.</summary>
    [Test]
    [Arguments("plane-cylinder-roll", false, 1d, .8)]
    [Arguments("plane-cylinder-on", false, 12d, .8)]
    [Arguments("plane-cylinder-no-center", false, 1d, 6d)]
    [Arguments("cylinders-roll", true, 57d, .6)]
    [Arguments("cylinders-on", true, 48d, .6)]
    [Arguments("cylinders-no-center", true, 57d, 2d)]
    public async Task Should_match_the_closed_form_support_decision(string key, bool dual, double seamDegrees, double radius)
    {
        var (body, guide, seam, near, far, other, point) = CreateFixture(dual, seamDegrees);
        var offsets = new BrepBlendEdgeOffsets(guide, near, CylinderOffset(body, near, default, radius),
            other, dual ? CylinderOffset(body, other, new(3, 0, 0), radius) : SignedOffset(body, other, new(0, 1, 0), radius));
        var native = await ReadReference(key);

        var decided = body.TrySelectWholeTangentRollover(offsets, out var selection);

        await Assert.That(decided).IsTrue().Because(key);
        WholeTangentRolloverSupport? expected = native[0] == 1 ? new(seam, far, native[2] == 1) : null;
        await Assert.That(selection.First).IsEqualTo(expected).Because(key);
        await Assert.That(selection.Second.HasValue).IsEqualTo(native[1] == 1);
        var reversed = new BrepBlendEdgeOffsets(guide, other, offsets.SecondOffset, near, offsets.FirstOffset);
        await Assert.That(body.TrySelectWholeTangentRollover(reversed, out var otherOrder)).IsTrue();
        await Assert.That(otherOrder).IsEqualTo(new WholeTangentRolloverSelection(selection.Second, selection.First));
        var seed = body.ClosestPointOnTangentRolloverEdge(near, far, point);
        await Assert.That(seed.HasValue).IsTrue();
        await Assert.That(seed!.Value.Point.OffsetFrom(new(native[3], native[4], native[5])).Length).IsLessThan(Tolerance);
    }

    /// <summary>Matches the installed round on the cylindrical destination and checks the round-tripped boundary.</summary>
    [Test]
    public async Task Should_roll_onto_a_cylinder_and_close_the_sector_solid()
    {
        var (source, guide, _, _, _, _, _) = CreateFixture(false, 1);
        var native = await ReadReference("plane-cylinder-roll");

        var built = ExactRoundBuilder.TryInsertOpenRound(source, guide, .8, out var rounded, out var roundFace);

        await Assert.That(built).IsTrue();
        var result = rounded!;
        await Assert.That(result.GetFace(roundFace).Loops.Length).IsEqualTo(1);
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.IsManifoldSolid).IsEqualTo(native[11] == 1);
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[6]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[7]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[8]);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(native[9]).Within(5 * Tolerance);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(native[10]).Within(5 * Tolerance);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(3 * 100 * (40 * Math.PI / 180)).Within(5 * Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    /// <summary>Verifies full insertion between two cylinders, including the contact rails and consumed support divisions.</summary>
    [Test]
    [Arguments("dual-solid-one", false)]
    [Arguments("dual-solid-two", true)]
    public async Task Should_insert_a_round_between_two_parallel_cylinders(string key, bool rollBoth)
    {
        const double radius = .6;
        var axisB = Frame3d.Identity.Translate(new(3, 0, 0));
        var profile = new List<BSplineCurve>
        {
            LensArc(Frame3d.Identity, -60, 57),
            LensArc(Frame3d.Identity, 57, 60),
        };
        if (rollBoth)
            profile.Add(LensArc(axisB, 120, 123));
        profile.Add(LensArc(axisB, rollBoth ? 123 : 120, 240));
        var source = BrepPrimitives.CreateLinearSweep([.. profile], new(0, 0, 1), 3);
        var guide = FindEdge(source, Polar(3, 60, 1.5));
        var seamA = Polar(3, 57, 1.5);
        var seamB = Polar(3, 123, 1.5).Along(new(3, 0, 0), 1);
        var firstDivision = FindEdge(source, seamA);
        var secondDivision = rollBoth ? FindEdge(source, seamB) : (BrepEdgeId?)null;
        var native = await ReadReference(key);

        var built = ExactRoundBuilder.TryInsertOpenRound(source, guide, radius, out var rounded, out var round);

        await Assert.That(built).IsTrue().Because(key);
        var body = rounded!;
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[6] == 1);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[5]).Within(5 * Tolerance);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(native[0]).Within(5 * Tolerance);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(3 * (6 * Math.PI - 4.5 * Math.Sqrt(3))).Within(5 * Tolerance);
        await Assert.That(EdgeMidpointMatches(source, firstDivision, seamA)).IsTrue();
        await Assert.That(HasEdge(body, seamA)).IsFalse();
        if (secondDivision is { } division)
        {
            await Assert.That(EdgeMidpointMatches(source, division, seamB)).IsTrue();
            await Assert.That(HasEdge(body, seamB)).IsFalse();
        }
        foreach (var i in new[] { 7, 10 })
        {
            var rail = FindEdge(body, new(native[i], native[i + 1], native[i + 2]));
            await Assert.That(body.GetRadialEdgeUses(rail).ToArray().Any(use => use.Face == round)).IsTrue();
            await Assert.That(body.GetEdgeSeamNormalAngle(rail) ?? double.PositiveInfinity).IsLessThan(1e-5);
        }
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.015)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);

        static BSplineCurve LensArc(Frame3d frame, double start, double end) =>
            new CircularArc3d(new(frame, 3), start * Math.PI / 180, end * Math.PI / 180).ToBSplineCurve();
    }

    private static async Task<double[]> ReadReference(string key) =>
        (await SolidCoreReference.ReadObservations("whole_tangent_rollover", "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

    private static (Brep Body, BrepEdgeId Guide, BrepEdgeId Seam, BrepFaceId Near, BrepFaceId Far, BrepFaceId Other,
        Point3d GuidePoint) CreateFixture(bool dual, double seamDegrees)
    {
        var radius = dual ? 3 : 10;
        var guidePoint = Polar(radius, dual ? 60 : 0, 1.5);
        var seamPoint = Polar(radius, seamDegrees, 1.5);
        Brep body;
        if (dual)
        {
            body = BrepStitcher.IntoShell([
                Panel(default, seamDegrees, 60),
                Panel(default, 30, seamDegrees),
                Panel(new(3, 0, 0), 120, 150)], Tolerance).Body;
        }
        else
        {
            var source = BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, 3, 0, 80);
            var guideEdge = FindEdge(source, guidePoint);
            var support = source.GetRadialEdgeUses(guideEdge).ToArray().Single(use =>
                AnalyticRevolutionExtension.Recognize(source.GetFace(use.Face).Surface) is not null).Face;
            var split = source.SplitFaceByCurves(support,
                [new LineSegment3d(Polar(radius, seamDegrees, 0), Polar(radius, seamDegrees, 3))], Tolerance)
                ?? throw new InvalidOperationException("The fixture needs a cylindrical boundary across the guide span.");
            body = split.Body;
        }

        var guide = FindEdge(body, guidePoint);
        var seam = FindEdge(body, seamPoint);
        var guideFaces = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToArray();
        var seamFaces = body.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).ToArray();
        var near = guideFaces.Intersect(seamFaces).Single();
        return (body, guide, seam, near, seamFaces.Single(id => id != near), guideFaces.Single(id => id != near), guidePoint);

        Brep Panel(Point3d origin, double start, double end)
        {
            var frame = Frame3d.Identity.Translate(origin.OffsetFrom(default));
            var arc = new CircularArc3d(new(frame, radius), start * Math.PI / 180, end * Math.PI / 180);
            var wall = BSplineSurface.CreateExtrusion(arc.ToBSplineCurve(), new(0, 0, 3));
            return BrepPrimitives.CreateSurfaceSheet(wall);
        }
    }

    private static Point3d Polar(double radius, double degrees, double z)
    {
        var (sin, cos) = double.SinCosPi(degrees / 180);
        return new(radius * cos, radius * sin, z);
    }

    private static double CylinderOffset(Brep body, BrepFaceId face, Point3d center, double radius)
    {
        var surface = body.GetFace(face).Surface;
        var uv = surface.ActiveSurfaceBounds.Midpoint;
        var point = surface.Evaluate(uv.X, uv.Y);
        return SignedOffset(body, face, new(center.X - point.X, center.Y - point.Y, 0), radius);
    }

    private static double SignedOffset(Brep body, BrepFaceId face, Vector3d materialDirection, double radius)
    {
        var surface = body.GetFace(face).Surface;
        var uv = surface.ActiveSurfaceBounds.Midpoint;
        var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        return Math.CopySign(radius, du.Cross(dv).Dot(materialDirection));
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id => EdgeMidpointMatches(body, id, point));

    private static bool HasEdge(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Any(i => EdgeMidpointMatches(body, new(i), point));

    private static bool EdgeMidpointMatches(Brep body, BrepEdgeId id, Point3d point)
    {
        var edge = body.GetEdge(id);
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(point).Length < Tolerance;
    }
}
