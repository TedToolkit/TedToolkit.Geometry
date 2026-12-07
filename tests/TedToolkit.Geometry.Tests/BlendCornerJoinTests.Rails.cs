namespace TedToolkit.Geometry.Tests;

internal sealed partial class BlendCornerJoinTests
{
    [Test]
    [Arguments("section-convex-near", .00115, true, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-convex", .35, true, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-concave", .00114, false, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-chamfer", .00115, true, BrepBlendSectionKind.StraightChamfer)]
    public async Task Should_trim_both_blends_to_the_shared_section_like_the_native_rails(string key, double angle, bool convex,
        BrepBlendSectionKind kind)
    {
        var native = await ReadReference();
        var (body, joint, one, two) = MakePlate(angle, convex);
        var origin = body.GetVertex(joint).Point;
        var first = OrientOffsets(body, one, origin, new(50, -1, 1), 1, 1);
        var second = OrientOffsets(body, two, origin, new(50, -1, 1), 1, 1);
        await Assert.That(body.TryCreateBlendJoinSection(joint, first, second, kind, out var join)).IsTrue();
        var (sine, cosine) = Math.SinCos((convex ? -angle : angle) * Math.PI / 180);
        await VerifyRail("first", "wall", start: false, first.FirstFace, new(0, 0, 2), new(1, 0, 0), new(0, -1, 0), onWall: true);
        await VerifyRail("first", "cap", start: false, first.SecondFace, new(0, 0, 2), new(1, 0, 0), new(0, -1, 0), onWall: false);
        await VerifyRail("second", "wall", start: true, second.FirstFace, origin, new(cosine, sine, 0), new(sine, -cosine, 0), onWall: true);
        await VerifyRail("second", "cap", start: true, second.SecondFace, origin, new(cosine, sine, 0), new(sine, -cosine, 0), onWall: false);

        async Task VerifyRail(string edge, string side, bool start, BrepFaceId face, Point3d corner, Vector3d tangent,
            Vector3d inward, bool onWall)
        {
            var expected = native[$"{key}-{edge}-{side}"];
            // The neighboring trace begins at its own sharp-edge station. The concave join
            // can project behind it, where the finite rail supplies its existing start.
            var domain = start ? new ParameterInterval(0, 44) : new ParameterInterval(-2, 52);
            var generator = PlateBlendSheet(corner, tangent, inward, domain, kind);
            var rail = generator.CreateIsoCurveAtV(onWall ? 0 : 1);
            var original = body.GetFace(face);
            var plane = original.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(original.NurbsForm, relativeTolerance: 0);
            await Assert.That(plane).IsNotNull();
            var projector = new SurfaceProjector(plane!);
            var a = ToSupport(rail.Evaluate(rail.DomainStart));
            var b = ToSupport(rail.Evaluate(rail.DomainEnd));
            var support = new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(domain);

            var sharedPoint = onWall ? join!.Section.Contacts.First.Point : join!.Section.Contacts.Second.Point;
            var distant = ReadPoint(start ? 4 : 0);
            await Assert.That(ExactRoundBuilder.TryTrimBlendRail(generator, rail, support,
                start ? sharedPoint : distant, start ? distant : sharedPoint, Tolerance, zoneTolerance: 1e-6, out var trimmed))
                .IsTrue().Because($"{key}, {edge} {side}");

            for (var i = 0; i <= 4; i++)
            {
                var t = new ParameterInterval(trimmed!.Curve.DomainStart, trimmed.Curve.DomainEnd).Evaluate(i / 4d);
                var p = trimmed.Curve.Evaluate(t);
                // The trace approximation in the native join can consume some of the body tolerance at its far end.
                await Assert.That(p.OffsetFrom(ReadPoint(i)).Length).IsLessThanOrEqualTo(2e-6).Because($"{key}, {edge} {side}, {i}");
                var onBlend = trimmed.BlendParameters.Evaluate(t);
                var onSupport = trimmed.SupportParameters!.Evaluate(t);
                await AssertClose(generator.Evaluate(onBlend.X, onBlend.Y), p);
                await AssertClose(plane!.Evaluate(onSupport.X, onSupport.Y), p);
            }

            Point3d ReadPoint(int i) => new(expected[3 * i], expected[3 * i + 1], expected[3 * i + 2]);

            Point3d ToSupport(Point3d p)
            {
                if (!projector.TryProject(p, out var uv))
                    throw new InvalidOperationException("The rail must project onto its planar support.");
                return new(uv.Parameters.X, uv.Parameters.Y, 0);
            }
        }
    }

    private static BSplineSurface PlateBlendSheet(Point3d origin, Vector3d tangent, Vector3d inward,
        ParameterInterval domain, BrepBlendSectionKind kind)
    {
        var a = origin.Along(tangent, domain.Min);
        var b = origin.Along(tangent, domain.Max);
        var down = new Vector3d(0, 0, -1);
        double[] uKnots = [domain.Min, domain.Min, domain.Max, domain.Max];
        return kind == BrepBlendSectionKind.CircularRound
            ? new(1, 2, [a.Along(down, 1), a, a.Along(inward, 1), b.Along(down, 1), b, b.Along(inward, 1)],
                uKnots, [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1, 1, Math.Sqrt(.5), 1])
            : new(1, 1, [a.Along(down, 1), a.Along(inward, 1), b.Along(down, 1), b.Along(inward, 1)],
                uKnots, [0, 0, 1, 1]);
    }
}
