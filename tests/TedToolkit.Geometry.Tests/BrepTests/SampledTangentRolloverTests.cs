namespace TedToolkit.Geometry.Tests;

internal sealed class SampledTangentRolloverTests
{
    private const double Radius = .35;
    private const double Tolerance = 1e-6;

    /// <summary>Matches the native sampled support choice, including a seam the closed section cannot roll over.</summary>
    [Test]
    [Arguments("sampled-skew", .25, false)]
    [Arguments("sampled-opposed", .25, true)]
    [Arguments("sampled-partial", .52, false)]
    public async Task Should_select_only_a_support_that_carries_every_station(string key, double lastY, bool reverseChart)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var cap = CliffRolloverRailTests.FindTopUse(box, 0).Face;
        var split = box.SplitFaceByCurves(cap, [new LineSegment3d(new(0, .12, 1), new(3, lastY, 1))]) ??
            throw new InvalidOperationException("The box needs a nonparallel tangent division.");
        var body = split.Body;
        var guide = FindEdge(body, new(1.5, 0, 1));
        var seam = FindEdge(body, new(1.5, (.12 + lastY) / 2, 1));
        var guideFaces = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToArray();
        var seamFaces = body.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).ToArray();
        var near = guideFaces.Intersect(seamFaces).Single();
        var far = seamFaces.Single(id => id != near);
        var other = guideFaces.Single(id => id != near);
        if (reverseChart)
            body = BrepStitcher.FlipFaces(body, [far]);
        var offsets = new BrepBlendEdgeOffsets(guide, near, SignedOffset(body, near, new(0, 0, -1)),
            other, SignedOffset(body, other, new(0, 1, 0)));
        var native = await ReadReference(key);

        await Assert.That(body.TrySelectWholeTangentRollover(offsets, out var closed)).IsTrue();
        await Assert.That(closed).IsEqualTo(default);
        await Assert.That(body.TrySelectSampledTangentRollover(offsets, out var sampled)).IsTrue();
        WholeTangentRolloverSupport? expected = native[0] == 1 ? new(seam, far, native[1] == 1) : null;
        await Assert.That(sampled.First).IsEqualTo(expected);
        await Assert.That(sampled.Second).IsNull();
        var reversed = new BrepBlendEdgeOffsets(guide, other, offsets.SecondOffset, near, offsets.FirstOffset);
        await Assert.That(body.TrySelectSampledTangentRollover(reversed, out var reordered)).IsTrue();
        await Assert.That(reordered).IsEqualTo(new WholeTangentRolloverSelection(null, sampled.First));

        var edge = body.GetEdge(guide);
        var side = body.GetFace(near);
        var originalContacts = new List<(double X, double On)>();
        for (var station = 0; station <= 16; station++)
        {
            var parameter = edge.Interval.Evaluate(station / 16d);
            await Assert.That(body.TryCreateBlendEdgeSection(offsets, parameter, BrepBlendSectionKind.CircularRound,
                out var section, Tolerance)).IsTrue();
            var contact = section!.Contacts.First;
            var on = body.ClassifyFaceUv(near, contact.Parameters).Location != BrepFacePointLocation.Outside;
            originalContacts.Add((contact.Point.X, on ? 1 : 0));
            await Assert.That(side.Surface.Evaluate(contact.Parameters.X, contact.Parameters.Y).Z).IsEqualTo(1d).Within(Tolerance);
        }
        // Compare in model-space order because the intrinsic guide direction can differ.
        var observation = native.AsSpan(2, 17).ToArray();
        await Assert.That(originalContacts.OrderBy(value => value.X).Select(value => value.On).SequenceEqual(observation)).IsTrue();
        if (sampled.First.HasValue)
        {
            var projector = new SurfaceProjector(body.GetFace(far).Surface);
            for (var i = 19; i < native.Length; i += 3)
            {
                var point = new Point3d(native[i], native[i + 1], native[i + 2]);
                await Assert.That(projector.TryProject(point, out var solved, Tolerance)).IsTrue();
                await Assert.That(body.ClassifyFaceUv(far, solved.Parameters).Location)
                    .IsNotEqualTo(BrepFacePointLocation.Outside);
            }
        }
    }

    /// <summary>Checks native support selection on a circular guide where the closed-form line query does not apply.</summary>
    [Test]
    public async Task Should_recompute_the_contact_of_a_curved_guide()
    {
        var body = CreateCurvedGuideFixture();
        var guide = FindEdge(body, new(Math.Sqrt(2), Math.Sqrt(2), 3));
        var seam = FindEdge(body, new(1.8 / Math.Sqrt(2), 1.8 / Math.Sqrt(2), 3));
        var guideFaces = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToArray();
        var seamFaces = body.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).ToArray();
        var near = guideFaces.Intersect(seamFaces).Single();
        var far = seamFaces.Single(id => id != near);
        var wall = guideFaces.Single(id => id != near);
        var offsets = new BrepBlendEdgeOffsets(guide, near, SignedOffset(body, near, new(0, 0, -1)),
            wall, SignedOffset(body, wall, new(-1, -1, 0)));
        var native = await ReadReference("sampled-curved-guide");

        await Assert.That(body.TrySelectWholeTangentRollover(offsets, out _)).IsFalse();
        await Assert.That(body.TrySelectSampledTangentRollover(offsets, out var selection)).IsTrue();
        await Assert.That(selection.First).IsEqualTo(native[0] == 1 ? new WholeTangentRolloverSupport(seam, far, native[1] == 1) : null);
        await Assert.That(selection.Second).IsNull();
        for (var i = 19; i < native.Length; i += 3)
        {
            await Assert.That(double.Hypot(native[i], native[i + 1])).IsEqualTo(2 - Radius).Within(Tolerance);
            await Assert.That(native[i + 2]).IsEqualTo(3).Within(Tolerance);
        }
    }

    internal static Brep CreateCurvedGuideFixture()
    {
        var sector = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3, 0, 90);
        var cap = Enumerable.Range(0, sector.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => sector.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Z == 3));
        var frame = Frame3d.Identity.Translate(new(0, 0, 3));
        var cut = new CircularArc3d(new(frame, 1.8), 0, Math.PI / 2);
        return (sector.SplitFaceByCurves(cap, [cut]) ??
            throw new InvalidOperationException("The cap needs two coplanar regions.")).Body;
    }

    /// <summary>Verifies a continuous clearance proof against the native bounds, including an endpoint touching a cap.</summary>
    [Test]
    [Arguments("clearance-interior", .4)]
    [Arguments("clearance-cap-touch", 0d)]
    public async Task Should_certify_only_rails_clear_of_neighboring_supports(string key, double start)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var top = CliffRolloverRailTests.FindTopUse(body, 0).Face;
        var fitted = new LineSegment3d(new(start, 1, 1), new(2.6, 1, 1)).ToBSplineCurve();
        var native = await ReadReference(key);
        await Assert.That(body.CertifyTangentRolloverRailClearance(top, fitted, Tolerance)).IsEqualTo(native[0] == 1);
        var raised = new LineSegment3d(new(.4, 1, 1.01), new(2.6, 1, 1.01)).ToBSplineCurve();
        await Assert.That(body.CertifyTangentRolloverRailClearance(top, raised, Tolerance)).IsFalse();
    }

    /// <summary>Replays the SolidCore sphere regression where a positive determinant can hide an inside-out offset.</summary>
    [Test]
    public async Task Should_require_both_principal_offset_factors_to_stay_positive()
    {
        var sphere = SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 5).ToBSplineSurface();
        var box = sphere.ActiveSurfaceBounds;
        var strip = sphere.Extract(new(box.U, new(box.V.Evaluate(1d / 3), box.V.Evaluate(2d / 3))));
        var middle = strip.ActiveSurfaceBounds.Midpoint;
        var (point, du, dv) = strip.EvaluateWithDerivatives(middle.X, middle.Y);
        var inward = -Math.Sign(point.OffsetFrom(default).Dot(du.Cross(dv)));
        await Assert.That(strip.CertifyUnfoldedOffset(2 * inward, default)).IsTrue();
        await Assert.That(strip.CertifyUnfoldedOffset(-12 * inward, default)).IsTrue();
        await Assert.That(strip.CheckOffsetRegularity(12 * inward).Status).IsEqualTo(SurfaceOffsetRegularity.Regular);
        await Assert.That(strip.CertifyUnfoldedOffset(12 * inward, default)).IsFalse();
    }

    private static async Task<double[]> ReadReference(string key) =>
        (await SolidCoreReference.ReadObservations("whole_tangent_rollover", "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

    private static double SignedOffset(Brep body, BrepFaceId face, Vector3d direction)
    {
        var surface = body.GetFace(face).Surface;
        var point = surface.ActiveSurfaceBounds.Midpoint;
        var (_, du, dv) = surface.EvaluateWithDerivatives(point.X, point.Y);
        return Math.CopySign(Radius, du.Cross(dv).Dot(direction));
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(point).Length < Tolerance;
        });
}
