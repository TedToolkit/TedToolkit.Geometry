using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.ExactRoundBuilderTests;

internal sealed class TryRemoveRoundChainTests
{
    private const double Tolerance = 1e-7;
    private const double FirstBandTolerance = 2e-8;
    private const double SecondBandTolerance = 3e-8;

    /// <summary>Verifies that the complete two-patch toroidal round heals to the sharp hemisphere rim.</summary>
    [Test]
    public async Task Should_restore_the_sharp_hemisphere_when_both_torus_patches_are_selected()
    {
        // SolidCore fillet_removal_check.rs::removes_a_split_toroidal_round_from_a_hemisphere builds its own input.
        var rounded = ConstructRoundedHemisphere();
        var torus = new TorusSurface3d(Frame3d.Identity.Translate(new(0, 0, 1)), Math.Sqrt(15), 1);
        var wholeRound = FindTorusFaces(rounded, torus);
        await Assert.That(wholeRound.Length).IsEqualTo(1);
        var cutter = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        var split = rounded.SplitFaces(wholeRound, [(cutter, new Bounds2d(-6, -1, 6, 6))]);
        await Assert.That(split.HasValue).IsTrue();
        var body = split!.Value.Body;
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 7, 5));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(Math.Abs(body.GetVolume(1e-9) - 252.57031357472323)).IsLessThan(Tolerance);

        var chain = FindTorusFaces(body, torus);
        await Assert.That(chain.Length).IsEqualTo(2);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var firstRails = ReadBandRails(body, chain, chain[0]);
        var secondRails = ReadBandRails(body, chain, chain[1]);
        await Assert.That(firstRails.Length).IsEqualTo(2);
        await Assert.That(secondRails.Length).IsEqualTo(2);
        var nativeZero = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(firstRails.All(id => nativeZero.GetEdge(id).Tolerance == 0)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryRemoveRoundChain(nativeZero, chain, out var zero, out var zeroCrests, Tolerance)).IsFalse();
        await Assert.That(zero).IsNull();
        await Assert.That(zeroCrests.Length).IsEqualTo(0);

        var edges = record.Edges;
        foreach (var id in firstRails.Concat(secondRails))
            edges = edges.SetItem(id.Index, edges[id.Index] with { Tolerance = 4 * Tolerance });
        edges = edges.SetItem(firstRails[0].Index, edges[firstRails[0].Index] with { Tolerance = FirstBandTolerance });
        edges = edges.SetItem(secondRails[0].Index, edges[secondRails[0].Index] with { Tolerance = SecondBandTolerance });
        record = record with { Edges = edges };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        body = BrepConverter.ToKernel(record, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(record);
        await Assert.That(ExactRoundBuilder.TryRemoveRoundChain(body, [chain[0]], out var incomplete, out _, Tolerance)).IsFalse();
        await Assert.That(incomplete).IsNull();
        var cap = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).First(i =>
            body.GetFace(new(i)).Surface.ControlPoints.ToArray().All(point => point.Z == 0)));
        await Assert.That(ExactRoundBuilder.TryRemoveRoundChain(body, [chain[0], cap], out var mixed, out _, Tolerance)).IsFalse();
        await Assert.That(mixed).IsNull();

        var accepted = ExactRoundBuilder.TryRemoveRoundChain(body, [chain[1], chain[0]], out var sharpened, out var crests, Tolerance);
        await Assert.That(accepted).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(snapshot);
        var result = sharpened!;
        await Assert.That(result.Tolerance).IsEqualTo(body.Tolerance);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((2, 3, 3));
        await Assert.That(crests.Length).IsEqualTo(2);
        await Assert.That(crests[0] != crests[1]).IsTrue();
        var firstCrest = result.GetEdge(crests[0]);
        var secondCrest = result.GetEdge(crests[1]);
        await Assert.That(firstCrest.Tolerance).IsEqualTo(SecondBandTolerance);
        await Assert.That(secondCrest.Tolerance).IsEqualTo(FirstBandTolerance);
        await Assert.That(firstCrest.StartVertex == secondCrest.EndVertex && firstCrest.EndVertex == secondCrest.StartVertex &&
            firstCrest.StartVertex != firstCrest.EndVertex).IsTrue();
        foreach (var id in crests)
        {
            await Assert.That(result.GetRadialEdgeUses(id).Length).IsEqualTo(2);
            var limit = result.GetEdge(id).Tolerance;
            var certified = result.TryBoundEdgeTrimGap(id, limit, out var liftBound);
            await Assert.That(certified && liftBound <= limit).IsTrue();
        }
        var portable = BrepConverter.ToRecordWithRadialUses(result);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetEdge(crests[0]).Tolerance).IsEqualTo(SecondBandTolerance);
        await Assert.That(result.GetEdge(crests[1]).Tolerance).IsEqualTo(FirstBandTolerance);
        var sourceDome = Enumerable.Range(0, body.Faces.Length).Select(i => body.GetFace(new(i))).Single(face =>
            face.Surface.LiesOnAnalyticSupport(new SphereSurface3d(Frame3d.Identity, 5)));
        await CheckRetainedCharts(sourceDome, body.GetFace(cap), result);
        await Assert.That(Math.Abs(result.GetSurfaceArea(1e-9) - 75 * Math.PI)).IsLessThan(Tolerance);
        await Assert.That(Math.Abs(result.GetVolume(1e-9) - 250 * Math.PI / 3)).IsLessThan(Tolerance);
        foreach (var angle in new[] { .41, 1.9, 3.8, 5.7 })
        {
            var point = new Point3d(5 * Math.Cos(angle), 5 * Math.Sin(angle), 0);
            await Assert.That(CountIncidentFaces(body, point)).IsEqualTo(0);
            await Assert.That(CountIncidentFaces(result, point)).IsEqualTo(2);
        }
    }

    private static Brep ConstructRoundedHemisphere()
    {
        var major = Math.Sqrt(15);
        var latitude = Math.Asin(.25);
        if (!Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The radial profile frame is unavailable.");
        var rollingCircle = new Circle3d(meridian.Translate(new(major, 0, 1)), 1);
        var hemisphere = new Circle3d(meridian, 5);
        BSplineCurve[] profile =
        [
            new LineSegment3d(default, new(major, 0, 0)).ToBSplineCurve(),
            new CircularArc3d(rollingCircle, -Math.PI / 2, latitude).ToBSplineCurve(),
            new CircularArc3d(hemisphere, latitude, Math.PI / 2).ToBSplineCurve(),
            new LineSegment3d(new(0, 0, 5), default).ToBSplineCurve(),
        ];
        return BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 360);
    }

    private static BrepFaceId[] FindTorusFaces(Brep body, TorusSurface3d support) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
            body.GetFace(id).Plane is null && body.GetFace(id).Surface.LiesOnAnalyticSupport(support)).ToArray();

    private static int CountIncidentFaces(Brep body, Point3d point) => Enumerable.Range(0, body.Faces.Length)
        .Count(i => body.TryGetFaceParametersAtPoint(new(i), point, Tolerance, out _));

    private static BrepEdgeId[] ReadBandRails(Brep body, BrepFaceId[] chain, BrepFaceId band) =>
        body.GetFaceEdgeIds(band).Where(id => body.GetRadialEdgeUses(id).ToArray().Count(use => chain.Contains(use.Face)) == 1).ToArray();

    private static async Task CheckRetainedCharts(BrepFace dome, BrepFace cap, Brep healed)
    {
        var newDome = healed.GetFace(new(0));
        var newCap = healed.GetFace(new(1));
        var oldDomeDomain = dome.Surface.ActiveSurfaceBounds;
        var oldCapDomain = cap.Surface.ActiveSurfaceBounds;
        var newDomeDomain = newDome.Surface.ActiveSurfaceBounds;
        var newCapDomain = newCap.Surface.ActiveSurfaceBounds;
        await Assert.That(newDomeDomain.U).IsEqualTo(oldDomeDomain.U);
        await Assert.That(newDomeDomain.V.Max).IsEqualTo(oldDomeDomain.V.Max);
        await Assert.That(newDomeDomain.V.Min).IsLessThan(oldDomeDomain.V.Min);
        await Assert.That(newCapDomain.Contains(oldCapDomain.Min) && newCapDomain.Contains(oldCapDomain.Max)).IsTrue();
        await Assert.That(newCap.Plane is null).IsEqualTo(cap.Plane is null);
        foreach (var fraction in new[] { .19, .53, .81 })
        {
            var u = oldDomeDomain.U.Evaluate(fraction);
            var v = oldDomeDomain.V.Evaluate(1 - fraction);
            await Assert.That(newDome.Surface.Evaluate(u, v).OffsetFrom(dome.Surface.Evaluate(u, v)).Length).IsLessThan(1e-12);
            u = oldCapDomain.U.Evaluate(fraction);
            v = oldCapDomain.V.Evaluate(1 - fraction);
            await Assert.That(newCap.Surface.Evaluate(u, v).OffsetFrom(cap.Surface.Evaluate(u, v)).Length).IsLessThan(1e-12);
        }
    }
}
