using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryInsertOpenRoundsTests
{
    private const double Radius = .35;
    private const double Tolerance = 1e-6;

    /// <summary>Verifies independent rounds and compatible bands on a shared destination with both caller orders.</summary>
    [Test]
    [Arguments("batch-apart", true, false)]
    [Arguments("batch-apart", true, true)]
    [Arguments("batch-beside-clear", false, false)]
    [Arguments("batch-beside-clear", false, true)]
    public async Task Should_match_the_native_batch_and_preserve_face_order(string key, bool apart, bool reversed)
    {
        var source = SplitBox(2, apart);
        var first = FindEdge(source, new(1.5, 0, 1));
        var second = FindEdge(source, new(1.5, 2, apart ? 0 : 1));
        var selected = reversed ? new[] { second, first } : [first, second];
        var native = await ReadReference(key);

        await Assert.That(source.TryPlanTangentRolloverBatch(selected, Radius, 1e-8, default, out var plan)).IsTrue();
        await Assert.That(plan.All(route => route.CheckedBand == !apart)).IsTrue();
        await Assert.That(plan[reversed ? 1 : 0].Sampled).IsFalse();
        await Assert.That(plan[reversed ? 0 : 1].Sampled).IsEqualTo(!apart);
        var built = ExactRoundBuilder.TryInsertOpenRounds(source, selected, Radius, out var result, out var roundFaces);

        await Assert.That(built).IsEqualTo(native[0] == 1);
        var body = result!;
        await Assert.That(roundFaces.Count).IsEqualTo(2);
        var firstRail = FindEdge(body, new(1.5, Radius, 1));
        var secondRail = FindEdge(body, new(1.5, 2 - Radius, apart ? 0 : 1));
        await Assert.That(body.GetRadialEdgeUses(firstRail).ToArray().Any(use => use.Face == roundFaces[reversed ? 1 : 0])).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(secondRail).ToArray().Any(use => use.Face == roundFaces[reversed ? 0 : 1])).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[6] == 1);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[5]).Within(5 * Tolerance);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(6d).Within(Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    /// <summary>Verifies that overlapping rolled and original bands are refused atomically in either caller order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_overlapping_band_before_editing_a_face(bool reversed)
    {
        var source = SplitBox(.6, bothStrips: false);
        var first = FindEdge(source, new(1.5, 0, 1));
        var second = FindEdge(source, new(1.5, .6, 1));
        var selected = reversed ? new[] { second, first } : [first, second];
        var native = await ReadReference("batch-beside-overlap");
        var a = source.GetEdge(first);
        var b = source.GetEdge(second);

        await Assert.That(source.TryPlanTangentRolloverBatch(selected, Radius, 1e-8, default, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, selected, Radius, out var body, out var faces))
            .IsEqualTo(native[0] == 1);
        await Assert.That(body).IsNull();
        await Assert.That(faces.Count).IsEqualTo(0);
        await Assert.That(source.GetEdge(first)).IsEqualTo(a);
        await Assert.That(source.GetEdge(second)).IsEqualTo(b);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(1.8).Within(Tolerance);
    }

    /// <summary>Verifies that an undecided curved guide uses sampling and a rail reaching an end cap cannot close the batch.</summary>
    [Test]
    public async Task Should_require_clearance_after_a_sampled_support_change()
    {
        var source = SampledTangentRolloverTests.CreateCurvedGuideFixture();
        var point = Math.Sqrt(2);
        BrepEdgeId[] selected = [FindEdge(source, new(point, point, 3)), FindEdge(source, new(point, point, 0))];
        var native = await ReadReference("batch-sampled-cap-contact");
        var cap = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Z == 3) &&
                source.GetFaceEdgeIds(id).All(edge => edge != selected[0]));
        var contactFrame = Frame3d.Identity.Translate(new(0, 0, 3));
        var rolledRail = new CircularArc3d(new(contactFrame, 2 - Radius), 0, Math.PI / 2).ToBSplineCurve();

        await Assert.That(source.TryPlanTangentRolloverBatch(selected, Radius, 1e-8, default, out var route)).IsTrue();
        await Assert.That(route[0].Sampled).IsTrue();
        await Assert.That(source.CertifyTangentRolloverRailClearance(cap, rolledRail, Tolerance)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, selected, Radius, out var body, out var faces))
            .IsEqualTo(native[0] == 1);
        await Assert.That(body).IsNull();
        await Assert.That(faces.Count).IsEqualTo(0);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(3 * Math.PI).Within(Tolerance);
    }

    private static Brep SplitBox(double width, bool bothStrips)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, width, 1);
        var top = CliffRolloverRailTests.FindTopUse(source, 0).Face;
        var divided = Split(source, top, .18, 1);
        if (!bothStrips)
            return divided;
        var bottom = Enumerable.Range(0, divided.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => divided.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Z == 0));
        return Split(divided, bottom, width - .18, 0);

        static Brep Split(Brep body, BrepFaceId support, double y, double z) =>
            (body.SplitFaceByCurves(support, [new LineSegment3d(new(0, y, z), new(3, y, z))]) ??
                throw new InvalidOperationException("The fixture needs a narrow tangent strip.")).Body;
    }

    private static async Task<double[]> ReadReference(string key) =>
        (await SolidCoreReference.ReadObservations("whole_tangent_rollover", "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

    private static BrepEdgeId FindEdge(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < Tolerance;
        });
}
