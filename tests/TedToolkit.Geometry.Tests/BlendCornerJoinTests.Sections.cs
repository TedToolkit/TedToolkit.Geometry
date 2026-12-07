using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class BlendCornerJoinTests
{
    private const double SectionTolerance = 2e-9;

    [Test]
    [Arguments("section-convex-near", .00115, true, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-convex", .35, true, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-curved", .35, true, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-concave", .00114, false, BrepBlendSectionKind.CircularRound)]
    [Arguments("section-chamfer", .00115, true, BrepBlendSectionKind.StraightChamfer)]
    public async Task Should_match_the_shared_edge_and_keep_the_neighbor_contacts(string key, double degrees, bool convex,
        BrepBlendSectionKind kind)
    {
        var native = (await ReadReference())[key];
        var curved = key == "section-curved";
        var (source, joint, one, two) = MakePlate(degrees, convex, curved: curved);
        var json = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source));
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!);
        var origin = body.GetVertex(joint).Point;
        var first = OrientOffsets(body, one, origin, new(50, -1, 1), 1, 1);
        var second = OrientOffsets(body, two, origin, new(50, -1, 1), 1, 1);
        await Assert.That(body.TryCreateBlendJoinSection(joint, first, second, kind, out var join)).IsTrue();

        var section = join!.Section;
        await AssertClose(section.Origin, origin);
        await Assert.That(Math.Abs(section.PlaneNormal.X)).IsEqualTo(1).Within(1e-14);
        await AssertClose(section.Contacts.OffsetCenter, new(50, -1, 1));
        await VerifyContacts(body, first, section.Contacts);
        await VerifyContacts(body, second, join.NeighborContacts);
        var neighborCenter = join.NeighborContacts.OffsetCenter;
        await Assert.That(neighborCenter.OffsetFrom(origin).Dot(section.PlaneNormal)).IsEqualTo(0).Within(SectionTolerance);
        if (curved)
        {
            await Assert.That(join.NeighborContacts.First.Point.X).IsGreaterThan(50);
            await AssertClose(join.NeighborContacts.Second.Point, new(50, neighborCenter.Y, 2));
        }
        else
        {
            var (sine, cosine) = Math.SinCos((convex ? -degrees : degrees) * (Math.PI / 180));
            await AssertClose(neighborCenter, new(50, -1 / cosine, 1));
            await AssertClose(join.NeighborContacts.First.Point, neighborCenter.Along(new(sine, -cosine, 0), -1));
            await AssertClose(join.NeighborContacts.Second.Point, new(50, -1 / cosine, 2));
        }

        var edge = body.GetEdge(first.Edge);
        var at = edge.StartVertex == joint ? edge.Interval.Min : edge.Interval.Max;
        await Assert.That(body.TryCreateBlendEdgeSection(first, at, kind, out var station)).IsTrue();
        await AssertClose(station!.Contacts.OffsetCenter, section.Contacts.OffsetCenter);
        await Assert.That(section.Curve.Degree).IsEqualTo(kind == BrepBlendSectionKind.CircularRound ? 2 : 1);
        for (var i = 0; i < native.Length / 3; i++)
        {
            var parameter = (double)i / (native.Length / 3 - 1);
            var expected = new Point3d(native[3 * i], native[3 * i + 1], native[3 * i + 2]);
            await AssertClose(section.Curve.Evaluate(parameter), expected);
            await AssertClose(station.Curve.Evaluate(parameter), expected);
        }
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    [Test]
    public async Task Should_compute_an_unequal_chamfer_at_an_interior_station_and_reject_wrong_supports()
    {
        const BrepBlendSectionKind chamfer = BrepBlendSectionKind.StraightChamfer;
        var (body, joint, one, two) = MakePlate(.35, true);
        var edge = body.GetEdge(one.Edge);
        var t = edge.Interval.Evaluate(.5);
        var origin = edge.Curve.EvaluateJet(t, SplineKnotSide.Right).Position;
        var center = new Point3d(origin.X, -.6, 1.75);
        var offsets = OrientOffsets(body, one, origin, center, .6, .25);
        await Assert.That(body.TryCreateBlendEdgeSection(offsets, t, chamfer, out var created)).IsTrue();
        await AssertClose(created!.Contacts.OffsetCenter, center);
        await VerifyContacts(body, offsets, created.Contacts);
        await AssertClose(created.Curve.Evaluate(0), new(origin.X, 0, 1.75));
        await AssertClose(created.Curve.Evaluate(1), new(origin.X, -.6, 2));
        await AssertClose(created.Curve.Evaluate(.25), new(origin.X, -.15, 1.8125));

        var swapped = new BrepBlendEdgeOffsets(offsets.Edge, offsets.SecondFace, offsets.SecondOffset,
            offsets.FirstFace, offsets.FirstOffset);
        await Assert.That(body.TryCreateBlendEdgeSection(swapped, t, chamfer, out var reverse)).IsTrue();
        await AssertClose(reverse!.Curve.Evaluate(.75), created.Curve.Evaluate(.25));
        await Assert.That(body.TryCreateBlendEdgeSection(offsets, t, BrepBlendSectionKind.CircularRound, out _)).IsFalse();
        await Assert.That(body.TryCreateBlendEdgeSection(offsets with { SecondFace = offsets.FirstFace }, t, chamfer, out _)).IsFalse();
        var far = edge.StartVertex == joint ? edge.EndVertex!.Value : edge.StartVertex!.Value;
        await Assert.That(body.TryCreateBlendJoinSection(far, offsets, two, chamfer, out _)).IsFalse();
    }

    private static BrepBlendEdgeOffsets OrientOffsets(Brep body, BrepBlendEdgeOffsets edge, Point3d origin, Point3d center,
        double wallOffset, double capOffset)
    {
        var uses = body.GetRadialEdgeUses(edge.Edge);
        var modelEdge = body.GetEdge(edge.Edge);
        var t = modelEdge.Interval.Midpoint;
        var a = Read(uses[0]);
        var b = Read(uses[1]);
        return a.IsWall ? new(edge.Edge, uses[0].Face, a.Offset, uses[1].Face, b.Offset) :
            new(edge.Edge, uses[1].Face, b.Offset, uses[0].Face, a.Offset);

        (double Offset, bool IsWall) Read(BrepEdgeUseReference occurrence)
        {
            if (!body.TryGetEdgeUseBinormal(occurrence, t, new(occurrence.Face, false), out var frame))
                throw new InvalidOperationException("The plate boundary must have a regular frame.");
            var isWall = Math.Abs(frame.FaceNormal.Z) < .5;
            return (Math.CopySign(isWall ? wallOffset : capOffset, center.OffsetFrom(origin).Dot(frame.FaceNormal)), isWall);
        }
    }

    private static async Task VerifyContacts(Brep body, BrepBlendEdgeOffsets offsets, BrepBlendSectionContacts contacts)
    {
        await VerifyContact(offsets.FirstFace, offsets.FirstOffset, contacts.First);
        await VerifyContact(offsets.SecondFace, offsets.SecondOffset, contacts.Second);

        async Task VerifyContact(BrepFaceId faceId, double offset, BrepBlendSectionContact contact)
        {
            await Assert.That(contact.Face).IsEqualTo(faceId);
            var face = body.GetFace(faceId);
            var uv = contact.Parameters;
            var support = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0);
            var (point, du, dv) = support is not null
                ? (support.Evaluate(uv.X, uv.Y), support.AxisU, support.AxisV)
                : face.NurbsForm.EvaluateWithDerivatives(uv.X, uv.Y);
            await AssertClose(point, contact.Point);
            await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
            await AssertClose(contact.Point.Along(normal, offset), contacts.OffsetCenter);
        }
    }

    private static async Task AssertClose(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(SectionTolerance).Because($"{actual} vs {expected}");
}
