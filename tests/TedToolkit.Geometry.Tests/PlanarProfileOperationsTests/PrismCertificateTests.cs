using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class PrismCertificateTests
{
    private static readonly FrameRecord XY = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Transform3d Moved = Transform3d.Identity.Translate(new(30, 20, 10));
    private static readonly Transform3d Tilted = Transform3d.Identity.Rotate(new(1, 2, 3), .7).Translate(new(30, 20, 10));

    [Test]
    [Arguments("cylinder")]
    [Arguments("origin-far")]
    [Arguments("origin-unresolvable")]
    [Arguments("too-wide")]
    [Arguments("box")]
    [Arguments("ring")]
    [Arguments("drilled")]
    [Arguments("displaced-wall")]
    [Arguments("short-wall")]
    [Arguments("tapered")]
    [Arguments("concave")]
    [Arguments("tilted-axis")]
    [Arguments("tilted-prism")]
    public async Task Should_certify_sections_only_for_proved_caps_and_spanning_walls(string name)
    {
        var offset = name switch { "origin-far" => 1e4, "origin-unresolvable" => 1e20, _ => 0 };
        var (body, frame) = name switch
        {
            "cylinder" or "origin-far" or "origin-unresolvable" =>
                (Cylinder(), XY with { Origin = new(offset, offset, 7) }),
            "too-wide" => (BrepPrimitives.CreateBox(default, 1000, 1000, 1000), XY),
            "box" => (BrepPrimitives.CreateBox(FrameConverter.ToKernel(XY with { Origin = new(1, -2, 3) }), 8, 4, 12), XY),
            "ring" => (Ring(), XY),
            "displaced-wall" => (ChangeCylinderWall(1, 1000), XY),
            "short-wall" => (ChangeCylinderWall(.5, -1.5), XY),
            "tapered" => (Tapered(), XY),
            "concave" => (Concave(), XY),
            "tilted-axis" => (Drilled(6).Transform(Tilted), XY),
            "tilted-prism" => (Drilled(6).Transform(Tilted), FrameConverter.ToRecord(TiltedFrame())),
            _ => (Drilled(6), XY),
        };
        var native = (await CurvatureSampleReference.Read())[$"prism-section-{name}"];
        if (native[0] == 0)
        {
            await Assert.That(body.TryGetPrismSection(FrameConverter.ToKernel(frame), out _)).IsFalse();
            return;
        }

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(body)))!;
        var section = PlanarProfileOperations.GetPrismSection(record, frame);
        await Assert.That(section).IsNotNull();
        var result = section!;
        await Near(result.LowerLevel, native[1], 5e-10);
        await Near(result.UpperLevel, native[2], 5e-10);
        var region = PlanarProfileConverter.ToKernel(result.Region);
        await Near(region.GetSignedArea().Value, native[3], 5e-7);
        await Assert.That(region.Holes.Length).IsEqualTo((int)native[4]);
        await Assert.That(region.Outer.Segments.All(s => s is ProfileArc)).IsEqualTo(native[5] == 1);
        if (region.Outer.Segments[0] is ProfileArc arc)
        {
            await Near(arc.Center.X, native[9], 4e-9);
            await Near(arc.Center.Y, native[10], 4e-9);
            await Near(arc.Radius, native[11], 4e-9);
        }
        await Assert.That(region.Outer.IsClosed(result.Tolerance)).IsTrue();
        foreach (var hole in region.Holes)
        {
            await Assert.That(hole.IsClosed(result.Tolerance)).IsTrue();
            await Assert.That(hole.GetSignedArea().Value).IsLessThan(0);
        }
        await Assert.That(result.Tolerance).IsGreaterThan(0);
        await Near(result.Tolerance, native[6], 6e-9);
        var volume = (native[7] + native[8]) / 2;
        await Assert.That(result.Volume.Lower).IsLessThan(volume);
        await Assert.That(result.Volume.Upper).IsGreaterThan(volume);
        await Assert.That(result.Volume.Upper - result.Volume.Lower).IsLessThanOrEqualTo(.001);
        await Near(body.GetVolume(1e-8), volume, 1e-6);
    }

    [Test]
    [Arguments("drilled-twin")]
    [Arguments("wider-hole")]
    [Arguments("moved")]
    [Arguments("tilted-twin")]
    [Arguments("different-axis")]
    [Arguments("cylinder-seam")]
    [Arguments("inconclusive")]
    public async Task Should_distinguish_equal_different_and_unproved_prisms(string name)
    {
        var first = Drilled(6);
        var (a, b) = name switch
        {
            "wider-hole" => (first, Drilled(6.0001)),
            "moved" => (first, first.Transform(Moved)),
            "tilted-twin" => (first.Transform(Tilted), Drilled(6).Transform(Tilted)),
            "different-axis" => (first, first.Transform(Tilted)),
            "cylinder-seam" => (Cylinder(), BrepPrimitives.CreateCompoundProfilePrism(
                [new(new([new ProfileArc(new(50, 50), 5, .47, Math.Tau)]), [])], default, -3, 3)),
            "inconclusive" => (Cylinder(), Tapered()),
            _ => (first, Drilled(6)),
        };
        var reference = (await CurvatureSampleReference.Read())[$"prism-equivalent-{name}"][0];
        var equivalent = PlanarProfileOperations.AreEquivalentPrisms(BrepConverter.ToRecord(a), BrepConverter.ToRecord(b));
        await Assert.That(equivalent.HasValue ? equivalent.Value ? 1 : 0 : -1).IsEqualTo((int)reference);
    }

    [Test]
    public async Task Should_refuse_a_sheet_and_honor_cancellation_before_proof()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(default, 2, 3);
        await Assert.That(sheet.TryGetPrismSection(default, out _)).IsFalse();
        await Assert.That(sheet.IsEquivalentPrism(sheet)).IsNull();
        await Assert.That(() => sheet.TryGetPrismSection(default, out _, new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => sheet.IsEquivalentPrism(sheet, new(true))).Throws<OperationCanceledException>();
    }

    private static Brep Cylinder() =>
        BrepPrimitives.CreateCylinder(FrameConverter.ToKernel(XY with { Origin = new(50, 50, -3) }), 5, 6);

    private static Brep Tapered() => BrepPrimitives.CreateCone(default, 5, 4, 6);

    private static Brep ChangeCylinderWall(double scale, double offset)
    {
        var body = Cylinder();
        var faces = body.Faces.ToArray();
        var wall = Array.FindIndex(faces, face => face.SurfaceLabel is CylinderFaceLabel);
        var source = faces[wall];
        var shifted = source.Surface.Transform(Transform3d.Identity.Scale(new(1, 1, scale)).Translate(new(0, 0, offset)));
        faces[wall] = new(shifted, source.Loops.ToArray(), source.FirstSideIsReversed, surfaceLabel: source.SurfaceLabel);
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray());
    }

    private static Brep Drilled(double radius) => BrepPrimitives.CreateProfilePrism(
        new(Polygon([new(0, 0), new(20, 0), new(20, 20), new(0, 20)]),
            [new([new ProfileArc(new(10, 10), radius, 0, -Math.Tau)])]), default, 0, 10);

    private static Brep Ring() => BrepPrimitives.CreateCompoundProfilePrism(
        [new(new([new ProfileArc(default, 8, 0, Math.Tau)]),
            [new([new ProfileArc(new(.5, -.4), 3, .37, -Math.Tau)])])], default, -2, 4);

    private static Brep Concave() => BrepPrimitives.CreateProfilePrism(
        new(Polygon([new(0, 0), new(5, 0), new(5, 2), new(2, 2), new(2, 5), new(0, 5)]), []), default, 0, 2);

    private static PlanarProfileLoop Polygon(Point2d[] points) =>
        new([.. Enumerable.Range(0, points.Length).Select(i => new ProfileLine(points[i], points[(i + 1) % points.Length]))]);

    private static Frame3d TiltedFrame()
    {
        if (!Frame3d.TryCreate(Tilted.Origin, Tilted.XAxis, Tilted.YAxis, out var frame))
            throw new InvalidOperationException();
        return frame;
    }

    private static async Task Near(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThan(tolerance);
}
