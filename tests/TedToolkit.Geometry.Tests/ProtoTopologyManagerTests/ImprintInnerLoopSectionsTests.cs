using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintInnerLoopSectionsTests
{
    private static readonly BrepFaceId Face = new(0);
    private const double Tolerance = 1e-5;

    /// <summary>Matches SolidCore's retained hole and extracted patch when the section begins and ends on the same hole.</summary>
    [Test]
    [Arguments(false, "forward")]
    [Arguments(true, "reverse")]
    public async Task Should_keep_the_clockwise_boundary_on_the_original_face(bool reverse, string direction)
    {
        var source = TrimmedFaceSilhouetteTests.HoledBowl();
        var first = WithAuthoredRadialUses(source);
        var second = Copy(source);
        Point3d[] corners = [new(.42, .45, 0), new(.3, .45, 0), new(.3, .55, 0), new(.42, .55, 0)];
        if (reverse)
            Array.Reverse(corners);
        var uv = Polyline(corners);
        var guide = LiftBowlPolyline(corners);
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var intersection = graph.RelateFaceIntersection(guide, Trace(first, uv), Trace(second, uv), Tolerance);
        var native = await CurvatureSampleReference.Read();
        await VerifyWinding(first, Face, native["face-uv-winding-holed-bowl"]);

        var result = graph.ImprintFaceSections(first, intersection.Edges.Span);

        await Assert.That(intersection.Edges.Length).IsEqualTo(1);
        var body = result.Body;
        var edge = result.Edges[(intersection.Edges.Span[0], false)];
        await VerifySplit(body, edge, native[$"inner-loop-section-hole-{direction}"]);
        await Assert.That(body.ClassifyFaceUv(Face, new(.35, .50)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(body.ClassifyFaceUv(new(1), new(.35, .50)).Location).IsEqualTo(BrepFacePointLocation.Interior);
        foreach (var face in new[] { Face, new BrepFaceId(1) })
            await Assert.That(body.ClassifyFaceUv(face, new(.5, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(body.GetFaceArea(Face) + body.GetFaceArea(new(1))).IsEqualTo(source.GetFaceArea(Face)).Within(1e-6);
        BrepConverter.ToRecordWithRadialUses(body).ValidateTopology();
    }

    /// <summary>Separates an inner loop made by a previous bidirectional section and checks the vertex-loop orientation convention.</summary>
    [Test]
    public async Task Should_turn_a_strut_and_a_second_section_into_two_face_boundaries()
    {
        var first = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new Bounds2d(0, -1, 2, 1));
        var second = Copy(first);
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var strut = new BSplineCurve(1, [new(.5, 0, 0), new(1.5, 0, 0)], [0, 0, 1, 1]);
        var hook = Polyline([new(.5, 0, 0), new(.5, .5, 0), new(1.5, .5, 0), new(1.5, 0, 0)]);
        var open = graph.RelateFaceIntersection(strut, Trace(first, strut), Trace(second, strut), Tolerance).Edges.Span[0];
        var around = graph.RelateFaceIntersection(hook, Trace(first, hook), Trace(second, hook), Tolerance).Edges.Span[0];
        var native = await CurvatureSampleReference.Read();

        var withVertices = graph.ImprintFaceSections(first, []).Body;
        await VerifyWinding(withVertices, Face, native["face-uv-winding-with-vertex-loops"]);
        await Assert.That(() => first.GetFaceLoopUvOrientation(Face, new(123))).Throws<ArgumentException>();
        await Assert.That(() => first.GetFaceLoopUvOrientation(Face, first.Faces[0].Loops[0], new(true)))
            .Throws<OperationCanceledException>();

        var withStrut = graph.ImprintFaceSections(first, [open]).Body;
        await Assert.That(withStrut.GetFaceLoopUvOrientation(Face, withStrut.Faces[0].Loops[1]))
            .IsEqualTo(BrepLoopOrientation.Undetermined);
        var result = graph.ImprintFaceSections(first, [open, around]);

        await VerifySplit(result.Body, result.Edges[(around, false)], native["inner-loop-section-interior-strut"]);
        await Assert.That(result.Body.GetFaceArea(new(1))).IsEqualTo(.5).Within(1e-12);
        await Assert.That(result.Body.GetFaceArea(Face)).IsEqualTo(3.5).Within(1e-12);
    }

    private static async Task VerifySplit(Brep body, BrepEdgeId section, double[] native)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        var uses = body.GetRadialEdgeUses(section).ToArray();
        await Assert.That(uses.Length).IsEqualTo((int)native[3]);
        await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        var offset = 4;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            var loops = (int)native[offset++];
            await Assert.That(body.GetFaceEdgeIds(face).Length).IsEqualTo((int)native[offset++]);
            await VerifyWinding(body, face, native.AsSpan(offset, loops).ToArray());
            offset += loops;
        }
        for (var e = 0; e < body.Edges.Length; e++)
        foreach (var use in body.GetRadialEdgeUses(new(e)).ToArray())
            await Assert.That(body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).Edge).IsEqualTo(new BrepEdgeId(e));
    }

    private static async Task VerifyWinding(Brep body, BrepFaceId id, double[] native)
    {
        var loops = body.GetFace(id).Loops.ToArray();
        await Assert.That(loops.Length).IsEqualTo(native.Length);
        for (var i = 0; i < loops.Length; i++)
        {
            var expected = native[i] > 0 ? BrepLoopOrientation.Counterclockwise :
                native[i] < 0 ? BrepLoopOrientation.Clockwise : BrepLoopOrientation.Undetermined;
            await Assert.That(body.GetFaceLoopUvOrientation(id, loops[i])).IsEqualTo(expected);
        }
    }

    private static BSplineCurve Polyline(Point3d[] corners) => new(1, corners, [0, 0, 1d / 3, 2d / 3, 1, 1]);

    private static BSplineCurve LiftBowlPolyline(Point3d[] corners)
    {
        var controls = new List<Point3d> { Map(corners[0]) };
        for (var i = 1; i < corners.Length; i++)
        {
            var a = corners[i - 1];
            var b = corners[i];
            controls.Add(new((a.X + b.X) / 2, (a.Y + b.Y) / 2, a.X * b.X + a.Y * b.Y));
            controls.Add(Map(b));
        }
        return new(2, controls.ToArray(), [0, 0, 0, 1d / 3, 1d / 3, 2d / 3, 2d / 3, 1, 1, 1]);

        static Point3d Map(Point3d uv) => new(uv.X, uv.Y, uv.X * uv.X + uv.Y * uv.Y);
    }

    private static Brep WithAuthoredRadialUses(Brep source) => new(source.Vertices.ToArray(), source.Edges.ToArray(),
        source.Loops.ToArray(), source.Faces.ToArray(), source.Shells.ToArray(), source.Regions.ToArray(),
        Enumerable.Range(0, source.Edges.Length).Select(id => source.GetRadialEdgeUses(new(id)).ToArray()).ToArray());

    private static Brep Copy(Brep source) => new(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(),
        source.Faces.ToArray(), source.Shells.ToArray(), source.Regions.ToArray());

    private static ProtoFaceTrace Trace(Brep body, BSplineCurve uv) => new(body, Face, new(body.GetFace(Face).Surface, uv));
}
