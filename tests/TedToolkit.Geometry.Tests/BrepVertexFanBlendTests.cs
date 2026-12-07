using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepVertexFanBlendTests
{
    [Test]
    [Arguments("lower", false, false)]
    [Arguments("upper", false, false)]
    [Arguments("both", true, false)]
    [Arguments("both", false, false)]
    [Arguments("lower", false, true)]
    [Arguments("upper", false, true)]
    [Arguments("both", false, true)]
    [Arguments("both", true, true)]
    public async Task Should_blend_each_vertex_fan_and_match_native_solid_geometry(string name, bool reverseSelection, bool round)
    {
        var native = await ReadNative(round);
        var expected = native[name];
        var body = await ReadBody();
        var ids = AxisEdges(body, name);
        if (reverseSelection)
            Array.Reverse(ids);

        Brep? output;
        IReadOnlyList<BrepFaceId> faces;
        bool accepted;
        if (ids.Length == 1)
        {
            accepted = round
                ? ExactRoundBuilder.TryInsertOpenRound(body, ids[0], expected[1], out output, out var face)
                : ExactRoundBuilder.TryInsertOpenChamfer(body, ids[0], expected[1], out output, out face);
            faces = accepted ? [face] : [];
        }
        else
            accepted = round
                ? ExactRoundBuilder.TryInsertOpenRounds(body, ids, expected[1], out output, out faces)
                : ExactRoundBuilder.TryInsertOpenChamfers(body, ids, expected[1], out output, out faces);

        await Assert.That(accepted).IsEqualTo(expected[0] == 1).Because(name);
        var solid = output ?? throw new InvalidOperationException("The chamfer did not produce a solid.");
        await Assert.That(faces.Count).IsEqualTo(ids.Length);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckTopology()).IsEmpty();
        await Assert.That(solid.Vertices.Length).IsEqualTo((int)expected[4]);
        await Assert.That(solid.Edges.Length).IsEqualTo((int)expected[5]);
        await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[6]);
        await Assert.That(solid.GetVolume()).IsEqualTo(expected[7]).Within(1e-7);
        await Assert.That(solid.GetSurfaceArea(relativeTolerance: 1e-10)).IsEqualTo(expected[8]).Within(1e-7);
        await CheckOrigin(solid, expected[2..4]);

        for (var i = 0; i < ids.Length; i++)
        {
            var edge = body.GetEdge(ids[i]);
            var face = solid.GetFace(faces[i]);
            if (round)
                await Assert.That((face.SurfaceLabel as CylinderFaceLabel)?.Radius).IsEqualTo(expected[1]);
            var expectedZ = edge.Curve.Evaluate(edge.Interval.Midpoint).Z;
            var bounds = face.Surface.ActiveSurfaceBounds;
            var mid = face.Surface.Evaluate(bounds.U.Midpoint, bounds.V.Midpoint);
            await Assert.That(mid.Z).IsEqualTo(expectedZ).Within(1e-12);
            var extent = round ? expected[1] * (2 - Math.Sqrt(2)) : expected[1];
            await Assert.That(Math.Abs(mid.X) + Math.Abs(mid.Y)).IsEqualTo(extent).Within(1e-12);
        }

        var record = BrepConverter.ToRecord(solid);
        var readback = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var restored = BrepConverter.ToKernel(readback, validateTopology: true);
        await Assert.That(restored.GetVolume()).IsEqualTo(expected[7]).Within(1e-7);
        await CheckOrigin(restored, expected[2..4]);
        var mesh = BrepTessellator.Tessellate(readback, new BrepTessellationOptions(.02));
        var meshTopology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(meshTopology.OpenEdges).IsEqualTo(0);
        await Assert.That(meshTopology.InvalidEdges).IsEqualTo(0);
        await CheckOrigin(body, native["refused"][2..4]);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_leave_the_original_fan_joined_after_a_failed_or_repeated_edit(bool round)
    {
        var native = await ReadNative(round);
        var body = await ReadBody();
        var edges = AxisEdges(body, "both");
        var before = JsonSerializer.Serialize(BrepConverter.ToRecord(body));
        foreach (var name in new[] { "refused", "refused-repeat" })
        {
            var expected = native[name];
            var accepted = round
                ? ExactRoundBuilder.TryInsertOpenRounds(body, edges, expected[1], out var output, out var faces)
                : ExactRoundBuilder.TryInsertOpenChamfers(body, edges, expected[1], out output, out faces);
            await Assert.That(accepted).IsEqualTo(expected[0] == 1);
            await Assert.That(output is null && faces.Count == 0).IsTrue();
            await CheckOrigin(body, expected[2..4]);
            await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[4]);
            await Assert.That(body.Edges.Length).IsEqualTo((int)expected[5]);
            await Assert.That(body.Faces.Length).IsEqualTo((int)expected[6]);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(before);
        }
    }

    private static async Task<Brep> ReadBody()
    {
        var (source, _) = await SolidCoreReference.ReadRecord("vertex_fans", "TEDTOOLKIT_VERTEX_FANS_REFERENCE", "opposite-octants-record");
        return BrepConverter.ToKernel(SolidCoreBrepReference.Read(source), validateTopology: true);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative(bool round) => round
        ? SolidCoreReference.ReadObservations("vertex_fan_rounds", "TEDTOOLKIT_VERTEX_FAN_ROUNDS_REFERENCE")
        : SolidCoreReference.ReadObservations("vertex_fan_blends", "TEDTOOLKIT_VERTEX_FAN_BLENDS_REFERENCE");

    private static BrepEdgeId[] AxisEdges(Brep body, string name)
    {
        var ids = new List<BrepEdgeId>(2);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.GetEdge(new(i));
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                continue;
            var a = body.GetVertex(start).Point;
            var b = body.GetVertex(end).Point;
            if (a.X == 0 && a.Y == 0 && b.X == 0 && b.Y == 0 && a.Z != b.Z &&
                (name == "both" || (a.Z + b.Z > 0) == (name == "upper")))
                ids.Add(new(i));
        }
        return ids.ToArray();
    }

    private static async Task CheckOrigin(Brep body, double[] expected)
    {
        var origin = new HashSet<BrepVertexId>();
        for (var i = 0; i < body.Vertices.Length; i++)
            if (body.GetVertex(new(i)).Point == default)
                origin.Add(new(i));
        var degree = 0;
        foreach (var edge in body.Edges.ToArray())
            if (edge.StartVertex is { } first && origin.Contains(first) || edge.EndVertex is { } last && origin.Contains(last))
                degree++;
        await Assert.That(origin.Count).IsEqualTo((int)expected[0]);
        await Assert.That(degree).IsEqualTo((int)expected[1]);
    }
}
