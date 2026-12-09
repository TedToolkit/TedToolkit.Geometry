using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TwoCylinderAxialRoundTests
{
    /// <summary>Rounds the pinned concave axial seam and holds the other seam and the two planar end supports.</summary>
    [Test]
    public async Task Should_round_the_pinned_axial_seam_between_two_cylinders()
    {
        const string stem = "237-fillet-concave-edge-between-two-cylinders";
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        var native = await File.ReadAllBytesAsync(Path.Combine(reference, stem + ".json"));
        var archive = await File.ReadAllBytesAsync(Path.Combine(reference, stem + ".bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(native)))
            .IsEqualTo("169FC1A30FFC8190215453D9B30DC60F27FAB7F0BA455C9F92920D6D3788CEAF");
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive)))
            .IsEqualTo("70B5A7FF90C7961707AA1E6C18CDC478CBE94DB830AD03D8435E437AE672098B");
        using var fixture = JsonDocument.Parse(native);
        using var gzip = new GZipStream(new MemoryStream(archive), CompressionMode.Decompress);
        using var bodies = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(bodies.RootElement.GetProperty("b2"));
        var before = JsonSerializer.Serialize(source);
        var calls = fixture.RootElement.GetProperty("calls");
        var parameters = calls[calls.GetArrayLength() - 1].GetProperty("params");
        var id = new BrepEdgeId(parameters.GetProperty("edges").GetProperty("picked")[0].GetProperty("index").GetInt32());
        var radius = parameters.GetProperty("sizes")[0].GetDouble();

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(id, radius)],
            out var rounded, out var made, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made.Length).IsEqualTo(1);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded!))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var expected = fixture.RootElement.GetProperty("rig").GetProperty("measured");
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((
            expected.GetProperty("faces").GetInt32(), expected.GetProperty("edges").GetInt32(), expected.GetProperty("vertices").GetInt32()));
        var prior = BrepConverter.ToKernel(source, validateTopology: true);
        for (var i = 0; i < prior.Vertices.Length; i++)
            await Assert.That(body.GetVertex(new(i)).Tolerance).IsEqualTo(prior.GetVertex(new(i)).Tolerance);
        for (var i = prior.Vertices.Length; i < body.Vertices.Length; i++)
            await Assert.That(body.GetVertex(new(i)).Tolerance).IsLessThanOrEqualTo(1e-8);
        var priorSeam = prior.GetEdge(new(0));
        var seam = body.GetEdge(new(0));
        await Assert.That((seam.StartVertex, seam.EndVertex, seam.Interval, seam.Tolerance))
            .IsEqualTo((priorSeam.StartVertex, priorSeam.EndVertex, priorSeam.Interval, priorSeam.Tolerance));
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Midpoint))
            .IsEqualTo(priorSeam.Curve.Evaluate(priorSeam.Interval.Midpoint));
        var priorRecord = BrepConverter.ToRecordWithRadialUses(prior);
        int[] walls = [0, 2];
        foreach (var wall in walls)
        {
            var beforeWall = priorRecord.Faces[wall];
            var afterWall = record.Faces[wall];
            await Assert.That(JsonSerializer.Serialize(afterWall.Surface)).IsEqualTo(JsonSerializer.Serialize(beforeWall.Surface));
            var priorTrim = priorRecord.Loops[beforeWall.Loops[0]].Trims.Single(trim => trim.Edge == 0);
            var afterTrim = record.Loops[afterWall.Loops[0]].Trims.Single(trim => trim.Edge == 0);
            await Assert.That(JsonSerializer.Serialize(afterTrim)).IsEqualTo(JsonSerializer.Serialize(priorTrim));
        }
        await AssertRetainedCapClocksAsync(priorRecord, record);
        await Assert.That(record.Faces[1].Plane).IsEqualTo(source.Faces[1].Plane);
        await Assert.That(record.Faces[3].Plane).IsEqualTo(source.Faces[3].Plane);
        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SolidCount).IsEqualTo(expected.GetProperty("body_count").GetInt32());
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected.GetProperty("area_mm2").GetDouble()).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(expected.GetProperty("volume_mm3").GetDouble()).Within(1e-5);
        await Assert.That(measured.SurfaceArea).IsEqualTo(3411.5114650902456).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(10889.773289948793).Within(1e-5);

        var roundFace = made[0];
        var label = record.Faces[roundFace.Index].SurfaceLabel as CylinderSurfaceRecord ??
            throw new InvalidOperationException("The new axial round is not a cylinder.");
        await Assert.That(label.Radius).IsEqualTo(radius);
        await Assert.That(label.Frame.Origin.X).IsEqualTo(22.874672843213688).Within(1e-8);
        await Assert.That(label.Frame.Origin.Y).IsEqualTo(3.4980685216522165).Within(1e-8);
        await AssertRoundSeamsAsync(body, roundFace);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static async Task AssertRetainedCapClocksAsync(BrepRecord prior, BrepRecord rounded)
    {
        (int Edge, bool MovesStart, double Contact)[] contacts =
        [
            (1, false, 85.01773197310395),
            (3, false, 85.01773197310395),
            (4, true, .07717350482707283),
            (5, true, 2.7702610177544744),
        ];
        foreach (var (id, movesStart, contact) in contacts)
        {
            var old = prior.Edges[id];
            var kept = rounded.Edges[id];
            await Assert.That(JsonSerializer.Serialize(kept.Curve)).IsEqualTo(JsonSerializer.Serialize(old.Curve));
            await Assert.That(JsonSerializer.Serialize(kept.CurveLabel)).IsEqualTo(JsonSerializer.Serialize(old.CurveLabel));
            await Assert.That(movesStart ? kept.Start : kept.End).IsEqualTo(contact).Within(1e-9);
            await Assert.That(movesStart ? kept.End : kept.Start).IsEqualTo(movesStart ? old.End : old.Start);
            for (var i = 0; i < prior.Faces.Length; i++)
            {
                var before = prior.Loops[prior.Faces[i].Loops[0]].Trims.SingleOrDefault(trim => trim.Edge == id);
                if (before is null)
                    continue;
                var after = rounded.Loops[rounded.Faces[i].Loops[0]].Trims.Single(trim => trim.Edge == id);
                await Assert.That(JsonSerializer.Serialize(after.ParameterCurve))
                    .IsEqualTo(JsonSerializer.Serialize(before.ParameterCurve));
                await Assert.That(after.ParameterInterval).IsEqualTo(new TrimIntervalRecord(kept.Start, kept.End));
            }
        }
    }

    private static async Task AssertRoundSeamsAsync(Brep body, BrepFaceId round)
    {
        var exterior = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region).IsExterior);
        var sides = exterior.Faces.ToArray().ToDictionary(use => use.Face);
        var seams = body.GetFaceEdgeIds(round);
        await Assert.That(seams.Length).IsEqualTo(4);
        var tangentRails = 0;
        double[] stations = [.25, .5, .75];
        foreach (var id in seams)
        {
            await Assert.That(body.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue();
            if (body.GetRadialEdgeUses(id).ToArray() is not [var a, var b])
                throw new InvalidOperationException($"Round seam {id.Index} must have two uses.");
            var adjacent = a.Face == round ? b.Face : a.Face;
            var tangent = body.GetFace(adjacent).SurfaceLabel is CylinderFaceLabel;
            if (tangent)
                tangentRails++;
            else
                await Assert.That(body.GetFace(adjacent).Plane).IsNotNull();
            var edge = body.GetEdge(id);
            foreach (var sample in stations)
            {
                var parameter = edge.Interval.Evaluate(sample);
                if (!body.TryGetEdgeUseFaceFrame(a, parameter, sides[a.Face], out var first) ||
                    !body.TryGetEdgeUseFaceFrame(b, parameter, sides[b.Face], out var second))
                    throw new InvalidOperationException($"Round seam {id.Index} has no face frame.");
                await Assert.That(first.Normal.Direction.Dot(second.Normal.Direction)).IsEqualTo(tangent ? 1 : 0).Within(1e-9);
            }
        }
        await Assert.That(tangentRails).IsEqualTo(2);
    }
}
