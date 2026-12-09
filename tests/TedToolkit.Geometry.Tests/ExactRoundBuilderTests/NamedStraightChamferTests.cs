using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.ExactRoundBuilderTests;

internal sealed class NamedStraightChamferTests
{
    /// <summary>Matches the native 3×1 box chamfer in both named support orders, including both rails and the centroid.</summary>
    [Test]
    [Arguments(0, 3d, 19d, 15.035087719298245, 9.97577276524645)]
    [Arguments(3, 1d, 17d, 15.036758563074352, 9.977443609022556)]
    public async Task Should_follow_the_named_first_support_when_chamfering_the_native_box(
        int firstSupport, double topRailY, double frontRailZ, double centroidY, double centroidZ)
    {
        // Both native 3×1 cases carry the same b2 as the linked trihedral corner fixture.
        const string fixture = "every-box-corner-three-edges-chamfer-2.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(before);

        if (!ExactRoundBuilder.TryInsertOpenChamfer(stock, new(1), new(firstSupport), ChamferSize.FromSetbacks(3, 1),
                out var edited, out var bevel))
            throw new InvalidOperationException("The native 3×1 box chamfer should fit in both support orders.");

        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        var portable = BrepConverter.ToRecordWithRadialUses(edited);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(result.Tolerance).IsEqualTo(stock.Tolerance);
        for (var i = 0; i < stock.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(portable.Faces[i])).IsEqualTo(JsonSerializer.Serialize(before.Faces[i]));

        var boundary = result.GetFaceEdgeIds(bevel);
        var topRail = boundary.Intersect(result.GetFaceEdgeIds(new(0))).Single();
        var frontRail = boundary.Intersect(result.GetFaceEdgeIds(new(3))).Single();
        foreach (var point in Endpoints(result, topRail))
        {
            await Assert.That(point.Y).IsEqualTo(topRailY).Within(1e-10);
            await Assert.That(point.Z).IsEqualTo(20d).Within(1e-10);
        }
        foreach (var point in Endpoints(result, frontRail))
        {
            await Assert.That(point.Y).IsEqualTo(0d).Within(1e-10);
            await Assert.That(point.Z).IsEqualTo(frontRailZ).Within(1e-10);
        }
        foreach (var edge in boundary)
            await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out _)).IsTrue();

        if (!result.TryGetMassProperties(1, default, out var mass))
            throw new InvalidOperationException("The rebuilt box should have measurable mass properties.");
        await Assert.That(mass.SurfaceArea).IsEqualTo(5163.491106406735).Within(1e-6);
        await Assert.That(mass.Volume).IsEqualTo(23940d).Within(1e-6);
        await Assert.That(mass.Centroid.X).IsEqualTo(20d).Within(5e-5);
        await Assert.That(mass.Centroid.Y).IsEqualTo(centroidY).Within(5e-5);
        await Assert.That(mass.Centroid.Z).IsEqualTo(centroidZ).Within(5e-5);
    }

    private static Point3d[] Endpoints(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        return [body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point];
    }
}
