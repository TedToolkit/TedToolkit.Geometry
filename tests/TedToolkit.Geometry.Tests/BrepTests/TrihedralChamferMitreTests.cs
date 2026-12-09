using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TrihedralChamferMitreTests
{
    /// <summary>Joins the three archived box bevels at one mitre vertex under the ordinary open-edge chamfer entry.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(4e-6)]
    public async Task Should_join_the_native_box_corner_chamfers_at_one_mitre(double faceTolerance)
    {
        const string fixture = "every-box-corner-three-edges-chamfer-2.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var archived = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        var input = faceTolerance == 0 ? archived :
            archived with { Faces = archived.Faces.SetItem(0, archived.Faces[0] with { Tolerance = faceTolerance }) };
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        BrepEdgeId[] picks = [new(3), new(2), new(4)];

        if (!ExactRoundBuilder.TryInsertOpenChamfers(stock, picks, 2, out var edited, out var bevels))
            throw new InvalidOperationException("The archived trihedral chamfer should join at the common mitre.");

        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(saved);
        await Assert.That(bevels.Count).IsEqualTo(3);
        var record = BrepConverter.ToRecordWithRadialUses(edited);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((9, 21, 14));
        await Assert.That(result.Tolerance).IsEqualTo(stock.Tolerance);
        for (var i = 0; i < stock.Faces.Length; i++)
            await Assert.That(result.GetFace(new(i)).Tolerance).IsEqualTo(stock.GetFace(new(i)).Tolerance);
        await Assert.That(result.Edges.ToArray().All(edge => edge.Tolerance == 0)).IsTrue();
        await Assert.That(result.Vertices.ToArray().All(vertex => vertex.Tolerance == 0)).IsTrue();

        var expected = new Point3d(39, 29, 19);
        var mitre = new BrepVertexId(Enumerable.Range(0, result.Vertices.Length).Single(i =>
            result.GetVertex(new(i)).Point.OffsetFrom(expected).Length <= 1e-8));
        for (var i = 0; i < bevels.Count; i++)
        {
            var edges = result.GetFaceEdgeIds(bevels[i]);
            var next = result.GetFaceEdgeIds(bevels[(i + 1) % bevels.Count]);
            var seam = result.GetEdge(edges.Intersect(next).Single());
            await Assert.That(seam.StartVertex == mitre || seam.EndVertex == mitre).IsTrue();
            foreach (var edge in edges)
                await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out _)).IsTrue();
        }

        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(5087.8305191658).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(23826d).Within(1e-6);
        const double setback = 2;
        await Assert.That(measured.Volume).IsEqualTo(24000 - 45 * setback * setback + .75 * setback * setback * setback)
            .Within(1e-6);
    }
}
