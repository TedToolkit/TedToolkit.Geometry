using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class VariableRoundIntoCylinderTests
{
    /// <summary>Rounds the archived back edge with a growing law and closes the new cone against the existing cylinder.</summary>
    [Test]
    public async Task Should_continue_a_linear_radius_law_into_the_existing_cylinder()
    {
        const string fixture = "012-variable-into-rounded-corner.bodies.json.gz";
        const double tolerance = 1e-7;
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("0BA2107E027562493B9C20A5EFFECF47DB924485D15DDD6D8BD340C000BD1449");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b7"));
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var edge = new BrepEdgeId(10);
        var start = new Point3d(0, 40, 20);
        await Assert.That(stock.GetVertex(stock.GetEdge(edge).EndVertex!.Value).Point).IsEqualTo(start);

        var record = BrepOperations.RoundEdgeWithRadiusLaw(source, edge, start, new(1, [1, 5], [0, 0, 1, 1]), tolerance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((8, 18, 12));
        var seamCount = 0;
        for (var i = 0; i < rounded.Edges.Length; i++)
        {
            var uses = rounded.GetRadialEdgeUses(new(i));
            var first = rounded.GetFace(uses[0].Face).SurfaceLabel;
            var last = rounded.GetFace(uses[1].Face).SurfaceLabel;
            if ((first, last) is (ConeFaceLabel, CylinderFaceLabel) or (CylinderFaceLabel, ConeFaceLabel))
                seamCount++;
        }
        await Assert.That(seamCount).IsEqualTo(1);
        var measures = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measures.SurfaceArea).IsEqualTo(8665.947903809696).Within(.003);
        await Assert.That(measures.Volume).IsEqualTo(47755.12587364785).Within(.0002);

        var nonlinearLaw = new SplineRadiusLaw(1, [1, 5], [0, 0, 1, 1], [1, 2]);
        await Assert.That(() => BrepOperations.RoundEdgeWithRadiusLaw(source, edge, start, nonlinearLaw, tolerance))
            .Throws<InvalidOperationException>();
    }
}
