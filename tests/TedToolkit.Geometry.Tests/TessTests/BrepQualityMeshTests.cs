using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepQualityMeshTests
{
    [Test]
    public async Task Should_apply_the_default_length_and_angle_to_a_welded_box()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 8, 6, 4));
        var specification = new BrepMeshSpecification(.01);
        var mesh = BrepTessellator.CreateMesh(record, specification, Math.Sqrt(116));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var quality = SurfaceTriangleShapingTests.Quality(mesh);
        var expected = (await ReadSolidCore())["quality-mesh-default"];
        await Assert.That(specification.MinimumAngleRadians).IsEqualTo(expected[0]).Within(1e-14);
        await Assert.That(measured.Area).IsEqualTo(expected[3]).Within(1e-9);
        await Assert.That(measured.Volume).IsEqualTo(expected[4]).Within(1e-9);
        await Assert.That(mesh.Triangles.Select(t => t.Face).Distinct().Count()).IsEqualTo((int)expected[5]);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo((int)expected[6]);
        await Assert.That(mesh.FaceShapingLimits.Length).IsEqualTo((int)expected[7]);
        await Assert.That(expected[8]).IsEqualTo(0);
        await Assert.That(measured.OpenEdges).IsEqualTo(0);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(2);
        await Assert.That(quality.MinimumAngle).IsGreaterThanOrEqualTo(expected[0] - 1e-9);

        // The maximum span can vary with the chosen CDT and model-space insertion order.
        var sideLimit = 1.5 * Math.Sqrt(116) / 5;
        await Assert.That(expected[1]).IsLessThanOrEqualTo(sideLimit + 1e-9);
        await Assert.That(quality.LongestSide).IsLessThanOrEqualTo(sideLimit + 1e-9);
    }

    [Test]
    public async Task Should_reject_invalid_mesh_specifications()
    {
        var native = await ReadSolidCore();
        foreach (var name in new[] { "invalid-chord", "invalid-size", "invalid-angle" })
            await Assert.That(native[$"quality-mesh-{name}"][0]).IsEqualTo(0);
        await Assert.That(() => new BrepMeshSpecification(0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new BrepMeshSpecification(.01, double.PositiveInfinity)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new BrepMeshSpecification(.01, minimumAngleRadians: 31 * Math.PI / 180))
            .Throws<ArgumentOutOfRangeException>();
        var upper = new BrepMeshSpecification(.01, minimumAngleRadians: Math.PI / 6);
        await Assert.That(upper.MinimumAngleRadians).IsEqualTo(BrepMeshSpecification.MaximumMinimumAngleRadians);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
