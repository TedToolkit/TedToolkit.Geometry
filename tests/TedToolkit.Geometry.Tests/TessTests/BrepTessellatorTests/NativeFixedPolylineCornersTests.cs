using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedPolylineCornersTests
{
    /// <summary>Keeps the native near-pole wire corner and the requested stations in the active edge clock.</summary>
    [Test]
    [Arguments(0d, 2d, 3, 5)]
    [Arguments(.25, 1.75, 3, 5)]
    [Arguments(0d, 2d, 4, 5)]
    [Arguments(.25, .75, 3, 4)]
    public async Task Should_preserve_the_authored_wire_break(double minimum, double maximum, int segments, int expectedCount)
    {
        // E1 in SolidCraft's pyramid_past_a_near_pole display-plan test.
        var polyline = new PolylineRecord([new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)]);
        var wire = new BrepRecord(BrepRecord.CurrentVersion,
            [new(PointAt(minimum), null), new(PointAt(maximum), null)],
            [new(polyline, minimum, maximum, 0, 1, false, null)], [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
        wire.ValidateTopology(requireMatchingTrimParameters: true);

        var mesh = BrepTessellator.TessellateAll(wire, curvedEdgeSegments: segments);
        var indices = mesh.EdgeVertices.Single();
        await Assert.That(indices.Length).IsEqualTo(expectedCount);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(0);
        await Assert.That((mesh.TopologicalVertices[0], mesh.TopologicalVertices[1]))
            .IsEqualTo(((int?)indices[0], (int?)indices[^1]));

        var range = new ParameterInterval(minimum, maximum);
        var stations = Enumerable.Range(0, segments + 1).Select(i => range.Evaluate((double)i / segments));
        if (minimum < 1 && 1 < maximum)
            stations = stations.Append(1d);
        var samples = indices.Select(index => mesh.Vertices[index]).ToArray();
        await Assert.That(samples.SequenceEqual(stations.Distinct().Order().Select(PointAt))).IsTrue();
        var length = samples.Zip(samples.Skip(1)).Sum(span => new Vector3d(span.Second.X - span.First.X,
            span.Second.Y - span.First.Y, span.Second.Z - span.First.Z).Length);
        await Assert.That(length).IsEqualTo((maximum - minimum) * Math.Sqrt(2)).Within(1e-12);

        static Coordinate3 PointAt(double parameter) => new(1 - parameter, parameter <= 1 ? parameter : 2 - parameter, 0);
    }
}
