using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeSphereSeamTests
{
    /// <summary>Closes the authored whole sphere while retaining both uses of every meridian sample.</summary>
    [Test]
    public async Task Should_fill_the_native_sphere_with_a_retraced_meridian()
    {
        var record = await ReadSphere();
        var options = new BrepTessellationOptions(.02, maximumEdgeLength: .45);
        var direct = BrepTessellator.TessellateAll(record, options);
        var prepared = BrepTessellator.Prepare(record, options, includeOpenGeometry: true).Evaluate();

        await Assert.That(direct.Triangles.Length).IsGreaterThan(0);
        await Assert.That(direct.Triangles.SequenceEqual(prepared.Triangles)).IsTrue();
        await Assert.That(direct.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(direct.EdgeVertices[0].SequenceEqual(prepared.EdgeVertices[0])).IsTrue();
        await AssertClosedSphere(direct);
    }

    /// <summary>Closes the whole sphere without increasing or moving the uniform meridian samples.</summary>
    [Test]
    [Arguments(127)]
    [Arguments(128)]
    public async Task Should_fill_the_native_sphere_with_held_uniform_meridian_samples(int segments)
    {
        var record = await ReadSphere();
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);
        var edge = BrepConverter.ToKernel(record).GetEdge(new(0));
        var meridian = mesh.EdgeVertices.Single();
        await Assert.That(meridian.Length).IsEqualTo(segments + 1);
        await Assert.That(meridian.Distinct().Count()).IsEqualTo(segments + 1);
        var deviation = 0d;
        for (var i = 0; i < meridian.Length; i++)
        {
            var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(i / (double)segments),
                i == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
            var held = mesh.Vertices[meridian[i]];
            deviation = Math.Max(deviation, expected.OffsetFrom(new Point3d(held.X, held.Y, held.Z)).Length);
        }
        await Assert.That(deviation).IsLessThanOrEqualTo(1e-10);
        await AssertClosedSphere(mesh);
    }

    private static async Task AssertClosedSphere(BrepMesh mesh)
    {
        var sides = new Dictionary<(int Low, int High), (int Count, int Direction)>();
        var vertices = new HashSet<int>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B);
            Add(triangle.B, triangle.C);
            Add(triangle.C, triangle.A);
        }

        var seam = mesh.EdgeVertices.Single();
        await Assert.That(seam.Length).IsGreaterThan(2);
        await Assert.That(seam.Zip(seam.Skip(1), Side).All(side => sides.GetValueOrDefault(side) == (2, 0))).IsTrue();
        await Assert.That(sides.Values.All(side => side == (2, 0))).IsTrue();
        await Assert.That(vertices.Count - sides.Count + mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(32 * Math.PI / 3).Within(.6);

        void Add(int a, int b)
        {
            vertices.Add(a);
            vertices.Add(b);
            var side = Side(a, b);
            var prior = sides.GetValueOrDefault(side);
            sides[side] = (prior.Count + 1, prior.Direction + (a < b ? 1 : -1));
        }

        static (int Low, int High) Side(int a, int b) => a < b ? (a, b) : (b, a);
    }

    /// <summary>Refuses a whole sphere when its mesh is restricted to a single spatial meridian.</summary>
    [Test]
    public async Task Should_respect_a_zero_interior_budget_for_the_native_sphere()
    {
        var record = await ReadSphere();
        var options = new BrepTessellationOptions(.02, maximumEdgeLength: .45) { MaximumInteriorPointsPerFace = 0 };
        await Assert.That(() => BrepTessellator.TessellateAll(record, options)).Throws<NotSupportedException>();
    }

    private static async Task<BrepRecord> ReadSphere()
    {
        var (sphere, _) = await SolidCoreReference.ReadRecord("native_geometry_import",
            "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "sphere-body");
        var record = BrepConverter.FromSolidCoreRecord(sphere);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
