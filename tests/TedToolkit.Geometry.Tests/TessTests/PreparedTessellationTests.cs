using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PreparedTessellationTests
{
    private const string Fixture = "prepared_geometry";
    private const string EnvironmentVariable = "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE";

    /// <summary>Evaluates the same welded plan twice and places it without recalculating its connectivity.</summary>
    [Test]
    public async Task Should_reuse_shared_edges_and_surface_samples_for_multiple_mesh_placements()
    {
        var (input, native) = await SolidCoreReference.ReadRecord(Fixture, EnvironmentVariable, "cylinder-input");
        var source = BrepConverter.FromSolidCoreRecord(input);
        var options = new BrepTessellationOptions(.02, maximumEdgeLength: .75)
        {
            RefineSurfaceInterior = true,
            IncludeCornerNormals = true,
        };
        var direct = BrepTessellator.Tessellate(source, options);
        var plan = BrepTessellator.Prepare(source, options);
        var initial = plan.Evaluate();
        await Assert.That(initial.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(initial.CornerNormals.SequenceEqual(direct.CornerNormals)).IsTrue();
        await Assert.That(initial.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(plan.Evaluate().Vertices.SequenceEqual(initial.Vertices)).IsTrue();
        await Assert.That(plan.VertexCount).IsEqualTo(initial.Vertices.Length);
        await Assert.That(plan.FixedVertexCount).IsGreaterThanOrEqualTo(initial.EdgeVertices.SelectMany(edge => edge).Distinct().Count());
        await Assert.That(plan.FixedVertexCount).IsLessThan(plan.VertexCount);
        await Assert.That(plan.GetFacesWithTriangles().SequenceEqual(native["mesh"][2..].Select(value => value == 1))).IsTrue();
        await Assert.That(initial.IsManifoldSolid()).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(initial);
        await Assert.That(measures.Area).IsEqualTo(native["mesh"][0]).Within(.5);
        await Assert.That(measures.Volume).IsEqualTo(native["mesh"][1]).Within(.5);

        var edges = new List<int>();
        foreach (var incident in initial.EdgeFaces)
        {
            edges.Add(incident.Length);
            edges.AddRange(incident.Order());
        }
        await Assert.That(edges.SequenceEqual(native["edges"].Select(value => (int)value))).IsTrue();

        var turn = Transform3d.Identity.Rotate(new(0, 0, 1), .6);
        var translate = Transform3d.Identity.Translate(new(5, -2, 7));
        var placed = plan.TransformRigid(turn).TransformRigid(translate);
        var placedMesh = placed.Evaluate();
        var expected = initial.TransformRigid(turn.Then(translate));
        await Assert.That(placedMesh.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        await Assert.That(placedMesh.CornerNormals.SequenceEqual(expected.CornerNormals)).IsTrue();
        await Assert.That(placed.Triangles == plan.Triangles && placed.EdgeVertices == plan.EdgeVertices).IsTrue();
        await Assert.That(placed.GetCornerParameters(0)).IsEqualTo(plan.GetCornerParameters(0));
        await Assert.That(plan.Evaluate().Vertices.SequenceEqual(initial.Vertices)).IsTrue();
        await Assert.That(() => plan.GetCornerParameters(-1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => plan.Evaluate(new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Preserves indexed refusals and covers the remaining faces on every evaluation.</summary>
    [Test]
    public async Task Should_keep_face_refusals_in_a_partial_plan()
    {
        var (input, _) = await SolidCoreReference.ReadRecord(Fixture, EnvironmentVariable, "cylinder-input");
        var source = BrepConverter.FromSolidCoreRecord(input);
        var missing = source.Faces[1] with { Plane = null, Surface = null, SurfaceLabel = null };
        source = source with { Faces = source.Faces.SetItem(1, missing) };
        var options = new BrepTessellationOptions(.02);
        var plan = BrepTessellator.PrepareAvailable(source, options);
        var mesh = plan.Evaluate();
        await Assert.That(mesh.UnmeshedFaces.Select(face => face.Face).SequenceEqual([1])).IsTrue();
        await Assert.That(plan.GetFacesWithTriangles().SequenceEqual([true, false, true])).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(BrepTessellator.TessellateAvailable(source, options).Triangles)).IsTrue();
    }
}
