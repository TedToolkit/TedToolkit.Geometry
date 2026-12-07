using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tess;

public sealed partial record BrepMesh
{
    /// <summary>Copies this mesh's oriented triangles to a faceted STEP body.</summary>
    /// <param name="isClosed">The declared closure of the triangle shell.</param>
    /// <param name="name">The name of the faceted body.</param>
    /// <returns>A shell in triangle order with the same vertex indices and positions.</returns>
    /// <remarks>The STEP writer checks closure after welding when closed output is requested.</remarks>
    /// <exception cref="ArgumentNullException">The body name is null.</exception>
    public StepFacetedBody ToStepFacetedBody(bool isClosed, string name = "")
    {
        ArgumentNullException.ThrowIfNull(name);
        var faces = ImmutableArray.CreateBuilder<StepFacetedFace>(Triangles.IsDefault ? 0 : Triangles.Length);
        foreach (var triangle in Triangles.AsSpan())
            faces.Add(new([new([triangle.A, triangle.B, triangle.C])]));
        return new(Vertices, [new(faces.MoveToImmutable(), isClosed)], name);
    }
}
