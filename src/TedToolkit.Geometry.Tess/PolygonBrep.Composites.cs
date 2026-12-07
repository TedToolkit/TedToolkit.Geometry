// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts composite polygon faces and their query order in query/poly.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>An index into the composite faces of a polygon B-rep snapshot.</summary>
/// <param name="Index">The zero-based composite index, independent of ordinary face indices.</param>
public readonly record struct PolygonBrepCompositeFaceId(int Index);

public sealed partial class PolygonBrep
{
    private readonly record struct CompositeFace(ImmutableArray<int> Members, double Tolerance);

    private sealed record CompositeFaces(ImmutableArray<CompositeFace> Slots, ImmutableArray<PolygonBrepCompositeFaceId> Ids,
        ImmutableDictionary<int, PolygonBrepCompositeFaceId> Assignments);

    private readonly CompositeFaces _composites = new([], [], ImmutableDictionary<int, PolygonBrepCompositeFaceId>.Empty);

    /// <summary>Gets the number of composite faces, including empty composites.</summary>
    public int CompositeFaceCount => CompositeFaceIds.Length;

    /// <summary>Gets the live composite face identifiers in creation order.</summary>
    public ImmutableArray<PolygonBrepCompositeFaceId> CompositeFaceIds => _composites.Ids;

    /// <summary>Creates a snapshot with a new composite face containing one polygon face.</summary>
    /// <param name="face">The initial member's ordinary face index.</param>
    /// <param name="composite">The identifier of the new composite in the returned snapshot.</param>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    public PolygonBrep WithCompositeFace(int face, out PolygonBrepCompositeFaceId composite)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        composite = new(_composites.Slots.Length);
        return new(this, Vertices, Faces, VertexTolerances, _composites with
        {
            Slots = _composites.Slots.Add(new([face], Faces[face].Tolerance)),
            Ids = CompositeFaceIds.Add(composite),
            Assignments = _composites.Assignments.SetItem(face, composite),
        });
    }

    /// <summary>Creates a snapshot with a face assigned to a composite, appending it to the members if needed.</summary>
    /// <param name="composite">The destination composite.</param>
    /// <param name="face">The ordinary face index to assign. Other composites keep their members.</param>
    /// <param name="allowDuplicates">Whether a face already in this composite may appear again at the end.</param>
    /// <exception cref="ArgumentOutOfRangeException">A composite or ordinary face index is invalid.</exception>
    public PolygonBrep WithCompositeMember(PolygonBrepCompositeFaceId composite, int face, bool allowDuplicates = false)
    {
        var group = GetComposite(composite);
        var members = group.Members;
        RequireIndex(face, Faces.Length, nameof(face));
        var updated = allowDuplicates || !members.Contains(face)
            ? _composites.Slots.SetItem(composite.Index, group with { Members = members.Add(face) })
            : _composites.Slots;
        var assignments = _composites.Assignments.SetItem(face, composite);
        return updated == _composites.Slots && ReferenceEquals(assignments, _composites.Assignments)
            ? this : new(this, Vertices, Faces, VertexTolerances, _composites with { Slots = updated, Assignments = assignments });
    }

    /// <summary>Creates a snapshot without the first occurrence of a member in the specified composite.</summary>
    /// <remarks>An absent member leaves the snapshot unchanged. The last assigned composite remains recorded.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A composite or ordinary face index is invalid.</exception>
    public PolygonBrep WithoutCompositeMember(PolygonBrepCompositeFaceId composite, int face)
    {
        var group = GetComposite(composite);
        var members = group.Members;
        RequireIndex(face, Faces.Length, nameof(face));
        var index = members.IndexOf(face);
        return index < 0 ? this : new(this, Vertices, Faces, VertexTolerances, _composites with
        {
            Slots = _composites.Slots.SetItem(composite.Index, group with { Members = members.RemoveAt(index) }),
        });
    }

    /// <summary>Creates a snapshot without the specified composite face.</summary>
    /// <remarks>The ordinary faces and surviving composite IDs are preserved. Assignments are cleared for the
    /// deleted composite's members and for any former member still assigned to it.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The composite is invalid or has already been removed.</exception>
    public PolygonBrep WithoutCompositeFace(PolygonBrepCompositeFaceId composite)
    {
        var group = GetComposite(composite);
        var assignments = _composites.Assignments.RemoveRange(group.Members);
        assignments = assignments.RemoveRange(assignments.Where(entry => entry.Value == composite).Select(static entry => entry.Key));
        return new(this, Vertices, Faces, VertexTolerances, _composites with
        {
            Slots = _composites.Slots.SetItem(composite.Index, default),
            Ids = CompositeFaceIds.Remove(composite),
            Assignments = assignments,
        });
    }

    /// <summary>Gets the ordinary face indices in their composite insertion order.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The composite index is invalid.</exception>
    public ImmutableArray<int> GetCompositeMembers(PolygonBrepCompositeFaceId composite) => GetComposite(composite).Members;

    private CompositeFace GetComposite(PolygonBrepCompositeFaceId composite)
    {
        RequireIndex(composite.Index, _composites.Slots.Length, nameof(composite));
        var face = _composites.Slots[composite.Index];
        return face.Members.IsDefault
            ? throw new ArgumentOutOfRangeException(nameof(composite), composite, "The composite face was removed.")
            : face;
    }

    /// <summary>Gets the composite most recently assigned to the ordinary face, if any.</summary>
    /// <remarks>Use <see cref="GetCompositeMembers"/> to query current membership.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    public PolygonBrepCompositeFaceId? GetAssignedCompositeFace(int face)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        return _composites.Assignments.TryGetValue(face, out var composite) ? composite : null;
    }

    /// <summary>Gets global edge-use indices in member order and then loop order.</summary>
    /// <remarks>Each occurrence contributes its edge uses, including duplicates and shared edges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The composite index is invalid.</exception>
    public ImmutableArray<int> GetCompositeEdgeUseIndices(PolygonBrepCompositeFaceId composite)
    {
        var indices = ImmutableArray.CreateBuilder<int>();
        foreach (var face in GetCompositeMembers(composite))
            foreach (var (start, length) in _loopRanges[face])
                for (var i = start; i < start + length; i++)
                    indices.Add(i);
        return indices.ToImmutable();
    }

    /// <summary>Gets the union of the member face bounds, including vertex tolerances.</summary>
    /// <returns>The combined bounds, or <see cref="Bounds3d.Empty"/> for an empty composite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The composite index is invalid.</exception>
    public Bounds3d GetCompositeBounds(PolygonBrepCompositeFaceId composite)
    {
        var bounds = Bounds3d.Empty;
        foreach (var face in GetCompositeMembers(composite))
            bounds = bounds.Union(GetFaceBounds(face));
        return bounds;
    }

    /// <summary>Evaluates the first member's normal and deviation.</summary>
    /// <returns>True when the composite has a first member with a definable unit normal.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The composite index is invalid.</exception>
    /// <exception cref="ArithmeticException">The deviation exceeds double precision.</exception>
    public bool TryGetCompositeNormal(PolygonBrepCompositeFaceId composite, out PolygonBrepFaceNormal normal)
    {
        var members = GetCompositeMembers(composite);
        normal = default;
        return !members.IsEmpty && TryGetFaceNormal(members[0], out normal);
    }

    /// <summary>Fits a bounding sphere to all member loop vertices in occurrence order.</summary>
    /// <returns>False for an empty composite or when a finite sphere cannot enclose the vertices.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The composite index is invalid.</exception>
    public bool TryGetCompositeSphereBound(PolygonBrepCompositeFaceId composite, out Sphere3d sphere) =>
        TryGetSphereBound(GetCompositeMembers(composite).AsSpan(), out sphere);
}
