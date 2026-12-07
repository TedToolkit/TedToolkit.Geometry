// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's guarded collapse candidate in mesh_reduce.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal sealed class FacetReductionWorkingMesh
{
    private const double MinimumReplacementNormalDot = .95;
    private const double RelativeContactPadding = 1.4210854715202004e-14;

    internal Point3d[] Points { get; }
    internal (uint A, uint B, uint C)?[] Faces { get; }
    internal Vector3d[]? Normals { get; }
    internal List<int>[] IncidentFaces { get; }

    private readonly FacetReductionBoundsIndex _bounds;
    private readonly bool[] _clear;

    internal FacetReductionWorkingMesh(Point3d[] points, (uint A, uint B, uint C)?[] faces, Vector3d[]? normals,
        List<int>[] incidentFaces, CancellationToken cancellationToken)
    {
        Points = points;
        Faces = faces;
        Normals = normals;
        IncidentFaces = incidentFaces;
        _clear = new bool[faces.Length];
        var bounds = new Bounds3d[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            if ((i & 4095) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            bounds[i] = ReadBounds(faces[i]!.Value);
        }
        _bounds = new(bounds, cancellationToken);
    }

    internal readonly record struct Replacement(int Id, (uint A, uint B, uint C) Face, FacetReductionTriangle Triangle, Bounds3d Bounds);

    internal bool TryCollapse(uint from, uint to, ReadOnlySpan<(uint From, uint To)> fromStar, List<Replacement> proposed,
        CancellationToken cancellationToken, out Vector3d? retainedNormal)
    {
        if (!TryPropose(from, to, fromStar, proposed, out retainedNormal))
            return false;
        var affected = IncidentFaces[from];
        var bounds = Bounds3d.Empty;
        var scale = 1d;
        foreach (var replacement in proposed)
        {
            bounds = bounds.Union(replacement.Bounds);
            scale = Math.Max(scale, Scale(replacement.Triangle));
        }
        var padding = scale * RelativeContactPadding;
        if (_bounds.AnyOverlap(bounds, padding, ContactsReplacement, cancellationToken))
            return false;
        for (var i = 0; i < proposed.Count; i++)
        for (var j = 0; j < i; j++)
        {
            var (a, b) = (proposed[i], proposed[j]);
            if (FacetReductionBoundsIndex.Overlaps(a.Bounds, b.Bounds, padding) && FacetReductionContact.Conflicts(a.Triangle, b.Triangle))
                return false;
        }
        // A collapse cannot erase a crossing in the input mesh.
        foreach (var id in affected)
        {
            if (_clear[id])
                continue;
            var triangle = ReadTriangle(Faces[id]!.Value);
            if (_bounds.AnyOverlap(_bounds.GetFaceBounds(id), Scale(triangle) * RelativeContactPadding,
                    other => other != id && FacetReductionContact.Conflicts(triangle, ReadTriangle(Faces[other]!.Value)), cancellationToken))
                return false;
            _clear[id] = true;
        }
        return true;

        bool ContactsReplacement(int face)
        {
            if (affected.Contains(face))
                return false;
            var otherBounds = _bounds.GetFaceBounds(face);
            var other = ReadTriangle(Faces[face]!.Value);
            foreach (var replacement in proposed)
                if (FacetReductionBoundsIndex.Overlaps(replacement.Bounds, otherBounds, padding) &&
                    FacetReductionContact.Conflicts(replacement.Triangle, other))
                    return true;
            return false;
        }
    }

    internal void RemoveFace(int face) => _bounds.Update(face, Bounds3d.Empty);

    internal void ReplaceFace(Replacement replacement, uint retained, Vector3d? retainedNormal)
    {
        var id = replacement.Id;
        var face = replacement.Face;
        Faces[id] = face;
        if (Normals is not null)
            Normals[id * 3 + Corner(face, retained)] = retainedNormal!.Value;
        IncidentFaces[face.A].Add(id);
        IncidentFaces[face.B].Add(id);
        IncidentFaces[face.C].Add(id);
        _bounds.Update(id, replacement.Bounds);
        _clear[id] = true;
    }

    private bool TryPropose(uint from, uint to, ReadOnlySpan<(uint From, uint To)> fromStar, List<Replacement> proposed,
        out Vector3d? retainedNormal)
    {
        retainedNormal = null;
        var fromFaces = IncidentFaces[from];
        var toFaces = IncidentFaces[to];
        Span<(uint From, uint To)> toStar = stackalloc (uint, uint)[FacetReductionStar.MaximumSize];
        if (!FacetReductionStar.TryRead(to, Faces, toFaces, requireInterior: false, toStar, out var boundaryEnd) ||
            FacetReductionStar.CommonNeighbors(fromStar, toStar[..toFaces.Count], boundaryEnd) != 2 ||
            fromFaces.Count(toFaces.Contains) != 2)
            return false;
        if (Normals is not null &&
            (!ReadCommonNormal(from, fromFaces, Normals, out _) || !ReadCommonNormal(to, toFaces, Normals, out retainedNormal)))
            return false;
        proposed.Clear();
        foreach (var id in fromFaces)
        {
            var face = Faces[id]!.Value;
            if (FacetReductionStar.Contains(face, to))
                continue;
            var (a, b, c) = face;
            var replacement = (a == from ? to : a, b == from ? to : b, c == from ? to : c);
            if (!ReadNormal(face, out var before) || !ReadNormal(replacement, out var after) || before.Dot(after) <= MinimumReplacementNormalDot)
                return false;
            proposed.Add(new(id, replacement, ReadTriangle(replacement), ReadBounds(replacement)));
        }
        return proposed.Count > 0;
    }

    private bool ReadCommonNormal(uint vertex, List<int> faces, Vector3d[] normals, out Vector3d? normal)
    {
        normal = null;
        foreach (var id in faces)
        {
            var candidate = normals[id * 3 + Corner(Faces[id]!.Value, vertex)];
            if (normal is { } prior && !FacetMeshReductionInput.SameNormalDirection(prior, candidate))
                return false;
            normal = candidate;
        }
        return normal.HasValue;
    }

    private bool ReadNormal((uint A, uint B, uint C) face, out Vector3d normal) =>
        FacetMeshReductionInput.TryFaceNormal(Points[face.A], Points[face.B], Points[face.C], out normal);

    private FacetReductionTriangle ReadTriangle((uint A, uint B, uint C) face) =>
        new(face, Points[face.A].OffsetFrom(default), Points[face.B].OffsetFrom(default), Points[face.C].OffsetFrom(default));

    private Bounds3d ReadBounds((uint A, uint B, uint C) face) =>
        FacetReductionBoundsIndex.TriangleBounds(Points[face.A], Points[face.B], Points[face.C]);

    private static double Scale(FacetReductionTriangle triangle) =>
        Math.Max(1, Math.Max(triangle.A.MaximumMagnitude, Math.Max(triangle.B.MaximumMagnitude, triangle.C.MaximumMagnitude)));

    private static int Corner((uint A, uint B, uint C) face, uint vertex) => face.A == vertex ? 0 : face.B == vertex ? 1 : 2;
}
