// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_cage.rs and geom/form_cage/extrusion.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A wall added by extrusion and its directed source and cap edges.</summary>
/// <param name="Face">The index of the wall face in the result.</param>
/// <param name="BaseEdge">The directed edge on the source cage.</param>
/// <param name="CapEdge">The corresponding directed edge on the cap.</param>
public readonly record struct CageExtrusionWall(int Face, CageEdge BaseEdge, CageEdge CapEdge);

/// <summary>The cage produced by a stable-index extrusion.</summary>
/// <param name="Cage">The resulting control cage.</param>
/// <param name="CapControls">The original selected control indices mapped to their cap indices.</param>
/// <param name="Walls">The generated wall faces, in their append order.</param>
public sealed record FormCageExtrusion3d(FormControlCage3d Cage, ImmutableSortedDictionary<int, int> CapControls,
    ImmutableArray<CageExtrusionWall> Walls);

public sealed partial class FormControlCage3d
{
    /// <summary>Offsets all controls along their area-weighted incident quad normals.</summary>
    /// <param name="distance">The finite signed offset distance.</param>
    /// <param name="cage">The offset cage on success. Its face indices match the source.</param>
    /// <returns>True when every control has a nonzero normal and its offset is finite.</returns>
    public bool TryOffsetControls(double distance, [NotNullWhen(true)] out FormControlCage3d? cage)
    {
        cage = null;
        if (!double.IsFinite(distance))
            return false;
        var normals = new Vector3d[_controls.Length];
        foreach (var face in _faces)
        {
            var origin = _controls[face.A];
            var b = _controls[face.B].OffsetFrom(origin);
            var c = _controls[face.C].OffsetFrom(origin);
            var d = _controls[face.D].OffsetFrom(origin);
            var normal = b.Cross(c).Add(c.Cross(d));
            for (var i = 0; i < 4; i++)
            {
                var index = face[i];
                normals[index] = normals[index].Add(normal);
            }
        }
        var controls = new Point3d[_controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            if (!TryCageDirection(normals[i], out var unit))
                return false;
            controls[i] = _controls[i].Along(unit, distance);
            if (!controls[i].IsFinite)
                return false;
        }
        cage = new(controls, _faces);
        return true;
    }

    /// <summary>Builds a ruled spline strip between a regular transverse seam and its translation.</summary>
    /// <param name="seam">The spline seam with 2 through 16,384 finite controls and positive normal weights.</param>
    /// <param name="displacement">The nonzero extrusion displacement.</param>
    /// <param name="strip">The strip on success. U runs from 0 to 1 along the displacement, while V keeps the seam's parameterization.</param>
    /// <returns>True when the projected controls advance strictly along the transverse chord and the translated controls stay editable.</returns>
    public static bool TryCreateRuledStrip(HomogeneousBSplineCurve seam, Vector3d displacement,
        [NotNullWhen(true)] out HomogeneousBSplineSurface? strip)
    {
        ArgumentNullException.ThrowIfNull(seam);
        strip = null;
        var source = seam.ControlPoints;
        if (source.Length is < 2 or > 16_384 || !TryCageDirection(displacement, out var unit))
            return false;
        var points = new Point3d[source.Length];
        for (var i = 0; i < source.Length; i++)
            if (!(source[i].Weight > 2.2250738585072014e-308) || !source[i].TryGetCartesianPoint(out points[i]))
                return false;
        var chord = points[^1].OffsetFrom(points[0]);
        if (!TryCageDirection(chord.Subtract(unit.Scale(chord.Dot(unit))), out var axis))
            return false;
        for (var i = 1; i < points.Length; i++)
            if (!(points[i].OffsetFrom(points[i - 1]).Dot(axis) > 1e-12))
                return false;
        var controls = new HomogeneousPoint3d[2 * source.Length];
        source.CopyTo(controls);
        for (var i = 0; i < source.Length; i++)
        {
            var control = source[i];
            var translated = control.Numerator.Add(displacement.Scale(control.Weight));
            if (!IsEditablePoint(points[i].Along(displacement, 1)) || !translated.IsFinite)
                return false;
            controls[source.Length + i] = new(translated, control.Weight);
        }
        strip = new(1, seam.Degree, controls, [0, 0, 1, 1], seam.Knots);
        return true;
    }

    /// <summary>Translates a control inside the editable coordinate range.</summary>
    public static bool TryDisplaceControl(Point3d point, Vector3d displacement, out Point3d moved)
    {
        var translated = point.Along(displacement, 1);
        var editable = IsEditablePoint(translated);
        moved = editable ? translated : default;
        return editable;
    }

    /// <summary>Extrudes existing faces to a cap without renumbering existing controls or face slots.</summary>
    /// <param name="faces">Distinct indices of faces in an oriented manifold quad cage.</param>
    /// <param name="displacement">The finite displacement of the cap.</param>
    /// <param name="extrusion">The resulting cage, cap correspondence, and appended walls on success.</param>
    /// <param name="allowZeroDisplacement">Allows replay of extrusion topology with coincident base and cap.</param>
    public bool TryExtrudeFaces(ReadOnlySpan<int> faces, Vector3d displacement,
        [NotNullWhen(true)] out FormCageExtrusion3d? extrusion, bool allowZeroDisplacement = false)
    {
        extrusion = null;
        if (faces.IsEmpty || faces.Length > _faces.Length || !IsValidExtrusionDisplacement(displacement, allowZeroDisplacement))
            return false;
        var chosen = new SortedSet<int>();
        var vertices = new SortedSet<int>();
        var region = new CageQuad[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var faceIndex = faces[i];
            if ((uint)faceIndex >= (uint)_faces.Length || !chosen.Add(faceIndex))
                return false;
            var face = _faces[faceIndex];
            region[i] = face;
            for (var j = 0; j < 4; j++)
                vertices.Add(face[j]);
        }
        var boundary = new List<CageEdge>();
        var rim = new HashSet<int>();
        var seenTwice = new HashSet<int>();
        foreach (var item in GetBoundaryIncidence(region).Values)
        {
            if (item is not { } edge)
                continue;
            if ((!rim.Add(edge.Start) && !seenTwice.Add(edge.Start)) ||
                (!rim.Add(edge.End) && !seenTwice.Add(edge.End)))
                return false;
            boundary.Add(edge);
        }
        for (var i = 0; i < _faces.Length; i++)
        {
            if (chosen.Contains(i))
                continue;
            for (var j = 0; j < 4; j++)
            {
                var index = _faces[i][j];
                if (vertices.Contains(index) && !rim.Contains(index))
                    return false;
            }
        }
        return TryBuildExtrusion(chosen, boundary.ToArray(), vertices, rim, displacement, out extrusion);
    }

    /// <summary>Extrudes distinct free edges and appends walls without moving the source faces.</summary>
    /// <param name="edges">Distinct undirected free edges of the cage. The incident quad supplies their orientation.</param>
    /// <param name="displacement">The finite displacement of the new boundary.</param>
    /// <param name="extrusion">The resulting cage and appended wall correspondences on success.</param>
    /// <param name="allowZeroDisplacement">Allows replay of extrusion topology with coincident base and cap.</param>
    public bool TryExtrudeBoundary(ReadOnlySpan<CageEdge> edges, Vector3d displacement,
        [NotNullWhen(true)] out FormCageExtrusion3d? extrusion, bool allowZeroDisplacement = false)
    {
        extrusion = null;
        if (edges.IsEmpty || edges.Length > _controls.Length || !IsValidExtrusionDisplacement(displacement, allowZeroDisplacement))
            return false;
        var available = GetBoundaryIncidence(_faces);
        var chosen = new SortedDictionary<(int Start, int End), CageEdge>();
        var vertices = new SortedSet<int>();
        foreach (var edge in edges)
        {
            var key = edge.Key;
            if (!available.TryGetValue(key, out var availableEdge) || availableEdge is not { } oriented || !chosen.TryAdd(key, oriented))
                return false;
            vertices.Add(oriented.Start);
            vertices.Add(oriented.End);
        }
        return TryBuildExtrusion([], chosen.Values.ToArray(), vertices, vertices, displacement, out extrusion);
    }

    private bool TryBuildExtrusion(SortedSet<int> chosen, CageEdge[] boundary, SortedSet<int> vertices, ISet<int> rim,
        Vector3d displacement, [NotNullWhen(true)] out FormCageExtrusion3d? extrusion)
    {
        extrusion = null;
        if (_controls.Length + rim.Count > MaximumControls || _faces.Length + boundary.Length > MaximumFaces)
            return false;
        var controls = new Point3d[_controls.Length + rim.Count];
        var faces = new CageQuad[_faces.Length + boundary.Length];
        _controls.CopyTo(controls, 0);
        _faces.CopyTo(faces, 0);
        var cap = ImmutableSortedDictionary.CreateBuilder<int, int>();
        var next = _controls.Length;
        foreach (var index in vertices)
        {
            if (!TryDisplaceControl(_controls[index], displacement, out var translated))
                return false;
            var target = rim.Contains(index) ? next++ : index;
            cap.Add(index, target);
            controls[target] = translated;
        }
        foreach (var index in chosen)
        {
            var face = faces[index];
            faces[index] = new(cap[face.A], cap[face.B], cap[face.C], cap[face.D]);
        }
        var walls = ImmutableArray.CreateBuilder<CageExtrusionWall>(boundary.Length);
        for (var i = 0; i < boundary.Length; i++)
        {
            var (a, b) = boundary[i];
            var (u, v) = (cap[a], cap[b]);
            var index = _faces.Length + i;
            faces[index] = chosen.Count > 0 ? new(a, b, v, u) : new(b, a, u, v);
            walls.Add(new(index, boundary[i], new(u, v)));
        }
        extrusion = new(new(controls, faces), cap.ToImmutable(), walls.MoveToImmutable());
        return true;
    }

    private static SortedDictionary<(int Start, int End), CageEdge?> GetBoundaryIncidence(ReadOnlySpan<CageQuad> quads)
    {
        var boundary = new SortedDictionary<(int Start, int End), CageEdge?>();
        foreach (var face in quads)
            for (var i = 0; i < 4; i++)
            {
                var edge = new CageEdge(face[i], face[(i + 1) % 4]);
                if (!boundary.TryAdd(edge.Key, edge))
                    boundary[edge.Key] = null;
            }
        return boundary;
    }

    private static bool IsValidExtrusionDisplacement(Vector3d offset, bool allowZero) =>
        offset.IsFinite && (allowZero || offset.Length >= MinimumDirectionLength);
}
