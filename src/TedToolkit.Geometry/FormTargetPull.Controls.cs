// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_cage/pull.rs::{point_normals,lever} and form_cage.rs::control_normals.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>How much each control moves per unit motion of each fitted surface point.</summary>
/// <param name="Indices">Control IDs in the same order as the fitted points.</param>
/// <param name="Shares">One row per control and one column per fitted point.</param>
public readonly record struct FormPullInverse(ImmutableArray<int> Indices, ImmutableArray<ImmutableArray<double>> Shares);

/// <summary>A control displacement with the index it addresses in the cage.</summary>
/// <param name="Index">The original zero-based control ID.</param>
/// <param name="Offset">The displacement in model units.</param>
public readonly record struct FormControlDisplacement(int Index, Vector3d Offset);

public static partial class FormTargetPull
{
    /// <summary>Computes area-weighted control normals in face order, preserving polygon winding.</summary>
    /// <param name="points">Shared control positions.</param>
    /// <param name="faces">Oriented face cycles with three or more point indices.</param>
    /// <returns>One unit normal per position. Unused controls and cancelling contributions give null.</returns>
    /// <exception cref="ArgumentException">A budget, index, referenced point or face is invalid.</exception>
    public static Vector3d?[] PointNormals(ReadOnlySpan<Point3d> points, ReadOnlySpan<ImmutableArray<int>> faces)
    {
        if (points.Length > FormControlCage3d.MaximumControls || faces.Length > FormControlCage3d.MaximumFaces)
            throw new ArgumentException("The cage exceeds the control normal budget.");
        var sums = new Vector3d[points.Length];
        foreach (var face in faces)
        {
            if (face.IsDefault || face.Length < 3)
                throw new ArgumentException("A face needs at least three corners.", nameof(faces));
            var origin = At(points, face[0]);
            var previous = At(points, face[1]).OffsetFrom(origin);
            var area = new Vector3d();
            for (var i = 2; i < face.Length; i++)
            {
                var next = At(points, face[i]).OffsetFrom(origin);
                area = area.Add(previous.Cross(next));
                previous = next;
            }
            foreach (var index in face)
                sums[index] = sums[index].Add(area);
        }
        return Array.ConvertAll(sums, Unit);

        static Point3d At(ReadOnlySpan<Point3d> values, int index)
        {
            if ((uint)index >= (uint)values.Length || !values[index].IsFinite)
                throw new ArgumentException("Each face must reference finite controls.", "faces");
            return values[index];
        }
    }

    /// <summary>Maps a set of surface displacements back to control vectors, including symmetry partners.</summary>
    /// <param name="rest">Positions before the unit displacement. The first position for an ID wins.</param>
    /// <param name="moved">Positions after the unit displacement, in application order.</param>
    /// <param name="inverse">The basis shares for fitted points. Omit for direct control displacements.</param>
    /// <returns>Nonzero vectors above 1e-9, sorted by control index. Unknown IDs contribute nothing.</returns>
    public static FormControlDisplacement[] Lever(ReadOnlySpan<FormControlMove> rest, ReadOnlySpan<FormControlMove> moved,
        FormPullInverse? inverse = null)
    {
        var initial = new Dictionary<int, Point3d>();
        foreach (var point in rest)
            initial.TryAdd(point.Index, point.Position);
        var controls = new SortedDictionary<int, Vector3d>();
        foreach (var (id, position) in moved)
        {
            if (!initial.TryGetValue(id, out var original))
                continue;
            var displacement = position.OffsetFrom(original);
            if (inverse is not { } map)
            {
                Add(id, displacement);
                continue;
            }

            var column = map.Indices.AsSpan().IndexOf(id);
            if (column < 0)
                continue;
            for (var i = 0; i < Math.Min(map.Indices.Length, map.Shares.AsSpan().Length); i++)
            {
                var row = map.Shares[i].AsSpan();
                if (column < row.Length)
                    Add(map.Indices[i], displacement.Scale(row[column]));
            }
        }

        var output = new List<FormControlDisplacement>();
        foreach (var (id, delta) in controls)
            if (Math.Sqrt(delta.LengthSquared) > 1e-9)
                output.Add(new(id, delta));
        return output.ToArray();

        void Add(int index, Vector3d delta) => controls[index] = controls.GetValueOrDefault(index).Add(delta);
    }
}
