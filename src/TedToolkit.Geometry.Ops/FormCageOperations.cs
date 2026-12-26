// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/form_cage.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>An extruded portable cage together with its stable cap and wall correspondences.</summary>
/// <param name="Cage">The portable result geometry.</param>
/// <param name="CapControls">The source controls and their destination indices.</param>
/// <param name="Walls">The appended wall correspondences.</param>
public sealed record FormCageExtrusionRecord(FormCageRecord Cage, ImmutableSortedDictionary<int, int> CapControls,
    ImmutableArray<CageExtrusionWall> Walls);

/// <summary>A changed cage control in the shared index space of all input levels.</summary>
/// <param name="Index">The zero-based index into the input point list.</param>
/// <param name="Position">The final position in model units.</param>
public readonly record struct FormControlMoveRecord(int Index, Coordinate3 Position);

/// <summary>Constructs and edits portable subdivision cages through the geometry kernel.</summary>
public static class FormCageOperations
{
    /// <summary>Constructs a portable primitive cage in stable index order.</summary>
    /// <param name="primitive">The primitive family.</param>
    /// <param name="options">The authored dimensions, sampling counts, and radii.</param>
    /// <param name="cage">The portable cage on success.</param>
    /// <param name="path">The optional portable path for a pipe.</param>
    public static bool TryCreatePrimitive(FormCagePrimitive primitive, FormCageOptions options, [NotNullWhen(true)] out FormCageRecord? cage,
        ReadOnlySpan<Coordinate3> path = default)
    {
        cage = null;
        if (path.Length > FormControlCage3d.MaximumPathPoints ||
            !FormControlCage3d.TryCreatePrimitive(primitive, options, out var result, ReadPoints(path)))
            return false;
        cage = FormCageConverter.ToRecord(result);
        return true;
    }

    /// <summary>Extrudes selected portable cage faces without renumbering the original indices.</summary>
    /// <exception cref="ArgumentException">The portable cage data is invalid.</exception>
    public static bool TryExtrudeFaces(FormCageRecord cage, ReadOnlySpan<int> faces, Coordinate3 displacement,
        [NotNullWhen(true)] out FormCageExtrusionRecord? extrusion, bool allowZeroDisplacement = false)
    {
        extrusion = null;
        var kernel = FormCageConverter.ToKernel(cage);
        if (!kernel.TryExtrudeFaces(faces, ReadVector(displacement), out var result, allowZeroDisplacement))
            return false;
        extrusion = ToRecord(result);
        return true;
    }

    /// <summary>Extrudes free portable cage edges while preserving the source faces.</summary>
    /// <exception cref="ArgumentException">The portable cage data is invalid.</exception>
    public static bool TryExtrudeBoundary(FormCageRecord cage, ReadOnlySpan<CageEdge> edges, Coordinate3 displacement,
        [NotNullWhen(true)] out FormCageExtrusionRecord? extrusion, bool allowZeroDisplacement = false)
    {
        extrusion = null;
        var kernel = FormCageConverter.ToKernel(cage);
        if (!kernel.TryExtrudeBoundary(edges, ReadVector(displacement), out var result, allowZeroDisplacement))
            return false;
        extrusion = ToRecord(result);
        return true;
    }

    /// <summary>Projects portable controls onto a line or plane, optionally fitted to the supplied points.</summary>
    public static bool TryProjectControls(ReadOnlySpan<Coordinate3> points, FormCageProjection projection, out ImmutableArray<Coordinate3> result,
        Coordinate3? direction = null, Coordinate3? origin = null)
    {
        result = [];
        if (points.Length > FormControlCage3d.MaximumControls ||
            !FormControlCage3d.TryProjectControls(ReadPoints(points), projection, out var projected,
                direction is { } axis ? ReadVector(axis) : null, origin is { } anchor ? Read(anchor) : null))
            return false;
        result = Write(projected);
        return true;
    }

    /// <summary>Relaxes weighted controls on one or more levels of the same point array.</summary>
    /// <param name="points">Shared model-space positions before the first pass.</param>
    /// <param name="levels">Face cycles, creases and weighted controls for each level.</param>
    /// <param name="mode">Whether to relax in space or in the local tangent plane.</param>
    /// <param name="strength">Fraction of each step to take, greater than zero and at most one.</param>
    /// <param name="iterations">Number of simultaneous updates, from one through 100.</param>
    /// <param name="moved">Only controls that moved, in ascending index order. Empty on refusal.</param>
    /// <returns>True when the edit was evaluated, including a stationary result.</returns>
    public static bool TrySmoothControls(ReadOnlySpan<Coordinate3> points, ReadOnlySpan<FormCageSmoothLevel> levels,
        FormCageSmoothing mode, double strength, int iterations, out ImmutableArray<FormControlMoveRecord> moved)
    {
        moved = [];
        if (points.Length > FormControlCage3d.MaximumControls ||
            !FormControlCage3d.TrySmoothControls(ReadPoints(points), levels, mode, strength, iterations, out var result))
            return false;
        var controls = ImmutableArray.CreateBuilder<FormControlMoveRecord>(result.Length);
        foreach (var move in result)
            controls.Add(new(move.Index, Write(move.Position)));
        moved = controls.MoveToImmutable();
        return true;
    }

    private static FormCageExtrusionRecord ToRecord(FormCageExtrusion3d result) =>
        new(FormCageConverter.ToRecord(result.Cage), result.CapControls, result.Walls);

    private static Point3d[] ReadPoints(ReadOnlySpan<Coordinate3> points)
    {
        var result = new Point3d[points.Length];
        for (var i = 0; i < points.Length; i++)
            result[i] = Read(points[i]);
        return result;
    }
}
