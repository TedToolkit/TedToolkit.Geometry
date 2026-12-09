// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SolidCore's primitive/primitive_creation/p2/curve_sweeps.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Sweeps the bounded edges of selected faces along a spline path.</summary>
    /// <param name="source">The immutable B-rep containing the selected faces.</param>
    /// <param name="faces">Nonempty face IDs in the source snapshot. Each face contributes its distinct boundary edges.</param>
    /// <param name="path">The bounded sweep path.</param>
    /// <param name="options">Placement, transport, and cap choices. Null uses the native defaults.</param>
    /// <param name="scale">The optional reference and guide curves for rotating section scale.</param>
    /// <returns>A new swept body and its generated faces.</returns>
    /// <exception cref="ArgumentNullException">The source or path is null.</exception>
    /// <exception cref="ArgumentException">A selection is empty or outside the snapshot, or the sweep inputs are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fitting tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An edge or the sweep cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The path runs along the upright direction.</exception>
    public static CurveSweepResult CreateCurveSweepFromFaces(Brep source, ReadOnlySpan<BrepFaceId> faces,
        BSplineCurve path, CurveSweepOptions? options = null, CurveSweepScale? scale = null)
    {
        ArgumentNullException.ThrowIfNull(source);
        var selection = new (Brep Body, BrepFaceId Face)[faces.Length];
        for (var i = 0; i < faces.Length; i++)
            selection[i] = (source, faces[i]);
        return CreateCurveSweepFromFaces(selection, path, options, scale);
    }

    /// <summary>Sweeps the bounded geometry of selected edges along a spline path.</summary>
    /// <param name="source">The immutable B-rep containing the selected edges.</param>
    /// <param name="edges">Nonempty edge IDs in the source snapshot, in selection order.</param>
    /// <param name="path">The bounded sweep path.</param>
    /// <param name="options">Placement, transport, and cap choices. Null uses the native defaults.</param>
    /// <param name="scale">The optional reference and guide curves for rotating section scale.</param>
    /// <returns>A new swept body and its generated faces.</returns>
    /// <exception cref="ArgumentNullException">The source or path is null.</exception>
    /// <exception cref="ArgumentException">A selection is empty or outside the snapshot, or the sweep inputs are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fitting tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An edge or the sweep cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The path runs along the upright direction.</exception>
    public static CurveSweepResult CreateCurveSweepFromEdges(Brep source, ReadOnlySpan<BrepEdgeId> edges,
        BSplineCurve path, CurveSweepOptions? options = null, CurveSweepScale? scale = null)
    {
        ArgumentNullException.ThrowIfNull(source);
        var selection = new (Brep Body, BrepEdgeId Edge)[edges.Length];
        for (var i = 0; i < edges.Length; i++)
            selection[i] = (source, edges[i]);
        return CreateCurveSweepFromEdges(selection, path, options, scale);
    }

    /// <summary>Sweeps the boundaries of faces selected from one or more B-rep snapshots.</summary>
    /// <param name="faces">A nonempty selection in profile order. Each face ID belongs to the B-rep in its entry.
    /// Each face contributes its distinct edges in boundary order.</param>
    /// <param name="path">The bounded spline path.</param>
    /// <param name="options">Placement, transport, and capping. Null uses the default sweep options.</param>
    /// <param name="scale">An optional reference and guide for scaling rotating sections.</param>
    /// <returns>A new swept body and the IDs of its start, side, and end faces.</returns>
    /// <exception cref="ArgumentNullException">The path or a selected B-rep is null.</exception>
    /// <exception cref="ArgumentException">The selection is empty, has an invalid face ID, or cannot form the requested sweep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or cannot be represented.</exception>
    /// <exception cref="ArithmeticException">A bounded edge or the swept geometry cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The path runs along the upright direction.</exception>
    public static CurveSweepResult CreateCurveSweepFromFaces(ReadOnlySpan<(Brep Body, BrepFaceId Face)> faces,
        BSplineCurve path, CurveSweepOptions? options = null, CurveSweepScale? scale = null)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (faces.IsEmpty)
            throw new ArgumentException("Supply at least one face.", nameof(faces));
        options = ReadSelectionSweepOptions(options);
        var profile = new List<BSplineCurve>();
        var seen = new HashSet<BrepEdgeId>();
        foreach (var (body, face) in faces)
        {
            ArgumentNullException.ThrowIfNull(body, nameof(faces));
            if ((uint)face.Index >= (uint)body.Faces.Length)
                throw new ArgumentException("A face is outside its source snapshot.", nameof(faces));
            seen.Clear();
            foreach (var loop in body.GetFace(face).Loops)
                foreach (var use in body.GetLoop(loop).Edges)
                    if (seen.Add(use.Edge))
                        profile.Add(BrepCurveGeometry.ToBoundedSpline(body.GetEdge(use.Edge), options.Tolerance));
        }
        return CreateCurveSweep(CollectionsMarshal.AsSpan(profile), path, options, scale);
    }

    /// <summary>Sweeps the bounded curves of edges selected from one or more B-rep snapshots.</summary>
    /// <param name="edges">A nonempty selection in profile order. Each edge ID belongs to the B-rep in its entry.</param>
    /// <param name="path">The bounded spline path.</param>
    /// <param name="options">Placement, transport, and capping. Null uses the default sweep options.</param>
    /// <param name="scale">An optional reference and guide for scaling rotating sections.</param>
    /// <returns>A new swept body and the IDs of its start, side, and end faces.</returns>
    /// <exception cref="ArgumentNullException">The path or a selected B-rep is null.</exception>
    /// <exception cref="ArgumentException">The selection is empty, has an invalid edge ID, or cannot form the requested sweep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or cannot be represented.</exception>
    /// <exception cref="ArithmeticException">A bounded edge or the swept geometry cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The path runs along the upright direction.</exception>
    public static CurveSweepResult CreateCurveSweepFromEdges(ReadOnlySpan<(Brep Body, BrepEdgeId Edge)> edges,
        BSplineCurve path, CurveSweepOptions? options = null, CurveSweepScale? scale = null)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (edges.IsEmpty)
            throw new ArgumentException("Supply at least one edge.", nameof(edges));
        options = ReadSelectionSweepOptions(options);
        var profile = new BSplineCurve[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var (body, edge) = edges[i];
            ArgumentNullException.ThrowIfNull(body, nameof(edges));
            if ((uint)edge.Index >= (uint)body.Edges.Length)
                throw new ArgumentException("An edge is outside its source snapshot.", nameof(edges));
            profile[i] = BrepCurveGeometry.ToBoundedSpline(body.GetEdge(edge), options.Tolerance);
        }
        return CreateCurveSweep(profile, path, options, scale);
    }

    private static CurveSweepOptions ReadSelectionSweepOptions(CurveSweepOptions? options)
    {
        options ??= new();
        if (!(options.Tolerance > 0 && double.IsFinite(1000 * options.Tolerance)))
            throw new ArgumentOutOfRangeException(nameof(options), "A finite positive sweep tolerance is required.");
        return options;
    }
}
