// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/mesh.rs::{extensions,conflict}
// and tspline/mod.rs::is_analysis_suitable.

namespace TedToolkit.Geometry;

public sealed partial class TSplineSurface3d
{
    /// <summary>Gets whether the horizontal and vertical T-junction extensions are disjoint.</summary>
    /// <remarks>
    /// The test uses the degrees of this surface and the index lines, including the frame.
    /// An endpoint contact counts as an intersection. A regular mesh always passes.
    /// Splitting or merging cells can change this property. Both kinds of cage remain evaluable.
    /// </remarks>
    public bool IsAnalysisSuitable => HorizontalConflict(_mesh, DegreeU, DegreeV, default) < 0;

    /// <summary>Finds a vertex by grid indices, including hidden frame positions.</summary>
    /// <param name="column">Index in the U knot lines.</param>
    /// <param name="row">Index in the V knot lines.</param>
    /// <returns>The control index or null outside the mesh or at a site with no crossing.</returns>
    public int? GetVertexIndex(int column, int row)
    {
        if ((uint)column >= (uint)_mesh.Nu || (uint)row >= (uint)_mesh.Nv)
            return null;
        var vertex = _mesh.Ids[row * _mesh.Nu + column];
        return vertex < 0 ? null : vertex;
    }

    /// <summary>Lists the closed analysis extensions at the interior junctions, in control order.</summary>
    /// <returns>Each originating control and its extension in knot indices, including both endpoints.</returns>
    /// <remarks>The extension follows the missing edge through half the local support, rounded up.
    /// Its other end follows the existing edge through half the support, rounded down. Neither
    /// endpoint needs a control. Use <see cref="KnotsU"/> and <see cref="KnotsV"/> for parameters.</remarks>
    public (int Vertex, TSplineRun Extension)[] GetJunctionExtensions()
    {
        if (_mesh.Regular)
            return [];
        var result = new List<(int, TSplineRun)>();
        Span<ushort> support = stackalloc ushort[Math.Max(DegreeU, DegreeV) + 2];
        for (var k = 0; k < _mesh.Anchors.Length; k++)
        {
            var anchor = _mesh.Anchors[k];
            if (TryExtension(_mesh, anchor, true, support[..(DegreeU + 2)], out var row))
                result.Add((k, row));
            else if (TryExtension(_mesh, anchor, false, support[..(DegreeV + 2)], out var column))
                result.Add((k, column));
        }
        return result.ToArray();
    }

    // mesh.rs::extensions. Every valid vertex meets both directions. Only a
    // T-junction has one incident edge present and the opposite edge missing.
    private static bool TryExtension(Mesh mesh, int anchor, bool alongU, Span<ushort> indices, out TSplineRun run)
    {
        run = default;
        var i = anchor % mesh.Nu;
        var j = anchor / mesh.Nu;
        if (i == 0 || j == 0 || i + 1 == mesh.Nu || j + 1 == mesh.Nv)
            return false;

        var negative = alongU ? mesh.Rows[anchor - 1] : mesh.Columns[anchor - mesh.Nu];
        var positive = alongU ? mesh.Rows[anchor] : mesh.Columns[anchor];
        if (negative == positive)
            return false;

        mesh.Trace(anchor, alongU, indices);
        var low = positive ? indices[0] : indices[1];
        var high = positive ? indices[^2] : indices[^1];
        run = new(!alongU, alongU ? j : i, low, high);
        return true;
    }

    // The pin runs the horizontal pass first. A later horizontal extension
    // overwrites an earlier one. The first vertical reach that meets it
    // selects that horizontal anchor for repair, in ascending index order.
    private static int HorizontalConflict(Mesh mesh, int degreeU, int degreeV, CancellationToken cancellationToken)
    {
        if (mesh.Regular)
            return -1;
        var width = mesh.Nu;
        var owner = new int[mesh.Ids.Length];
        Span<ushort> support = stackalloc ushort[Math.Max(degreeU, degreeV) + 2];
        for (var pass = 0; pass < 2; pass++)
        {
            var alongU = pass == 0;
            var indices = support[..((alongU ? degreeU : degreeV) + 2)];
            for (var k = 0; k < mesh.Anchors.Length; k++)
            {
                if ((k & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                var anchor = mesh.Anchors[k];
                if (!TryExtension(mesh, anchor, alongU, indices, out var run))
                    continue;
                if (alongU)
                    owner.AsSpan(run.Line * width + run.From, run.To - run.From + 1).Fill(anchor + 1);
                else
                    for (var y = run.From; y <= run.To; y++)
                    {
                        var incident = owner[y * width + run.Line];
                        if (incident != 0)
                            return incident - 1;
                    }
            }
        }
        return -1;
    }
}
