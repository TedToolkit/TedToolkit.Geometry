// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean/operand_tolerances.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Prepares two snapshots for a Boolean operation by trying a tighter tolerance on the coarser operand.</summary>
    /// <param name="first">The first Boolean operand.</param>
    /// <param name="second">The second Boolean operand.</param>
    /// <param name="cancellationToken">Cancels feature measurement, gap repair, or validation.</param>
    /// <returns>The prepared operands in input order. Equal tolerances or rejected tightening return the inputs.</returns>
    /// <remarks>The target zone is the larger of the finer body tolerance and one eighth of its shortest distinct edge-end distance.
    /// The trial restores zones required by actual gaps and must pass full B-rep validation before it is returned.</remarks>
    /// <exception cref="ArgumentNullException">An operand is null.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public static (Brep First, Brep Second) MatchBooleanOperandTolerances(Brep first, Brep second,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        if (first.Tolerance == second.Tolerance)
            return (first, second);

        var firstIsCoarse = first.Tolerance > second.Tolerance;
        var (coarse, fine) = firstIsCoarse ? (first, second) : (second, first);
        var shortest = double.PositiveInfinity;
        foreach (var edge in fine._edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                continue;
            var length = fine.GetVertex(end).Point.OffsetFrom(fine.GetVertex(start).Point).Length;
            if (length > 0 && length < shortest)
                shortest = length;
        }
        var target = Math.Max(fine.Tolerance, .125 * shortest);
        if (target >= coarse.Tolerance)
            return (first, second);

        var vertices = (BrepVertex[])coarse._vertices.Clone();
        var edges = (BrepEdge[])coarse._edges.Clone();
        for (var i = 0; i < vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (vertices[i].Tolerance > target)
                vertices[i] = vertices[i] with { Tolerance = target };
        }
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edges[i].Tolerance > target)
                edges[i] = edges[i] with { Tolerance = target };
        }

        var trial = new Brep(vertices, edges, coarse._loops, coarse._faces, coarse._shells, coarse._regions,
            coarse._authoredRadialUses, tolerance: target).UpdateTolerancesAfterBoolean(cancellationToken).Body;
        // Pinned pointer checks 60 and 83 require explicit zones to exceed 99% of the body zone.
        // The managed zero representation takes the body zone when it measures gaps.
        var minimum = .99 * target;
        if (trial._edges.Any(edge => edge.Tolerance > 0 && edge.Tolerance <= minimum) ||
            trial._vertices.Any(vertex => vertex.Tolerance > 0 && vertex.Tolerance <= minimum) ||
            !trial.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return (first, second);
        return firstIsCoarse ? (trial, second) : (first, trial);
    }
}
