// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail and rib replacement in SolidCore's blend/fillet_executive/session/insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Inserts an exact constant-radius round with a nodal-quartic spine between transverse planar ends.</summary>
    /// <param name="body">The closed manifold solid containing the sharp edge.</param>
    /// <param name="edge">The open edge shared by the two support faces.</param>
    /// <param name="radius">The positive ball radius in model units.</param>
    /// <param name="rounded">The edited solid on success.</param>
    /// <param name="tolerance">The finite positive distance for tracing and fitting the end cuts.</param>
    /// <returns>True when the exact form and both rail and cap trims can be inserted in the closed shell.</returns>
    /// <remarks>Each endpoint joins one edge on each support to a planar end face. Both ends can lie on the same face.</remarks>
    /// <exception cref="ArgumentNullException">The solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius, tolerance or edge ID is outside its valid range.</exception>
    public static bool TryInsertExactNodalRound(Brep body, BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        rounded = null;
        if (!body.IsManifoldSolid || !(radius > tolerance && body.Tolerance > 0))
            return false;

        var source = body.GetEdge(edge);
        var uses = body.GetRadialEdgeUses(edge);
        if (source.StartVertex is not { } start || source.EndVertex is not { } end || start == end ||
            uses.Length != 2 || uses[0].Face == uses[1].Face)
            return false;
        var first = uses[0];
        var second = uses[1];
        try
        {
            if (!TryReadNodalCap(body, edge, first, second, start, out var capStart) ||
                !TryReadNodalCap(body, edge, first, second, end, out var capEnd) ||
                !TryPrepareNodalRoundEnds(body, edge, body.GetFace(capStart.Face), body.GetFace(capEnd.Face), radius,
                    tolerance, out var cuts))
                return false;
            return TryAssembleNodalRound(body, edge, first, second, capStart, capEnd, cuts,
                Math.Min(tolerance, body.Tolerance), out rounded);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }

    private static bool TryReadNodalCap(Brep body, BrepEdgeId ridge, BrepEdgeUseReference first, BrepEdgeUseReference second,
        BrepVertexId vertex, out NodalCap cap)
    {
        cap = default;
        if (!Find(first, out var a, out var firstSide) || !Find(second, out var b, out var secondSide) ||
            firstSide.Face != secondSide.Face || firstSide.LoopIndex != secondSide.LoopIndex || firstSide.Face == first.Face ||
            firstSide.Face == second.Face || body.GetFace(firstSide.Face).Plane is null)
            return false;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = body.Edges[i];
            if (id != ridge && id != a && id != b && (edge.StartVertex == vertex || edge.EndVertex == vertex))
                return false;
        }
        cap = new(firstSide.Face, vertex, a, b);
        return true;

        bool Find(BrepEdgeUseReference support, out BrepEdgeId found, out BrepEdgeUseReference neighboring)
        {
            found = default;
            neighboring = default;
            var loop = body.GetLoop(body.GetFace(support.Face).Loops[support.LoopIndex]);
            var present = false;
            foreach (var use in loop.Edges)
            {
                var spatial = body.GetEdge(use.Edge);
                if (use.Edge == ridge || spatial.StartVertex != vertex && spatial.EndVertex != vertex)
                    continue;
                var radial = body.GetRadialEdgeUses(use.Edge);
                if (present || radial.Length != 2 || radial[0].Face == radial[1].Face)
                    return false;
                found = use.Edge;
                neighboring = radial[radial[0].Face == support.Face ? 1 : 0];
                present = true;
            }
            return present;
        }
    }

    private readonly record struct NodalCap(BrepFaceId Face, BrepVertexId Vertex, BrepEdgeId First, BrepEdgeId Second);
}
