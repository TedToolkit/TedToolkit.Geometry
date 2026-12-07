// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the prepared corner boundary and face path of SolidCore's blend/fillet_corner.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An opening edge, directed along one axis of a prepared corner patch.</summary>
/// <param name="Edge">The open edge of the retained shell.</param>
/// <param name="IsReversed">Whether increasing patch parameters follow decreasing edge parameters.</param>
/// <param name="IsFaceSide">Whether the incident support belongs to the original body.</param>
public readonly record struct PreparedCoonsCornerEdge(BrepEdgeId Edge, bool IsReversed = false, bool IsFaceSide = false)
{
    /// <summary>Retains this edge's original curve halves on an eased fan.</summary>
    public bool PreserveBoundaryCurve { get; init; }
}

public static partial class ExactRoundBuilder
{
    /// <summary>Constructs and joins a four-sided fillet corner on a prepared open shell.</summary>
    /// <param name="retained">The retained shell with exactly the four opening edges.</param>
    /// <param name="uAtMinimumV">The lower edge directed in increasing U.</param>
    /// <param name="uAtMaximumV">The upper edge directed in increasing U.</param>
    /// <param name="vAtMinimumU">The left edge directed in increasing V.</param>
    /// <param name="vAtMaximumU">The right edge directed in increasing V.</param>
    /// <param name="solid">The closed solid on success.</param>
    /// <param name="modelTolerance">The positive distance limit for fitting and sewing.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels boundary preparation and certification.</param>
    /// <returns>Whether the corner closed the retained shell into one manifold solid.</returns>
    /// <remarks>Each edge supplies its spatial curve, the UV trim and the incident support from the retained shell.</remarks>
    /// <exception cref="ArgumentNullException">The retained shell is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The construction was canceled.</exception>
    public static bool TryClosePreparedCoonsCorner(Brep retained, PreparedCoonsCornerEdge uAtMinimumV,
        PreparedCoonsCornerEdge uAtMaximumV, PreparedCoonsCornerEdge vAtMinimumU, PreparedCoonsCornerEdge vAtMaximumU,
        [NotNullWhen(true)] out Brep? solid, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(retained);
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (!(tangencyToleranceRadians >= 0 && double.IsFinite(tangencyToleranceRadians)))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));
        cancellationToken.ThrowIfCancellationRequested();
        solid = null;
        PreparedCoonsCornerEdge[] edges = [uAtMinimumV, uAtMaximumV, vAtMinimumU, vAtMaximumU];
        if (edges.Select(side => side.Edge).Distinct().Count() != 4)
            return false;
        var open = 0;
        for (var i = 0; i < retained.Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (retained.IsLaminaEdge(new(i)))
                open++;
        }
        if (open != 4)
            return false;
        try
        {
            var sides = new CoonsCornerSide[4];
            for (var i = 0; i < sides.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (ReadPreparedCoonsSide(retained, edges[i]) is not { } side)
                    return false;
                sides[i] = side;
            }
            var fill = BrepPrimitives.CreateCoonsCornerSheet(sides[0], sides[1], sides[2], sides[3],
                modelTolerance, tangencyToleranceRadians, cancellationToken);
            cancellationToken.ThrowIfCancellationRequested();
            var sewn = BrepStitcher.ClosePreparedOpening(retained, fill, modelTolerance);
            cancellationToken.ThrowIfCancellationRequested();
            if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != 4 ||
                sewn.Body.Faces.Length != retained.Faces.Length + 1 || sewn.Body.GetMaterialCensus() != (1, 0))
                return false;
            solid = sewn.Body;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }

    private static CoonsCornerSide? ReadPreparedCoonsSide(Brep retained, PreparedCoonsCornerEdge input)
    {
        if ((uint)input.Edge.Index >= (uint)retained.Edges.Length)
            return null;
        var uses = retained.GetRadialEdgeUses(input.Edge);
        if (uses.Length != 1)
            return null;
        var edge = retained.GetEdge(input.Edge);
        var occurrence = uses[0];
        var face = retained.GetFace(occurrence.Face);
        var trim = retained.GetLoop(face.Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
        var trace = trim.ParameterCurve;
        var spatial = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval);
        var parameters = BrepCurveGeometry.ReadExactAffineSpline(trace, new(trace.DomainStart, trace.DomainEnd));
        if (spatial is null || parameters is null)
            return null;
        if (input.IsReversed)
        {
            spatial = spatial.Reverse();
            parameters = parameters.Reverse();
        }
        return new CoonsCornerSide(spatial, new CurveOnSurface(face.Surface, parameters), input.IsFaceSide)
        {
            PreserveBoundaryCurve = input.PreserveBoundaryCurve,
        };
    }
}
