// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the linked, interior fillet rail insertion in session/insertion/geometry/{intersector,proto}.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A complete open rail installed in the original target, paired with its source in the retained fillet sheet.</summary>
public sealed record BrepRetainedRailImprint(Brep Target, BrepFaceId NewFace, BrepEdgeId TargetRail,
    Brep Intermediate, BrepEdgeId IntermediateRail);

public sealed partial class Brep
{
    /// <summary>Imprints the entire retained rail on its original support and reports the corresponding edges in both snapshots.</summary>
    /// <param name="support">The face to divide in this target.</param>
    /// <param name="intermediate">The snapshot holding the constructed fillet face.</param>
    /// <param name="filletFace">The face whose boundary owns the retained rail in the intermediate.</param>
    /// <param name="rail">An open line or spline edge of that face, between two target boundary contacts.</param>
    /// <param name="imprint">The partitioned target, its added face and the operand-local rail identities.</param>
    /// <param name="tolerance">The positive, finite model-space allowance.</param>
    /// <param name="cancellationToken">Cancels trace recovery, classification or the topology edit.</param>
    /// <returns>True when the certified rail separates the support into two faces.</returns>
    public bool TryImprintRetainedFilletRail(BrepFaceId support, Brep intermediate, BrepFaceId filletFace,
        BrepEdgeId rail, [NotNullWhen(true)] out BrepRetainedRailImprint? imprint, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(intermediate);
        ValidateBlendRolloverTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        var targetFace = RequireFaceForQuery(support);
        _ = intermediate.RequireFaceForQuery(filletFace);
        var edge = intermediate.RequireEdgeForQuery(rail);
        imprint = null;
        if (edge.StartVertex is not { } from || edge.EndVertex is not { } to || from == to ||
            edge.Curve is not (Line3d or LineSegment3d or BSplineCurve) ||
            !intermediate.GetFaceEdgeIds(filletFace).Contains(rail))
            return false;
        try
        {
            var interval = edge.Interval;
            var spatial = BrepCurveGeometry.ToBoundedSpline(edge, 0).Reparameterize(interval);
            if (ReadCutterTrace(targetFace, spatial, spatial, tolerance, cancellationToken) is not { } trace ||
                !spatial.TryBoundLiftGap(trace.ParameterCurve, targetFace.Surface, out var gap, interval,
                    sufficientBound: tolerance, cancellationToken: cancellationToken) || !(gap <= tolerance))
                return false;
            var parts = ClassifyFaceCurve(support, trace, tolerance, cancellationToken).Intervals;
            if (parts is not [var section] || section.Parameters != interval ||
                section.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                section.Start.Classification is { Edge: null, Vertex: null } || section.End.Classification is { Edge: null, Vertex: null })
                return false;
            if (InstallTrimSection(support, spatial, trace, section, tolerance, cancellationToken) is not
                { NewFace: { } newFace } installed)
                return false;
            var inserted = installed.Body.GetEdge(installed.Edge);
            if (inserted.StartVertex is not { } a || inserted.EndVertex is not { } b || a == b ||
                installed.Body.GetVertex(a).Point.OffsetFrom(intermediate.GetVertex(from).Point).Length > tolerance ||
                installed.Body.GetVertex(b).Point.OffsetFrom(intermediate.GetVertex(to).Point).Length > tolerance)
                return false;
            imprint = new(installed.Body, newFace, installed.Edge, intermediate, rail);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
