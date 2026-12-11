// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts session/surface.rs::insert_surface_intersection_topology and the two owning base arenas.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The updated base bodies and their local edges corresponding to the two supplied fillet rails.</summary>
public sealed record BrepSurfaceFilletRails(Brep FirstBase, BrepEdgeId FirstRail, Brep SecondBase, BrepEdgeId SecondRail);

public sealed partial class Brep
{
    /// <summary>Imprints the two opposite open rails of a constructed fillet face on their respective supports.</summary>
    /// <remarks>For two faces on one base, pass the same body twice. The result contains the final shared snapshot
    /// on both sides. This form accepts the two complete longitudinal rails of a circular-section translation on distinct support faces.</remarks>
    public bool TryInsertSurfaceFilletRails(BrepFaceId firstFace, Brep secondBase, BrepFaceId secondFace,
        Brep filletBody, BrepFaceId filletFace, BrepEdgeId firstRail, BrepEdgeId secondRail,
        [NotNullWhen(true)] out BrepSurfaceFilletRails? result, double tolerance = DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(secondBase);
        ArgumentNullException.ThrowIfNull(filletBody);
        ValidateBlendRolloverTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        _ = RequireFaceForQuery(firstFace);
        _ = secondBase.RequireFaceForQuery(secondFace);
        var patch = filletBody.RequireFaceForQuery(filletFace);
        var a = filletBody.RequireEdgeForQuery(firstRail);
        var b = filletBody.RequireEdgeForQuery(secondRail);
        var shared = ReferenceEquals(this, secondBase);
        if ((shared && firstFace == secondFace) || firstRail == secondRail ||
            a.StartVertex is not { } start || a.EndVertex is not { } end ||
            start == b.StartVertex || start == b.EndVertex || end == b.StartVertex || end == b.EndVertex ||
            !ExactRoundBuilder.IsExtrudedRoundRailPair(patch.Surface, a, b, tolerance, cancellationToken))
            return false;
        if (!TryImprintRetainedFilletRail(firstFace, filletBody, filletFace, firstRail, out var first,
                tolerance, cancellationToken))
            return false;
        var next = shared ? first.Target : secondBase;
        if (!next.TryImprintRetainedFilletRail(secondFace, filletBody, filletFace, secondRail, out var second,
                tolerance, cancellationToken))
            return false;
        result = new(shared ? second.Target : first.Target, first.TargetRail, second.Target, second.TargetRail);
        return true;
    }
}

public static partial class ExactRoundBuilder
{
    internal static bool IsExtrudedRoundRailPair(BSplineSurface surface, BrepEdge first, BrepEdge second,
        double tolerance, CancellationToken cancellationToken)
    {
        if (!TryReadExtrusionRate(surface, tolerance / 8, out var rate))
        {
            surface = surface.SwapUV();
            if (!TryReadExtrusionRate(surface, tolerance / 8, out rate))
                return false;
        }
        var domain = surface.ActiveSurfaceBounds;
        var section = surface.CreateIsoCurveAtV(domain.V.Min);
        if (!section.TryReadOffsetCircle(tolerance / 8, out var circle, out _) ||
            !surface.LiesOnAnalyticSupport(new CylinderSurface3d(circle.Frame, circle.Radius)) ||
            !rate.TryNormalizeDirection(out var direction) || Math.Abs(direction.Dot(circle.Frame.ZAxis)) < 1 - 1e-10)
            return false;
        var low = Ruling(domain.U.Min);
        var high = Ruling(domain.U.Max);
        return (Matches(low, first) && Matches(high, second)) || (Matches(low, second) && Matches(high, first));

        LineSegment3d Ruling(double u) => new(surface.Evaluate(u, domain.V.Min), surface.Evaluate(u, domain.V.Max));

        bool Matches(LineSegment3d ruling, BrepEdge edge)
        {
            var start = edge.Curve.Evaluate(edge.Interval.Min);
            var reversed = start.OffsetFrom(ruling.End).Length < start.OffsetFrom(ruling.Start).Length;
            return CurveProximity.TryBoundLineGap(ruling, new(0, 1), edge.Curve, edge.Interval, reversed,
                cancellationToken, out var gap) && gap <= tolerance;
        }
    }
}