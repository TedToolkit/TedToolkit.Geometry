// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed fillet's rail and end cuts before the merge in blend/fillet_executive/session.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A shell with two trimmed rounds and one open mixed corner.</summary>
/// <param name="Body">The edited snapshot before the mixed corner is filled.</param>
/// <param name="Corner">The original corner vertex in this snapshot.</param>
/// <param name="OriginalSide">The portion of the opening on the original side edge.</param>
public sealed record MixedCornerOpenShell(Brep Body, BrepVertexId Corner, BrepEdgeId OriginalSide);

public static partial class ExactRoundBuilder
{
    /// <summary>Trims two prepared round supports and the source body into one shell with a mixed corner opening.</summary>
    /// <param name="body">The original solid with one connected material shell.</param>
    /// <param name="roles">The incident edge roles in that body.</param>
    /// <param name="crossingRound">The bounded round chart for the edge that meets the original side.</param>
    /// <param name="extendingRound">The bounded round chart for the edge that meets the continued side.</param>
    /// <param name="opening">The open shell and the topology needed to close it on success.</param>
    /// <param name="modelTolerance">The finite positive model-space tolerance for cuts, joins, and lifts.</param>
    /// <param name="cancellationToken">Cancels geometry, topology, and trim certification.</param>
    /// <returns>True when the cuts form a shell with exactly the four expected open rim edges.</returns>
    /// <remarks>The two rounds meet three planar host faces and end on distinct cap faces. A curved cap
    /// uses the section and its paired UV curves at the two original cap edges. The round charts include both
    /// the corner contacts and the cap sections.</remarks>
    /// <exception cref="ArgumentNullException">The body, either round, or a round's support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance, rail side, offset, or axis is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryCreateMixedCornerOpenShell(Brep body, MixedCornerSideRoles roles,
        MixedCornerRoundSupport crossingRound, MixedCornerRoundSupport extendingRound,
        [NotNullWhen(true)] out MixedCornerOpenShell? opening, double modelTolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        opening = null;
        if (!TryCreateMixedCornerRim(body, roles, crossingRound, extendingRound, out var rim,
                modelTolerance, cancellationToken) ||
            !TryReadMixedCornerFaces(body, roles, out var crossingWall, out var extendingWall) ||
            !TryReadSector(body, roles.CrossingRound, out var a) || !TryReadSector(body, roles.ExtendingRound, out var b) ||
            !TryCommonFace(a, b, out var common) || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            if (!TryReadMixedShellRound(body, roles.Vertex, roles.CrossingRound, common, crossingWall, crossingRound,
                    rim.CrossingSection, cornerStartsOnCommon: false, modelTolerance, cancellationToken, out var crossing) ||
                !TryReadMixedShellRound(body, roles.Vertex, roles.ExtendingRound, common, extendingWall, extendingRound,
                    rim.ExtendingSection, cornerStartsOnCommon: true, modelTolerance, cancellationToken, out var extending) ||
                crossing.Cap.Id == extending.Cap.Id ||
                !TryChartOpenBlendPlanes(body, [common, crossingWall, extendingWall, crossing.Cap.Id, extending.Cap.Id],
                    modelTolerance, out var host))
                return false;

            return new MixedShellAssembly(host, roles, common, rim, modelTolerance, cancellationToken)
                .TryAssemble(crossing, extending, out opening);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private sealed record MixedShellRound(BrepFaceId Wall, BrepVertexId FarVertex, OpenCapSite Cap,
        CoonsCornerSide CommonRail, CoonsCornerSide WallRail, CoonsCornerSide FarSection, CoonsCornerSide CornerSection,
        bool CornerStartsOnCommon, BSplineCurve? FarCapTrim);

    private static bool TryReadMixedShellRound(Brep body, BrepVertexId corner, BrepEdgeId edge, BrepFaceId common,
        BrepFaceId wall, MixedCornerRoundSupport round, CoonsCornerSide section, bool cornerStartsOnCommon, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out MixedShellRound? result)
    {
        result = null;
        var original = body.GetEdge(edge);
        var farVertex = original.StartVertex == corner ? original.EndVertex : original.StartVertex;
        if (farVertex is not { } far ||
            !TryReadOpenCap(body, common, wall, edge, far, out var cap) ||
            !TryChartOpenBlendPlanes(body, [cap.Id], tolerance, out var charted))
            return false;

        var capSupport = charted.GetFace(cap.Id).Surface;
        var plane = AffineSurfaceChart.TryCreate(capSupport, out var chart) ? OpenBlendPlane(chart) : null;
        var commonRail = ReadRimRail(round, common: true);
        var wallRail = ReadRimRail(round, common: false);
        var sharp = body.GetVertex(far).Point;
        var trace = section.Support!;
        var uvStart = trace.EvaluateUv(trace.DomainStart);
        var uvEnd = trace.EvaluateUv(trace.DomainEnd);
        var nearCommon = cornerStartsOnCommon ? uvStart : uvEnd;
        var nearWall = cornerStartsOnCommon ? uvEnd : uvStart;
        if (!TryReadRail(commonRail, nearCommon, cap.First, cap.FirstEnd, out var onCommon, out var first) ||
            !TryReadRail(wallRail, nearWall, cap.Second, cap.SecondEnd, out var onWall, out var second))
            return false;

        CoonsCornerSide rib;
        BSplineCurve? capTrim = null;
        if (plane is not null)
        {
            if (!TryIntersectRimPlane(round.Surface, plane, second, first, tolerance, cancellationToken, out rib))
                return false;
        }
        else
        {
            var intersections = SurfaceIntersections.IntersectSplines(round.Surface, round.Surface.ActiveSurfaceBounds,
                capSupport, capSupport.ActiveSurfaceBounds, tolerance);
            if (!TrySelectRimIntersection(intersections, second, first, tolerance, cancellationToken, out var hit,
                    out var interval, out var reverse))
                return false;
            rib = SliceRimSide(hit.Curve, hit.FirstParameters, round.Surface, interval, reverse, isFaceSide: false);
            capTrim = hit.SecondParameters.Extract(interval);
            if (reverse)
                capTrim = capTrim.Reverse();
        }
        result = new(wall, far, cap, onCommon, onWall, rib, section, cornerStartsOnCommon, capTrim);
        return true;

        bool TryReadRail(MixedRimRail rail, Point2d near, BrepEdgeId connector, Point3d capEnd,
            out CoonsCornerSide cut, out Point3d contact)
        {
            cut = default;
            contact = default;
            cancellationToken.ThrowIfCancellationRequested();
            double from;
            if (plane is not null)
            {
                var hits = rail.Curve.IntersectPlane(new(plane.Origin, plane.Normal), coplanarTolerance: tolerance / 8);
                if (hits.Length != 1 || hits[0].Parameters.Length != 0 ||
                    !IsOnSegment(hits[0].Point, sharp, capEnd, tolerance))
                    return false;
                from = hits[0].Parameters.Min;
                contact = hits[0].Point;
            }
            else
            {
                var guide = body.GetEdge(connector);
                if (ReadMixedCornerEdgeSpline(guide) is not { } spline)
                    return false;
                var hits = rail.Curve.IntersectCurve(spline, tolerance);
                if (hits.Points.Length != 1 || hits.LinearOverlaps.Length != 0 || hits.CurvedOverlaps.Length != 0 ||
                    hits.Points[0].Distance > tolerance || hits.Points[0].SecondPoint.OffsetFrom(sharp).Length <= tolerance ||
                    hits.Points[0].SecondPoint.OffsetFrom(capEnd).Length <= tolerance)
                    return false;
                from = hits.Points[0].FirstParameter;
                contact = hits.Points[0].FirstPoint;
            }
            var to = rail.FixedU ? near.Y : near.X;
            if (!rail.Domain.Contains(to) || from == to)
                return false;
            var interval = new ParameterInterval(from, to);
            var a = rail.At(interval.Min);
            var b = rail.At(interval.Max);
            var uv = new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)).ToBSplineCurve().Reparameterize(interval);
            var curve = rail.Curve.Extract(interval);
            if (from > to)
            {
                curve = curve.Reverse();
                uv = uv.Reverse();
            }
            cut = new(curve, new(round.Surface, uv));
            return true;
        }
    }
}
