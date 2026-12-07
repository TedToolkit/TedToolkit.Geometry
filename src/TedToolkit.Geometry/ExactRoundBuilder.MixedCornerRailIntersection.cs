// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts calc_rail_int_extended_edgeuse in SolidCore's blend/fillet_geom/p4.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A mixed round section and its endpoint on the original trimmed face.</summary>
/// <param name="Face">The original face admitting the endpoint on its trim or continued side edge.</param>
/// <param name="Section">The spatial section and its UV curves on the round and extended side support, respectively.</param>
/// <param name="SectionParameter">The parameter of the accepted endpoint.</param>
/// <param name="Contact">The endpoint and its parameters on the round and extended support.</param>
public sealed record MixedCornerRailIntersection(BrepFaceId Face, SplineSurfaceIntersectionCurve Section,
    double SectionParameter, SurfaceIntersectionSample Contact);

public static partial class ExactRoundBuilder
{
    /// <summary>Finds where the extending round meets the continued side of a mixed corner.</summary>
    /// <param name="body">The original unrounded body.</param>
    /// <param name="roles">The roles resolved on that body.</param>
    /// <param name="support">The continued side support prepared from those roles.</param>
    /// <param name="extendingRound">The bounded round surface on the extending edge.</param>
    /// <param name="intersection">The chosen section and endpoint on success.</param>
    /// <param name="modelTolerance">The finite positive tolerance for the section and its lifts.</param>
    /// <param name="cancellationToken">Cancels before and after geometric intersection and during selection.</param>
    /// <returns>True when an endpoint of the longest section belongs to the original trimmed face or its continued side edge.</returns>
    /// <remarks>The lifted section comes from the round and continued support. An endpoint outside the original
    /// face can qualify on the straight extension of its side edge past the corner, within the prepared
    /// extension distance and on the original plane. Membership uses ten times the section tolerance.
    /// If both endpoints qualify, the section start is used.</remarks>
    /// <exception cref="ArgumentNullException">The body, support, or round surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryFindMixedCornerExtendedRailIntersection(Brep body, MixedCornerSideRoles roles,
        MixedCornerSupportExtension support, BSplineSurface extendingRound,
        [NotNullWhen(true)] out MixedCornerRailIntersection? intersection, double modelTolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(support);
        ArgumentNullException.ThrowIfNull(extendingRound);
        var contactTolerance = 10 * modelTolerance;
        if (!(modelTolerance > 0 && double.IsFinite(contactTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        intersection = null;
        var geometry = support.Geometry;
        if (geometry is null || geometry.Failure.HasValue ||
            !TryReadMixedCornerFaces(body, roles, out var sideFace, out var onFace) || sideFace != support.Face)
            return false;

        try
        {
            var side = ReadContinuedRimSupport(geometry);
            if (side is null)
                return false;
            var sections = SurfaceIntersections.IntersectSplines(extendingRound, extendingRound.ActiveSurfaceBounds,
                side, geometry.Domain, modelTolerance);
            cancellationToken.ThrowIfCancellationRequested();
            if (!sections.Overlaps.IsEmpty)
                return false;
            SplineSurfaceIntersectionCurve? chosen = null;
            var length = 0d;
            foreach (var candidate in sections.Curves)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var candidateLength = candidate.Curve.GetArcLength();
                if (candidateLength > length)
                    (chosen, length) = (candidate, candidateLength);
            }
            if (chosen is not { } section)
                return false;
            var spatial = section.Curve;
            return TryReadContact(spatial.DomainStart, out intersection) ||
                TryReadContact(spatial.DomainEnd, out intersection);

            bool TryReadContact(double parameter, [NotNullWhen(true)] out MixedCornerRailIntersection? result)
            {
                cancellationToken.ThrowIfCancellationRequested();
                result = null;
                var point = spatial.Evaluate(parameter);
                var liesOnFace = body.ClosestPointOnFace(onFace, point, contactTolerance) is { } witness &&
                    witness.Distance <= contactTolerance;
                if (!liesOnFace && !LiesOnContinuedSide(point))
                    return false;
                var a = section.FirstParameters.Evaluate(parameter);
                var b = section.SecondParameters.Evaluate(parameter);
                result = new(onFace, section, parameter, new(point, new(a.X, a.Y), new(b.X, b.Y)));
                return true;
            }

            bool LiesOnContinuedSide(Point3d point)
            {
                var edge = body.GetEdge(roles.SideEdge);
                var farEnd = edge.StartVertex == roles.Vertex ? edge.EndVertex : edge.StartVertex;
                if (farEnd is not { } far || body.GetFace(onFace).Plane is not { } plane ||
                    ReadMixedCornerEdgeSpline(edge) is not { Degree: 1 } line || line.ControlPoints.Length != 2)
                    return false;

                var corner = body.GetVertex(roles.Vertex).Point;
                if (!body.GetVertex(far).Point.OffsetFrom(corner).TryNormalizeDirection(out var direction))
                    return false;
                var displacement = point.OffsetFrom(corner);
                var distance = -displacement.Dot(direction);
                return distance > 0 && distance - contactTolerance <= support.Distance &&
                    displacement.Cross(direction).Length <= contactTolerance &&
                    plane.TryDropPoint(point, out var drop) && drop.Distance <= contactTolerance;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }
}
