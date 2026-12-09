// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular trim and feasible-point certificate in intersect/topology_solver/projected_bound.rs.

namespace TedToolkit.Geometry;

/// <summary>A projected-distance witness with its owning face and surface coordinates.</summary>
/// <param name="Face">The face ID in the queried snapshot.</param>
/// <param name="Location">The UV coordinates and spatial witness.</param>
public readonly record struct BrepProjectedFacePoint(BrepFaceId Face, BrepFacePoint Location);

public sealed partial class Brep
{
    /// <summary>Finds a farthest point on a bilinear face in an orthogonal projection.</summary>
    /// <param name="face">The ID of a face with a single exact rectangular trim.</param>
    /// <param name="target">The finite query point in model space.</param>
    /// <param name="projection">The parallel projection with a unit normal.</param>
    /// <param name="point">A maximizing corner and its model-space point on success.</param>
    /// <param name="distanceBounds">An outward enclosure of the maximum projected distance on success.</param>
    /// <returns>True when the face, projection, and numeric range admit a certificate.</returns>
    /// <remarks>The support must have a single clamped degree-one span on each axis. The corner
    /// with the lowest U, then lowest V, wins an exact distance tie.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    public bool TryFindFarthestProjectedPointOnFace(BrepFaceId face, Point3d target, PlaneProjection3d projection,
        out BrepFacePoint point, out ParameterInterval distanceBounds)
    {
        var entity = RequireFaceForQuery(face);
        return TryFindBilinearProjectedMaximum(entity, target, projection, out point, out distanceBounds);
    }

    /// <summary>Finds a point on a face whose projected distance is within an absolute tolerance of the maximum.</summary>
    /// <param name="face">The ID of the face to query.</param>
    /// <param name="target">The finite spatial query point.</param>
    /// <param name="projection">The orthogonal parallel projection.</param>
    /// <param name="distanceTolerance">The finite nonnegative allowed gap from the true maximum in model units.</param>
    /// <param name="point">A feasible face point and its UV coordinates on success.</param>
    /// <param name="distanceBounds">An enclosure of the maximum distance on success.</param>
    /// <param name="cancellationToken">Cancels candidate generation or certification.</param>
    /// <returns>True when the returned point is proved within the specified tolerance.</returns>
    /// <remarks>Rectangular trims support certified spline forms of degrees one through eight.
    /// Exactly affine faces can instead be certified over their closed, modeled boundaries.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryFindFarthestProjectedPointOnFace(BrepFaceId face, Point3d target, PlaneProjection3d projection,
        double distanceTolerance, out BrepFacePoint point, out ParameterInterval distanceBounds,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        point = default;
        distanceBounds = default;
        if (!IsProjectedFaceQueryValid(target, projection, distanceTolerance) || entity.ProceduralBlend is not null)
            return false;
        if (TryFindBilinearProjectedMaximum(entity, target, projection, out point, out distanceBounds))
            return true;
        if (!TryGetProjectedFaceCandidate(entity, target, projection.Axis, cancellationToken, out var hit, out var witnessDistance) ||
            !TryGetMaximumUpperLimit(witnessDistance.Min, distanceTolerance, out var limit) ||
            !entity.Surface.IsProjectedDistanceBounded(target, projection.Axis, limit, cancellationToken: cancellationToken))
        {
            var search = new ProjectedMaximumSearch(target, projection, cancellationToken);
            if (!search.TryAddAffineTrimmedFace(this, face, entity) ||
                !search.TryFinish(distanceTolerance, out var candidate, out distanceBounds))
                return false;
            point = new(candidate.SurfaceParameters!.Value, candidate.Point);
            return true;
        }
        point = hit;
        distanceBounds = new(witnessDistance.Min, limit);
        return true;
    }

    /// <summary>Finds a point within an absolute tolerance of the largest projected distance on this B-rep's faces.</summary>
    /// <param name="target">The finite spatial query point.</param>
    /// <param name="projection">The orthogonal parallel projection.</param>
    /// <param name="distanceTolerance">The finite nonnegative allowed gap from the true maximum in model units.</param>
    /// <param name="point">The winning face and its feasible UV witness on success.</param>
    /// <param name="distanceBounds">An enclosure of the maximum over all faces on success.</param>
    /// <param name="cancellationToken">Cancels candidate generation or certification.</param>
    /// <returns>True when every face is covered by the proof and a feasible winner was found.</returns>
    /// <remarks>Faces that may improve the incumbent require an exact rectangular spline trim or a certified affine
    /// boundary. This query covers the modeled faces. Dangling curves and isolated vertices are outside its domain.</remarks>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryFindFarthestProjectedPointOnFaces(Point3d target, PlaneProjection3d projection, double distanceTolerance,
        out BrepProjectedFacePoint point, out ParameterInterval distanceBounds, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        point = default;
        distanceBounds = default;
        if (!IsProjectedFaceQueryValid(target, projection, distanceTolerance) || _faces.Length == 0)
            return false;
        var search = new ProjectedMaximumSearch(target, projection, cancellationToken);
        if (!search.TryAddFaces(this) || !search.TryFinish(distanceTolerance, out var candidate, out distanceBounds))
            return false;
        point = new(candidate.Face!.Value, new(candidate.SurfaceParameters!.Value, candidate.Point));
        return true;
    }

    private bool TryGetProjectedFaceCandidate(BrepFace entity, Point3d target, Vector3d axis,
        CancellationToken cancellationToken, out BrepFacePoint point, out ParameterInterval distance)
    {
        point = default;
        distance = default;
        var domain = entity.Surface.ActiveSurfaceBounds;
        ReadOnlySpan<Point2d> corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        return HasExactRectangleTrim(entity, corners) &&
            entity.Surface.TryGetProjectedMaximumCandidate(target, axis, cancellationToken, out point, out distance);
    }

    private static bool IsProjectedFaceQueryValid(Point3d target, PlaneProjection3d projection, double tolerance) =>
        target.IsFinite && projection.IsOrthogonalParallel && tolerance >= 0 && double.IsFinite(tolerance);

    private static bool TryGetMaximumUpperLimit(double lower, double tolerance, out double limit)
    {
        limit = ((RoundedInterval)lower).TightAdd(tolerance).Low;
        // Round toward the witness to ensure the certified global gap does not exceed the request.
        return double.IsFinite(limit) && limit >= lower;
    }

    private bool TryFindBilinearProjectedMaximum(BrepFace entity, Point3d target, PlaneProjection3d projection,
        out BrepFacePoint point, out ParameterInterval distanceBounds)
    {
        point = default;
        distanceBounds = default;
        var surface = entity.Surface;
        if (!target.IsFinite || !projection.IsOrthogonalParallel ||
            surface.DegreeU != 1 || surface.DegreeV != 1 ||
            !IsSingleClampedSpan(surface.KnotsU) || !IsSingleClampedSpan(surface.KnotsV))
            return false;

        var domain = surface.ActiveSurfaceBounds;
        Span<Point2d> corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        if (!HasExactRectangleTrim(entity, corners))
            return false;

        // Positive weights keep the patch in the convex hull of these four feasible
        // controls. The norm after projection is convex, so no interior point exceeds them.
        ReadOnlySpan<int> uvCornerByControl = [0, 3, 1, 2];
        var controls = surface.ControlPoints;
        var best = 0;
        var bestBounds = ParameterInterval.Empty;
        for (var index = 0; index < controls.Length; index++)
        {
            if (!AffineCurveBounds.TryGetProjectedDistance(controls[index], target, projection.Axis, out var bounds))
                return false;
            if (index != 0)
            {
                if (bounds.Max < bestBounds.Min)
                    continue;
                if (bounds.Min <= bestBounds.Max)
                {
                    if (!TryCompareProjectedDistances(controls[index], controls[best], target, projection.Axis, out var comparison))
                        return false;
                    if (comparison <= 0)
                        continue;
                }
            }
            best = index;
            bestBounds = bounds;
        }

        point = new(corners[uvCornerByControl[best]], controls[best]);
        distanceBounds = bestBounds;
        return true;
    }

    private bool HasExactRectangleTrim(BrepFace face, ReadOnlySpan<Point2d> corners)
    {
        if (face.Loops.Length != 1)
            return false;
        var loop = GetLoop(face.Loops[0]);
        if (loop.TrimCount != 4)
            return false;

        var used = 0;
        var first = -1;
        var previous = -1;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (!TryGetTrimCorners(trim.ParameterCurve, corners, out var start, out var end))
                return false;
            if (trim.IsReversed)
                (start, end) = (end, start);
            var edge = (start + 1) % 4 == end ? start : (end + 1) % 4 == start ? end : -1;
            if (edge < 0 || (used & (1 << edge)) != 0 || (i != 0 && previous != start))
                return false;
            used |= 1 << edge;
            if (i == 0)
                first = start;
            previous = end;
        }
        return used == 15 && previous == first;
    }

    private static bool TryGetTrimCorners(ICurve3d curve, ReadOnlySpan<Point2d> corners, out int first, out int last)
    {
        first = last = -1;
        if (curve is BoundedUvCurve bounded)
        {
            if (bounded.Source is Line3d line)
            {
                first = FindLineCorner(corners, line, bounded.DomainStart);
                last = FindLineCorner(corners, line, bounded.DomainEnd);
                return first >= 0 && last >= 0;
            }
            if (bounded.DomainStart != bounded.Source.DomainStart || bounded.DomainEnd != bounded.Source.DomainEnd)
                return false;
            curve = bounded.Source;
        }

        var endpoints = curve switch
        {
            LineSegment3d segment => (segment.Start, segment.End),
            BSplineCurve { Degree: 1 } spline when IsSingleClampedSpan(spline.Knots) &&
                spline.Weights.IndexOfAnyExcept(1d) < 0 => (spline.ControlPoints[0], spline.ControlPoints[1]),
            BSplineCurve2d { Degree: 1 } spline when IsSingleClampedSpan(spline.Knots) =>
                (InSpace(spline.ControlPoints[0]), InSpace(spline.ControlPoints[1])),
            HomogeneousBSplineCurve2d { Degree: 1 } spline when IsSingleClampedSpan(spline.Knots) &&
                spline.ControlPoints[0].Weight == 1 && spline.ControlPoints[1].Weight == 1 =>
                (InSpace(new(spline.ControlPoints[0].Numerator.X, spline.ControlPoints[0].Numerator.Y)),
                 InSpace(new(spline.ControlPoints[1].Numerator.X, spline.ControlPoints[1].Numerator.Y))),
            _ => ((Point3d, Point3d)?)null,
        };
        if (endpoints is not { } pair)
            return false;
        first = corners.IndexOf(new Point2d(pair.Item1.X, pair.Item1.Y));
        last = corners.IndexOf(new Point2d(pair.Item2.X, pair.Item2.Y));
        return first >= 0 && last >= 0;

        static Point3d InSpace(Point2d p) => new(p.X, p.Y, 0);
    }

    private static int FindLineCorner(ReadOnlySpan<Point2d> corners, Line3d line, double parameter)
    {
        for (var i = 0; i < corners.Length; i++)
        {
            if (Matches(line.Origin.X, line.Direction.X, parameter, corners[i].X) &&
                Matches(line.Origin.Y, line.Direction.Y, parameter, corners[i].Y))
                return i;
        }
        return -1;

        static bool Matches(double origin, double direction, double parameter, double coordinate) =>
            AffineCurveBounds.AreSignedProductsZero([(origin, 1, false), (direction, parameter, false), (coordinate, 1, true)]);
    }

    private static bool IsSingleClampedSpan(ReadOnlySpan<double> knots) =>
        knots is [var a, var b, var c, var d] && a == b && c == d && b < c && double.IsFinite(c - b);

    private static bool TryCompareProjectedDistances(Point3d first, Point3d second, Point3d target, Vector3d axis, out int comparison)
    {
        comparison = 0;
        if (!TryGetCrossSquare(first, out var a) || !TryGetCrossSquare(second, out var b))
            return false;
        var difference = FloatingPointExpansion.Subtract(a, b);
        if (!AllFinite(difference))
            return false;
        comparison = FloatingPointExpansion.Sign(difference);
        return true;

        // Both projected distances are |view| times the cross-product length.
        bool TryGetCrossSquare(Point3d position, out double[] square)
        {
            square = [];
            if (!FloatingPointExpansion.TryCross(axis, position.OffsetFrom(default), out var pointCross) ||
                !FloatingPointExpansion.TryCross(axis, target.OffsetFrom(default), out var targetCross))
                return false;
            return Accumulate(FloatingPointExpansion.Subtract(pointCross.X, targetCross.X), ref square) &&
                Accumulate(FloatingPointExpansion.Subtract(pointCross.Y, targetCross.Y), ref square) &&
                Accumulate(FloatingPointExpansion.Subtract(pointCross.Z, targetCross.Z), ref square);
        }

        static bool Accumulate(double[] component, ref double[] square)
        {
            foreach (var part in component)
            {
                if (!FloatingPointExpansion.TryScale(component, part, out var product))
                    return false;
                square = FloatingPointExpansion.Add(square, product);
            }
            return AllFinite(square);
        }

        static bool AllFinite(double[] terms) => Array.TrueForAll(terms, double.IsFinite);
    }
}
