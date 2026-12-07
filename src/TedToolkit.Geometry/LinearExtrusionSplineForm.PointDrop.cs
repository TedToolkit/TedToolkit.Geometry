// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_extrusion/p1.rs::drop_point_fast and step_inversion.

namespace TedToolkit.Geometry;

public sealed partial class LinearExtrusionSplineForm
{
    /// <summary>Drops a point onto the bounded extrusion in its authored parameters.</summary>
    /// <param name="target">The finite point to drop.</param>
    /// <param name="drop">The selected point and original parameters on success.</param>
    /// <param name="mode">The geometric acceptance condition. On-surface mode inverts a point within tolerance.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space acceptance tolerance for an on-surface drop.</param>
    /// <param name="preferredParameters">An optional authored parameter pair for choosing an equivalent solution.</param>
    /// <param name="cancellationToken">Cancels between curve queries.</param>
    /// <returns>Whether a drop satisfying the mode was found.</returns>
    /// <remarks>Closest and on-surface drops project to the sweep axis, clamp the height, and solve the
    /// profile over the portions with each height constraint. Normal drops use the spline surface's normal solver.</remarks>
    /// <exception cref="ArgumentException">The point or preferred parameters are nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The mode or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A projection exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public bool TryDropPoint(Point3d target, out SurfacePointDrop drop, SurfacePointDropMode mode = SurfacePointDropMode.Closest,
        double distanceTolerance = 1e-8, Point2d? preferredParameters = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (preferredParameters is { } preference && (!double.IsFinite(preference.X) || !double.IsFinite(preference.Y)))
            throw new ArgumentException("The preferred parameters must be finite.", nameof(preferredParameters));
        if (mode is < SurfacePointDropMode.Closest or > SurfacePointDropMode.OnSurface)
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));

        var hint = preferredParameters is { } preferred ? AnalyticDomain.Clamp(preferred) : (Point2d?)null;
        var mappedHint = hint is { } bounded ? ToSplineParameters(bounded) : (Point2d?)null;
        drop = default;
        if (mode == SurfacePointDropMode.Normal)
        {
            if (!Spline.TryDropPoint(target, out var splineDrop, mode: mode, distanceTolerance: distanceTolerance,
                    preferredParameters: mappedHint))
                return false;
            var parameters = ToAnalyticParameters(splineDrop.Parameters);
            var point = _extrusion.Evaluate(parameters.X, parameters.Y);
            drop = new(parameters, point, ReadDistance(point), splineDrop.HasMultipleSolutions);
            return true;
        }

        var translation = _extrusion.TranslationPerUnit;
        if (!translation.TryGetLengthAndDirection(out var speed, out var axis) || !double.IsFinite(speed))
            throw new ArithmeticException("The sweep axis exceeds the finite range.");

        var height = AnalyticDomain.V;
        var profile = SwapsAxes ? Spline.CreateIsoCurveAtU(height.Min) : Spline.CreateIsoCurveAtV(height.Min);
        var profileRange = SplineProfileInterval;
        var upperTarget = target.Along(translation, -height.Length);
        if (!upperTarget.IsFinite)
            throw new ArithmeticException("The translated target exceeds the finite range.");
        var scale = Math.Max(1, target.MaximumMagnitude);
        foreach (var point in profile.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        var tieTolerance = 32 * 2.220446049250313e-16 * scale;
        var options = new CurvePointSearchOptions(DistanceTolerance: tieTolerance);
        var projection = PlaneProjection3d.Parallel(target, axis);
        var cuts = new SortedSet<double> { profileRange.Min, profileRange.Max };
        AddCuts(target);
        AddCuts(upperTarget);

        var best = new SurfacePointDrop(default, default, double.PositiveInfinity, false);
        var left = profileRange.Min;
        foreach (var right in cuts)
        {
            if (right <= left)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var interval = new ParameterInterval(left, right);
            var sampleHeight = AxialOffset(profile.Evaluate(interval.Midpoint));
            var candidates = sampleHeight <= 0 ? profile.SolvePointInSpans(target, options, interval) :
                sampleHeight >= height.Length ? profile.SolvePointInSpans(upperTarget, options, interval) :
                profile.SolveProjectedPoint(target, projection, options, interval);
            foreach (var candidate in candidates)
            {
                var parameter = candidate.Parameters.Min;
                if (candidate.IsRange && mappedHint is { } uv)
                    parameter = candidate.Parameters.Clamp(SwapsAxes ? uv.Y : uv.X);
                Consider(parameter, candidate.IsRange);
            }
            Consider(left, false);
            Consider(right, false);
            left = right;
        }

        if (!double.IsFinite(best.Distance))
            return false;
        drop = best;
        return true;

        void AddCuts(Point3d planePoint)
        {
            foreach (var contact in profile.IntersectPlane(new(planePoint, axis)))
            {
                cuts.Add(contact.Parameters.Min);
                cuts.Add(contact.Parameters.Max);
            }
        }

        double AxialOffset(Point3d basePoint)
        {
            var offset = target.OffsetFrom(basePoint).Dot(axis) / speed;
            return double.IsNaN(offset) ? throw new ArithmeticException("The axial projection exceeds the finite range.") : offset;
        }

        void Consider(double parameter, bool range)
        {
            var offset = Math.Clamp(AxialOffset(profile.Evaluate(parameter)), 0, height.Length);
            var v = height.Clamp(height.Min + offset);
            var authored = ToAnalyticParameters(SwapsAxes ? new(v, parameter) : new(parameter, v));
            var point = _extrusion.Evaluate(authored.X, authored.Y);
            var distance = ReadDistance(point);
            if (mode == SurfacePointDropMode.OnSurface && distance > distanceTolerance)
                return;
            if (distance < best.Distance - tieTolerance)
            {
                best = new(authored, point, distance, range);
                return;
            }
            if (distance > best.Distance + tieTolerance)
                return;

            var distinct = Math.Abs(authored.X - best.Parameters.X) > 1e-12 * (1 + AnalyticDomain.Width) ||
                Math.Abs(authored.Y - best.Parameters.Y) > 1e-12 * (1 + height.Length);
            var multiple = best.HasMultipleSolutions || range || distinct;
            var prefer = hint is { } requested
                ? HintDistance(authored, requested) < HintDistance(best.Parameters, requested)
                : authored.X < best.Parameters.X || authored.X == best.Parameters.X && authored.Y < best.Parameters.Y;
            best = prefer ? new(authored, point, distance, multiple) : best with { HasMultipleSolutions = multiple };
        }

        double HintDistance(Point2d uv, Point2d desired) =>
            Math.Abs(uv.X - desired.X) / AnalyticDomain.Width + Math.Abs(uv.Y - desired.Y) / height.Length;

        double ReadDistance(Point3d point)
        {
            var distance = point.OffsetFrom(target).Length;
            return double.IsFinite(distance) ? distance : throw new ArithmeticException("The point distance exceeds the finite range.");
        }
    }
}

public sealed partial class LinearExtrusionSurface3d
{
    /// <summary>Drops a spatial point onto an exact bounded form of this extrusion.</summary>
    /// <param name="target">The finite point to drop.</param>
    /// <param name="domain">The original positive-width profile and translation intervals.</param>
    /// <param name="drop">The selected point and authored parameters on success.</param>
    /// <param name="mode">The geometric acceptance condition.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space tolerance for an on-surface drop.</param>
    /// <param name="preferredParameters">An optional authored parameter pair for selecting an equivalent solution.</param>
    /// <param name="cancellationToken">Cancels the projection.</param>
    /// <returns>Whether a drop satisfying the mode was found.</returns>
    /// <remarks>Reuse a <see cref="LinearExtrusionSplineForm"/> when dropping several points over the same rectangle.</remarks>
    public bool TryDropPoint(Point3d target, Bounds2d domain, out SurfacePointDrop drop,
        SurfacePointDropMode mode = SurfacePointDropMode.Closest, double distanceTolerance = 1e-8,
        Point2d? preferredParameters = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return ToMappedSplineForm(domain).TryDropPoint(target, out drop, mode, distanceTolerance, preferredParameters, cancellationToken);
    }
}
