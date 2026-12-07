// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts drop_dir, exit_fraction, step and probe in intersect/surface_intersector/tangent_tracer.rs.

namespace TedToolkit.Geometry;

/// <summary>Controls the geometric constraints of a local surface contact trace.</summary>
public enum SplineContactTraceMode
{
    /// <summary>Keep both surface positions together and both normals parallel.</summary>
    Tangent,
    /// <summary>Follow intersecting positions with unrestricted normals. Direction probes check that the surfaces meet within rounding.</summary>
    Crossing,
}

/// <summary>The outcome of a local predictor and corrector step.</summary>
public enum SplineContactStepStatus
{
    /// <summary>No forward point could be resolved at the given step length.</summary>
    Unresolved,
    /// <summary>A forward point in the working charts was resolved.</summary>
    Advanced,
    /// <summary>A forward point at the exit boundary of a working chart was resolved.</summary>
    ReachedBoundary,
    /// <summary>The requested direction leaves a working chart from its current boundary.</summary>
    HeadingOut,
}

/// <summary>A forward contact point or the reason the step ended.</summary>
/// <param name="Status">The outcome of the step.</param>
/// <param name="Contact">The next midpoint and both UV witnesses when a point was resolved.</param>
public readonly record struct SplineContactStep(SplineContactStepStatus Status, SplineTangentContact? Contact = null);

/// <summary>The outcome of a directional probe in the contact's tangent plane.</summary>
/// <param name="IsLocallyCoincident">Whether the sampled directions indicate a shared surface region.</param>
/// <param name="Directions">Distinct outgoing unit directions in the model. Empty when a region or no directions were found.</param>
public readonly record struct SplineContactProbe(bool IsLocallyCoincident, ReadOnlyMemory<Vector3d> Directions);

public static partial class SurfaceIntersections
{
    /// <summary>Advances a surface contact by a model-space distance in a specified direction.</summary>
    /// <param name="first">The first spline surface.</param>
    /// <param name="firstDomain">Its bounded working rectangle.</param>
    /// <param name="second">The second spline surface.</param>
    /// <param name="secondDomain">Its bounded working rectangle.</param>
    /// <param name="firstParameters">The starting UV witness on the first surface.</param>
    /// <param name="secondParameters">The starting UV witness on the second surface.</param>
    /// <param name="direction">A nonzero finite model-space direction. Its length is ignored.</param>
    /// <param name="distance">The finite positive requested model-space step length.</param>
    /// <param name="mode">Whether to require parallel normals after correction.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels the corrector.</param>
    /// <returns>The corrected point with original chart coordinates, or a boundary or numerical outcome.</returns>
    /// <exception cref="ArgumentNullException">Either spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, parameter, direction, distance, mode, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineContactStep AdvanceSplineContact(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        Point2d firstParameters, Point2d secondParameters, Vector3d direction, double distance, SplineContactTraceMode mode,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        if (!direction.TryNormalizeDirection(out var tangent))
            throw new ArgumentOutOfRangeException(nameof(direction));
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var search = CreateContactSearch(first, firstDomain, second, secondDomain, firstParameters, secondParameters, mode, tolerance, cancellationToken);
        if (!search.TryRead(new(firstParameters, secondParameters), out var from))
            return default;
        var status = search.Step(from, tangent, distance, mode, GetNormalSign(from), out var next);
        return new(status, status is SplineContactStepStatus.Advanced or SplineContactStepStatus.ReachedBoundary ? next.ToContact() : null);
    }

    /// <summary>Samples the tangent plane for crossing or tangential directions from a paired contact.</summary>
    /// <param name="first">The first spline surface.</param>
    /// <param name="firstDomain">Its bounded working rectangle.</param>
    /// <param name="second">The second spline surface.</param>
    /// <param name="secondDomain">Its bounded working rectangle.</param>
    /// <param name="firstParameters">The UV witness on the first surface.</param>
    /// <param name="secondParameters">The UV witness on the second surface.</param>
    /// <param name="mode">Whether to require parallel normals or check a crossing against the rounding-level meeting test.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels probing and correction.</param>
    /// <returns>A local coincidence indication, or the distinct directions found in the 24 samples.</returns>
    /// <remarks>A singular input chart can leave the probe without any usable direction.</remarks>
    /// <exception cref="ArgumentNullException">Either spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, parameter, mode, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineContactProbe ProbeSplineContactDirections(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        Point2d firstParameters, Point2d secondParameters, SplineContactTraceMode mode, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        var search = CreateContactSearch(first, firstDomain, second, secondDomain, firstParameters, secondParameters, mode, tolerance, cancellationToken);
        return search.TryRead(new(firstParameters, secondParameters), out var station)
            ? search.Probe(station, mode, GetNormalSign(station)) : default;
    }

    private static SplineContactSearch CreateContactSearch(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        Point2d firstParameters, Point2d secondParameters, SplineContactTraceMode mode, double tolerance, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        ValidateSectionTolerance(tolerance);
        if (!firstParameters.IsFinite || !firstDomain.Contains(firstParameters))
            throw new ArgumentOutOfRangeException(nameof(firstParameters));
        if (!secondParameters.IsFinite || !secondDomain.Contains(secondParameters))
            throw new ArgumentOutOfRangeException(nameof(secondParameters));
        if (mode is not (SplineContactTraceMode.Tangent or SplineContactTraceMode.Crossing))
            throw new ArgumentOutOfRangeException(nameof(mode));
        cancellationToken.ThrowIfCancellationRequested();
        return new(first, firstDomain, second, secondDomain, tolerance, cancellationToken);
    }

    private sealed partial class SplineContactSearch
    {
        public SplineContactStepStatus Step(ContactStation from, Vector3d tangent, double length, SplineContactTraceMode mode,
            double sign, out ContactStation next)
        {
            Cancellation.ThrowIfCancellationRequested();
            next = default;
            Span<double> displacement = stackalloc double[4];
            if (!TryDropDirection(from, tangent, displacement))
                return SplineContactStepStatus.Unresolved;
            for (var i = 0; i < displacement.Length; i++)
            {
                displacement[i] *= length;
                if (!double.IsFinite(displacement[i]))
                    return SplineContactStepStatus.Unresolved;
            }

            HeldCoordinate? along = null;
            HeldCoordinate? otherAlong = null;
            for (var i = 0; i < displacement.Length; i++)
            {
                var range = Range(i);
                var at = Coordinate(from.Site, i);
                var delta = displacement[i];
                var slack = 1e-10 * (1 + range.Length);
                if (!(at >= range.Max - slack && delta > 0 || at <= range.Min + slack && delta < 0))
                    continue;
                var component = i & ~1;
                var speed = double.Hypot(displacement[component], displacement[component + 1]);
                if (Math.Abs(delta) > .2 * speed || otherAlong.HasValue)
                    return SplineContactStepStatus.HeadingOut;
                var hold = new HeldCoordinate(i, delta > 0 ? range.Max : range.Min);
                if (along.HasValue)
                    otherAlong = hold;
                else
                    along = hold;
                displacement[i] = 0;
            }

            var fraction = 1d;
            HeldCoordinate? exit = null;
            for (var i = 0; i < displacement.Length; i++)
            {
                var at = Coordinate(from.Site, i);
                var delta = displacement[i];
                var range = Range(i);
                var bound = delta > 0 ? range.Max : range.Min;
                if (delta == 0 || range.Contains(at + delta))
                    continue;
                var limit = Math.Max((bound - at) / delta, 0);
                if (limit < fraction)
                {
                    fraction = limit;
                    exit = new(i, bound);
                }
            }
            var start = from.Point;
            var seed = Advance(from.Site, displacement, fraction);
            if (exit is { } boundary)
            {
                if (fraction * length < 1e-3 * Tolerance)
                    return SplineContactStepStatus.HeadingOut;
                seed = SetCoordinate(seed, boundary);
                if (!TryCorrect(seed, new(mode, sign, Hold: boundary, OtherHold: otherAlong ?? along), out var end))
                    return SplineContactStepStatus.Unresolved;
                var movement = end.Point.OffsetFrom(start);
                var size = movement.Length;
                if (size < 1e-3 * Tolerance)
                    return SplineContactStepStatus.HeadingOut;
                if (!(movement.Dot(tangent) > .7 * size && size < 2 * fraction * length + 10 * Tolerance))
                    return SplineContactStepStatus.Unresolved;
                next = end;
                return SplineContactStepStatus.ReachedBoundary;
            }

            var target = start.Along(tangent, length);
            if (!target.IsFinite || !TryCorrect(seed, new(mode, sign, new ContactPlane(target, tangent), along, otherAlong), out var candidate))
                return SplineContactStepStatus.Unresolved;
            var advance = candidate.Point.OffsetFrom(start);
            if (candidate.Point.OffsetFrom(target).Length > .3 * length || advance.Dot(tangent) < .9 * advance.Length)
                return SplineContactStepStatus.Unresolved;
            next = candidate;
            return SplineContactStepStatus.Advanced;
        }

        public SplineContactProbe Probe(ContactStation origin, SplineContactTraceMode mode, double sign)
        {
            if (!origin.First.IsRegular || !origin.Second.IsRegular)
                return default;
            const int count = 24;
            var normal = origin.First.Normal;
            var axis = Math.Abs(normal.X) < .6 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            if (!axis.Subtract(normal.Scale(normal.Dot(axis))).TryNormalizeDirection(out var e1))
                return default;
            var e2 = normal.Cross(e1);
            var radius = .002 * Size;
            if (!(radius > 0 && double.IsFinite(radius)))
                return default;
            var start = origin.Point;
            var cosHalf = Math.Cos(Math.PI / count);
            var cosCluster = Math.Cos(Math.PI / 6);
            Span<bool> along = stackalloc bool[count];
            along.Clear();
            Span<double> rates = stackalloc double[4];
            var directions = new List<Vector3d>();
            for (var i = 0; i < count; i++)
            {
                Cancellation.ThrowIfCancellationRequested();
                var (sin, cos) = Math.SinCos(Math.Tau * i / count);
                var d = e1.Scale(cos).Add(e2.Scale(sin));
                if (!TryDropDirection(origin, d, rates))
                    continue;
                var seed = Advance(origin.Site, rates, radius);
                var target = start.Along(d, radius);
                if (!target.IsFinite || !TryCorrect(seed, new(mode, sign, new ContactPlane(target, d)), out var trial) ||
                    trial.Point.OffsetFrom(target).Length > .35 * radius || mode == SplineContactTraceMode.Crossing && !Meets(trial.Site))
                    continue;
                var delta = trial.Point.OffsetFrom(start);
                var projected = delta.Subtract(normal.Scale(normal.Dot(delta)));
                along[i] = projected.Dot(d) > cosHalf * projected.Length;
                if (delta.TryNormalizeDirection(out var hit) && !directions.Any(known => known.Dot(hit) > cosCluster))
                    directions.Add(hit);
            }
            for (var i = 0; i < count; i++)
                if (along[i] && along[(i + 1) % count] && along[(i + 2) % count])
                    return new(true, default);
            return new(false, directions.ToArray());
        }

        private static bool TryDropDirection(ContactStation station, Vector3d direction, Span<double> rates) =>
            TryDrop(direction, station.First, rates[..2]) && TryDrop(direction, station.Second, rates[2..]);

        private static bool TryDrop(Vector3d direction, TangentContactJet jet, Span<double> rates)
        {
            var scale = Math.Max(jet.U.MaximumMagnitude, jet.V.MaximumMagnitude);
            if (!(scale > 0))
                return false;
            var u = jet.U.Divide(scale);
            var v = jet.V.Divide(scale);
            var normal = u.Cross(v);
            var determinant = normal.LengthSquared;
            if (!(determinant > 0))
                return false;
            // The dual tangent basis measures the two parameter velocities without a difference of Gram squares.
            rates[0] = direction.Dot(v.Cross(normal)) / determinant / scale;
            rates[1] = direction.Dot(normal.Cross(u)) / determinant / scale;
            return double.IsFinite(rates[0]) && double.IsFinite(rates[1]);
        }
    }
}
