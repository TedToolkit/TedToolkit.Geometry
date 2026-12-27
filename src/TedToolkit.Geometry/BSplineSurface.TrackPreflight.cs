// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Track::new, Piece::new and fit_failed in solidcore-kernel/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static void CheckBoundaryTracks(ReadOnlySpan<BoundaryNetworkCurve> u, ReadOnlySpan<BoundaryNetworkCurve> v,
        double crossingTolerance, CancellationToken cancellationToken)
    {
        // Preserve the public argument checks. The network constructs each track
        // in caller order before swapping direction families or reversing a section.
        if (u.Length > MaximumBoundaryNetworkCurves || v.Length > MaximumBoundaryNetworkCurves ||
            Math.Max(u.Length, v.Length) < 2 || !Eligible(u) || !Eligible(v))
            return;
        CheckFamily(u, alongU: true);
        CheckFamily(v, alongU: false);

        bool Eligible(ReadOnlySpan<BoundaryNetworkCurve> family)
        {
            foreach (var source in family)
            {
                if (source is null)
                    return false;
                var curve = source.Spline;
                if (!curve.Weights.IsEmpty && curve.Weights.IndexOfAnyExcept(curve.Weights[0]) >= 0)
                    return false;
                if (!source.IsCollapsedPoint && curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left)
                        .OffsetFrom(curve.Evaluate(curve.DomainStart)).Length <= crossingTolerance)
                    return false;
            }
            return true;
        }

        void CheckFamily(ReadOnlySpan<BoundaryNetworkCurve> family, bool alongU)
        {
            for (var index = 0; index < family.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var source = family[index];
                if (source.IsCollapsedPoint)
                    continue;
                try
                {
                    CheckBoundaryTrack(source.Spline, source.JointParameters, cancellationToken);
                }
                catch (SplineSolveException failure)
                {
                    throw new GordonNetworkException(GordonNetworkFailure.FitFailed, alongU ? index : null, alongU ? null : index,
                        fit: failure);
                }
            }
        }
    }

    // JointParameters is the increasing list of span starts divided by the
    // chain length. Multiplicity joints and authored joins keep their own sites.
    private static void CheckBoundaryTrack(BSplineCurve curve, ReadOnlySpan<double> joints, CancellationToken cancellationToken)
    {
        const int cells = 256;
        Span<double> times = stackalloc double[cells + 1 + joints.Length];
        Span<int> ends = stackalloc int[joints.Length + 1];
        var count = 0;
        var pieces = 0;
        var joint = 0;
        for (var k = 0; k <= cells; k++)
        {
            var parameter = k / (double)cells;
            while (joint < joints.Length && joints[joint] <= parameter)
            {
                var at = joints[joint++];
                if (at > 0 && at < 1 && (count == 0 || times[count - 1] < at))
                {
                    ends[pieces++] = count;
                    times[count++] = at;
                }
            }
            // Omit an even sample near either neighbouring joint, including
            // equality. The two endpoints have a separate, tighter threshold.
            var near = k == 0 || k == cells ? 1e-9 : .5 / cells;
            if (joint > 0 && parameter - joints[joint - 1] <= near ||
                joint < joints.Length && joints[joint] - parameter <= near)
                continue;
            times[count++] = parameter;
        }
        if (count < 2)
            return;
        if (pieces == 0 || ends[pieces - 1] != count - 1)
            ends[pieces++] = count - 1;

        Span<double> stations = stackalloc double[count];
        var previous = curve.Evaluate(times[0]);
        stations[0] = 0;
        var length = 0d;
        for (var k = 1; k < count; k++)
        {
            if ((k & 31) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var point = curve.Evaluate(times[k]);
            length += BoundaryTrackLength(point.OffsetFrom(previous));
            stations[k] = length;
            previous = point;
        }
        if (!(length > 1e-9 && double.IsFinite(length)))
            return;
        // The whole track sets the scale of both the knots and the speed
        // threshold. Renormalizing each piece changes the LU refusal.
        for (var k = 0; k < count; k++)
            stations[k] /= length;

        var from = 0;
        foreach (var end in ends[..pieces])
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (end > from)
                CheckBoundaryClockPiece(curve, times[from..(end + 1)], stations[from..(end + 1)], length, cancellationToken);
            from = end;
        }
    }

    // Solve the inverse chord clock independently of the loft or Gordon
    // system. The fitted coefficients are local to the native track; our
    // subsequent fit keeps its original certified section parameterization.
    private static void CheckBoundaryClockPiece(BSplineCurve curve, ReadOnlySpan<double> times, ReadOnlySpan<double> stations,
        double length, CancellationToken cancellationToken)
    {
        Span<SplineInterpolationCondition> conditions = stackalloc SplineInterpolationCondition[times.Length + 2];
        Span<double> data = stackalloc double[times.Length + 2];
        var kept = 0;
        for (var i = 0; i < stations.Length; i++)
        {
            var station = stations[i];
            if (kept != 0 && station <= conditions[kept - 1].Parameter)
                continue;
            conditions[kept] = new(station);
            data[kept++] = times[i];
        }

        if (kept < 2)
            return;

        var start = conditions[0].Parameter;
        var end = conditions[kept - 1].Parameter;
        var startSlope = Slope(times[0], (times[1] - times[0]) / 64);
        var endSlope = Slope(times[^1], -(times[^1] - times[^2]) / 64);
        if (startSlope is { } left)
        {
            conditions[kept] = new(start, 1);
            data[kept++] = left;
        }
        if (endSlope is { } right)
        {
            conditions[kept] = new(end, 1);
            data[kept++] = right;
        }

        cancellationToken.ThrowIfCancellationRequested();
        SplineInterpolant inverse;
        try
        {
            // Interpolant::lowest averages the sorted condition sites for its
            // knots but retains the sample and then slope order in the LU.
            inverse = SplineInterpolant.Lowest(conditions[..kept], start, end);
        }
        catch (ArgumentException error)
        {
            throw new SplineSolveException(GordonFitFailure.Knots, error.Message);
        }
        catch (ArithmeticException error)
        {
            throw new SplineSolveException(GordonFitFailure.Singular, error.Message);
        }
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            _ = inverse.Fit(data[..kept]);
        }
        catch (ArithmeticException error)
        {
            throw new SplineSolveException(GordonFitFailure.Numerical, error.Message);
        }

        double? Slope(double at, double step)
        {
            var endpoint = curve.Evaluate(at);
            var b = curve.Evaluate(at + step).OffsetFrom(endpoint);
            var c = curve.Evaluate(at + 2 * step).OffsetFrom(endpoint);
            var speed = BoundaryTrackLength(b.Scale(4).Subtract(c)) / (2 * Math.Abs(step));
            return double.IsFinite(speed) && speed > 1e-9 * length ? length / speed : null;
        }
    }

    // Match the squared components in Vec3::distance and ::length.
    private static double BoundaryTrackLength(Vector3d v) => Math.Sqrt(v.X * v.X + v.Y * v.Y + v.Z * v.Z);
}
