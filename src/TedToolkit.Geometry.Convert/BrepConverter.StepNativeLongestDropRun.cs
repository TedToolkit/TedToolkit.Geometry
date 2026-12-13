// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports topology/edgeuse/p3.rs::longest_drop_run for STEP traces on the original edge interval.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static bool TrySelectFullStepDropRun(BSplineSurface surface, SurfaceCurveDrop[] drops, double zone,
        ParameterInterval interval, [NotNullWhen(true)] out BSplineCurve? curve)
    {
        curve = null;
        if (drops.Length == 0)
            return false;

        var pieces = Array.ConvertAll(drops, drop => drop.Trace.ParameterCurve);
        var selected = pieces.Length == 1 ? pieces[0] : SelectStepLongestDropRun(surface, pieces, zone);
        if (selected.DomainStart != interval.Min || selected.DomainEnd != interval.Max)
            return false;
        curve = selected;
        return true;
    }

    private static BSplineCurve SelectStepLongestDropRun(BSplineSurface surface, IReadOnlyList<BSplineCurve> pieces,
        double zone)
    {
        // p7.rs::approx_derivative_lengths on the natural domain, in the same sample order.
        var domain = surface.ActiveSurfaceBounds;
        ReadOnlySpan<double> fractions = [.15, .35, .65, .85];
        var sumU = 0.0;
        var sumV = 0.0;
        foreach (var u in fractions)
            foreach (var v in fractions)
            {
                var (_, du, dv) = surface.EvaluateWithDerivatives(domain.U.Evaluate(u), domain.V.Evaluate(v),
                    SplineKnotSide.Right, SplineKnotSide.Right);
                sumU += StepDropLength(du);
                sumV += StepDropLength(dv);
            }
        var uTolerance = zone / (sumU / 16.0 + 1.0);
        var vTolerance = zone / (sumV / 16.0 + 1.0);

        // Stable time order, including -0.0 preceding +0.0 as in Rust's finite total_cmp.
        var ordered = pieces.OrderBy(curve => curve.DomainStart)
            .ThenBy(curve => BitConverter.DoubleToInt64Bits(curve.DomainStart)).ToArray();
        var ends = new (Point3d Start, Point3d End)[ordered.Length];
        for (var i = 0; i < ordered.Length; i++)
        {
            var piece = ordered[i];
            ends[i] = (piece.Evaluate(piece.DomainStart, SplineKnotSide.Right), piece.Evaluate(piece.DomainEnd, SplineKnotSide.Left));
        }

        BSplineCurve? longest = null;
        var longestDuration = -1.0;
        for (var first = 0; first < ordered.Length;)
        {
            var last = first;
            while (last + 1 < ordered.Length)
            {
                var from = ends[last].End;
                var to = ends[last + 1].Start;
                if (!SameStepDropParameter(ordered[last].DomainEnd, ordered[last + 1].DomainStart) ||
                    Math.Abs(from.X - to.X) > uTolerance || Math.Abs(from.Y - to.Y) > vTolerance ||
                    !StepDropEndsMeetForJoin(from, to))
                    break;
                last++;
            }

            var joined = first == last ? ordered[first] : JoinStepDropRun(ordered.AsSpan(first, last - first + 1));
            var duration = joined.DomainEnd - joined.DomainStart;
            if (duration > longestDuration)
            {
                longest = joined;
                longestDuration = duration;
            }
            first = last + 1;
        }
        return longest ?? throw new InvalidOperationException("The clipped surface drop has no usable UV run.");
    }

    // nurbs/b_spline_curve/p2.rs::join, for clamped, planar polynomial or positive-weight drop splines.
    // The general managed Join uses compensated clock translation and a different weight rescaling rule.
    private static BSplineCurve JoinStepDropRun(ReadOnlySpan<BSplineCurve> source)
    {
        var degree = 0;
        var rational = false;
        foreach (var piece in source)
        {
            if (!piece.IsClamped)
                throw new ArgumentException("A clipped UV run requires clamped spline pieces.", nameof(source));
            degree = Math.Max(degree, piece.Degree);
            rational |= !piece.Weights.IsEmpty;
        }

        var first = ElevateStepDropPiece(source[0], degree);
        var points = new List<Point3d>(first.ControlPoints.Length);
        var knots = new List<double>(first.Knots.Length);
        var weights = new List<double>();
        points.AddRange(first.ControlPoints);
        knots.AddRange(first.Knots);
        if (rational)
        {
            for (var i = 0; i < first.ControlPoints.Length; i++)
                weights.Add(first.Weights.IsEmpty ? 1.0 : first.Weights[i]);
        }

        foreach (var segment in source[1..])
        {
            var piece = ElevateStepDropPiece(segment, degree);
            if (!StepDropEndsMeetForJoin(points[^1], piece.ControlPoints[0]))
                throw new ArithmeticException("The clipped UV pieces are too far apart to join.");

            var shift = knots[^1] - piece.Knots[0];
            knots.RemoveAt(knots.Count - 1);
            foreach (var knot in piece.Knots[(degree + 1)..])
                knots.Add(knot + shift);
            points.AddRange(piece.ControlPoints[1..]);
            if (rational)
            {
                var lastWeight = weights[^1];
                var startWeight = piece.Weights.IsEmpty ? 1.0 : piece.Weights[0];
                var rescale = Math.Abs(lastWeight - startWeight) > 1e-12;
                if (rescale && (lastWeight < 1e-12 || startWeight < 1e-12))
                    throw new ArithmeticException("A clipped UV piece has a zero join weight.");
                var factor = rescale ? lastWeight / startWeight : 1.0;
                for (var i = 1; i < piece.ControlPoints.Length; i++)
                {
                    var weight = piece.Weights.IsEmpty ? 1.0 : piece.Weights[i];
                    weights.Add(weight * factor);
                }
            }
        }
        return BSplineCurve.FromControlNet(degree, points.ToArray(), knots.ToArray(), weights.ToArray());
    }

    private static BSplineCurve ElevateStepDropPiece(BSplineCurve piece, int degree)
    {
        if (degree != 3 || piece.Degree != 1 || piece.ControlPoints.Length != 2 || !piece.Weights.IsEmpty)
            return piece.ElevateDegree(degree);

        // N_BezGetDegreeElevationMatrix and N_VectorBlendCPt use the two coefficient
        // products for each coordinate, including coordinates shared by both controls.
        const double oneThird = 1.0 / 3.0;
        const double twoThirds = oneThird * 2.0;
        var a = piece.ControlPoints[0];
        var b = piece.ControlPoints[1];
        var lo = piece.DomainStart;
        var hi = piece.DomainEnd;
        return BSplineCurve.FromControlNet(degree,
            [a, Combine(twoThirds, oneThird), Combine(oneThird, twoThirds), b],
            [lo, lo, lo, lo, hi, hi, hi, hi]);

        Point3d Combine(double left, double right) => new(
            left * a.X + right * b.X, left * a.Y + right * b.Y, left * a.Z + right * b.Z);
    }

    private static bool SameStepDropParameter(double first, double second) =>
        Math.Abs(first - second) <= Math.Max(1e-12 * (1.0 + Math.Abs(first)), 1e-12 * (1.0 + Math.Abs(second)));

    private static bool StepDropEndsMeetForJoin(Point3d last, Point3d first) =>
        StepDropDistance(last, first) <= 1e-6 * 1000.0 * (1.0 + last.MaximumMagnitude);

    private static double StepDropDistance(Point3d a, Point3d b) => StepDropLength(a.OffsetFrom(b));

    private static double StepDropLength(Vector3d direction) =>
        Math.Sqrt(direction.X * direction.X + direction.Y * direction.Y + direction.Z * direction.Z);
}
