// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curves_stay_within in curve/curve/p8.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Certifies a monotone pairing between two directed curve intervals within a distance tolerance.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstParameters">Its finite start and end parameters in traversal order.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondParameters">Its finite start and end parameters in traversal order.</param>
    /// <param name="tolerance">The finite nonnegative distance between paired points.</param>
    /// <param name="cancellationToken">Cancels subdivision and checking.</param>
    /// <returns>True when a pairing has been certified. False also covers unsupported geometry and inconclusive bounds.</returns>
    /// <remarks>The proof uses outward point distances and derivative bounds between subdivision stations.
    /// A bounded closest-point solve may select an intermediate parameter on the second curve.</remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool CanCertifyPairedPath(this ICurve3d first, (double Start, double End) firstParameters,
        ICurve3d second, (double Start, double End) secondParameters, double tolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        var firstRange = new ParameterInterval(firstParameters.Start, firstParameters.End);
        var secondRange = new ParameterInterval(secondParameters.Start, secondParameters.End);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)) || !IsValid(first, firstRange) || !IsValid(second, secondRange))
            return false;

        var boundsA = ReadPathBounds(first, firstRange);
        var boundsB = ReadPathBounds(second, secondRange);
        if (!double.IsFinite(boundsA.Speed) || !double.IsFinite(boundsB.Speed) ||
            !TryReadNode(firstParameters.Start, secondParameters.Start, out var start) ||
            !TryReadNode(firstParameters.End, secondParameters.End, out var end))
            return false;

        const int maximumSubdivisions = 4096;
        var subdivisions = 0;
        var pending = new Stack<(PairedPathNode Start, PairedPathNode End)>();
        pending.Push((start, end));
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (from, to) = piece;
            if (from.Distance.Low > tolerance || to.Distance.Low > tolerance)
                return false;

            var spanA = new ParameterInterval(from.FirstParameter, to.FirstParameter);
            var spanB = new ParameterInterval(from.SecondParameter, to.SecondParameter);
            var widthA = ((Interval)spanA.Max).TightSubtract(spanA.Min);
            var widthB = ((Interval)spanB.Max).TightSubtract(spanB.Min);
            // A point at any fraction is bounded by both endpoints and their Lipschitz radii.
            var firstOrder = ((Interval)from.Distance.High + to.Distance.High + (Interval)boundsA.Speed * widthA +
                (Interval)boundsB.Speed * widthB) * .5;
            if (firstOrder.High <= tolerance)
                continue;

            var accA = boundsA.Acceleration ?? ReadPathBounds(first, spanA).Acceleration;
            var accB = boundsB.Acceleration ?? ReadPathBounds(second, spanB).Acceleration;
            if (accA is { } a && accB is { } b)
            {
                // Linear interpolation of the vector gap has a remainder bounded by max |gap''| / 8.
                var remainder = ((Interval)a * widthA.Square() + (Interval)b * widthB.Square()) * .125;
                if (((Interval)Math.Max(from.Distance.High, to.Distance.High) + remainder).High <= tolerance)
                    continue;
            }

            var ta = spanA.Evaluate(.5);
            var tb = spanB.Evaluate(.5);
            if (++subdivisions > maximumSubdivisions ||
                (!(spanA.Min < ta && ta < spanA.Max) && !(spanB.Min < tb && tb < spanB.Max)))
                return false;
            if (spanB.Min < tb && tb < spanB.Max && CertifiedCurveSegments.TryGetPoint(first, ta, SplineKnotSide.Right, out var point))
                tb = SteerParameter(second, spanB, point, tb);
            if (!TryReadNode(ta, tb, out var middle))
                return false;
            pending.Push((middle, to));
            pending.Push((from, middle));
        }
        return true;

        bool TryReadNode(double ta, double tb, out PairedPathNode node)
        {
            node = default;
            if (!CertifiedCurveSegments.TryGetPoint(first, ta, SplineKnotSide.Right, out var pa) ||
                !CertifiedCurveSegments.TryGetPoint(second, tb, SplineKnotSide.Right, out var pb))
                return false;
            var distance = TightDifference(pa, pb).ScaledLength();
            node = new(ta, tb, distance);
            return distance.IsFinite;
        }

        static bool IsValid(ICurve3d curve, ParameterInterval range) =>
            curve.DomainStart <= range.Min && range.Min <= range.Max && range.Max <= curve.DomainEnd && double.IsFinite(range.Length);
    }

    private static double SteerParameter(ICurve3d curve, ParameterInterval range, RoundedVector3d position, double fallback)
    {
        var point = new Point3d(Midpoint(position.X), Midpoint(position.Y), Midpoint(position.Z));
        try
        {
            var solutions = curve.SolvePoint(point, new(SingleResult: true), range);
            if (solutions.Length != 0 && range.Min < solutions[0].Parameters.Min && solutions[0].Parameters.Min < range.Max)
                return solutions[0].Parameters.Min;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            // The station may still be certified on the affine parameter pairing.
        }
        return fallback;

        static double Midpoint(Interval interval) => double.Lerp(interval.Low, interval.High, .5);
    }

    private static (double Speed, double? Acceleration) ReadPathBounds(ICurve3d curve, ParameterInterval range)
    {
        switch (curve)
        {
            case BSplineCurve spline when spline.TryGetDerivativeBounds(range, out var speed, out var acceleration):
                return (speed, acceleration);
            case Line3d line:
                return (UpperNorm(new(line.Direction)), 0);
            case LineSegment3d segment:
                return (UpperNorm(TightDifference(new(segment.End), new(segment.Start))), 0);
            case HermiteCurve3d hermite:
                var first = new RoundedVector3d(hermite.StartDerivative);
                var last = new RoundedVector3d(hermite.EndDerivative);
                var chord = TightDifference(new(hermite.End), new(hermite.Start));
                var middle = TightDifference(chord * 3, first + last);
                return (Math.Max(UpperNorm(middle), Math.Max(UpperNorm(first), UpperNorm(last))),
                    2 * Math.Max(UpperNorm(TightDifference(middle, first)), UpperNorm(TightDifference(last, middle))));
            case Circle3d circle:
                return AngularBounds(circle.Frame, circle.Radius, circle.Radius, 1);
            case CircularArc3d arc:
                return AngularBounds(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, 1);
            case Ellipse3d ellipse:
                return AngularBounds(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, 1);
            case EllipticalArc3d arc:
                return AngularBounds(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius, Math.Abs(arc.SweepRadians));
            case Parabola3d parabola:
                var scale = (Interval)2 * parabola.FocalDistance;
                var size = Math.Max(Math.Abs(range.Min), Math.Abs(range.Max));
                var x = (Interval)UpperNorm(new(parabola.Frame.XAxis)) * scale;
                var y = (Interval)UpperNorm(new(parabola.Frame.YAxis)) * scale;
                return ((x * size + y).High, x.High);
            case Hyperbola3d hyperbola when CertifiedCurveSegments.TrySinhCosh(Math.Max(Math.Abs(range.Min), Math.Abs(range.Max)), out var trig):
                var wide = (Interval)UpperNorm(new(hyperbola.Frame.XAxis)) * hyperbola.SemiAxis;
                var high = (Interval)UpperNorm(new(hyperbola.Frame.YAxis)) * hyperbola.SemiImaginaryAxis;
                return ((wide * trig.Sin.Magnitude + high * trig.Cos.Magnitude).High,
                    (wide * trig.Cos.Magnitude + high * trig.Sin.Magnitude).High);
            default:
                return (double.PositiveInfinity, null);
        }
    }

    private static (double Speed, double Acceleration) AngularBounds(Frame3d frame, double a, double b, double rate)
    {
        var extent = (Interval)UpperNorm(new(frame.XAxis)) * a + (Interval)UpperNorm(new(frame.YAxis)) * b;
        var speed = extent * rate;
        return (speed.High, (speed * rate).High);
    }

    private static RoundedVector3d TightDifference(RoundedVector3d a, RoundedVector3d b) =>
        new(a.X.TightSubtract(b.X), a.Y.TightSubtract(b.Y), a.Z.TightSubtract(b.Z));

    private static double UpperNorm(RoundedVector3d value) => value.ScaledLength().High;

    private readonly record struct PairedPathNode(double FirstParameter, double SecondParameter, Interval Distance);
}
