// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the turning-point search in SolidCore's curve/curve/turning.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Computes axis-aligned bounds over finite intervals of spatial curves.</summary>
public static partial class CurveBounds
{
    private const int MaximumNodes = 1 << 20;
    private const int MaximumDepth = 200;

    /// <summary>Encloses a curve within the requested distance of each of its six coordinate extremes.</summary>
    /// <param name="curve">A curve that admits a finite homogeneous Bézier representation on the interval.</param>
    /// <param name="interval">A finite closed interval inside the active curve domain.</param>
    /// <param name="tolerance">The positive finite error allowed at each box face, in model units.</param>
    /// <param name="bounds">The enclosing box on success, or empty when the requested bounds cannot be proved.</param>
    /// <param name="cancellationToken">The token polled during the subdivision search.</param>
    /// <returns>True when all six sides enclose the curve and are within the requested error of its extrema.</returns>
    /// <remarks>Both one-sided limits at interior knots contribute to the box. A zero-length interval uses
    /// the curve's point at that parameter. A tolerance below the arithmetic resolution can return false.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public static bool TryGetTightBounds(this ICurve3d curve, ParameterInterval interval, double tolerance,
        out Bounds3d bounds, CancellationToken cancellationToken = default) =>
        TryGetTightBounds(curve, interval, tolerance, out bounds, continueEndSpans: false, cancellationToken);

    /// <summary>Encloses a curve and, when requested, its first and last span continuations.</summary>
    /// <param name="curve">The source curve. A spline or Hermite curve supports end-span continuation.</param>
    /// <param name="interval">The finite closed interval to enclose.</param>
    /// <param name="tolerance">The positive finite error allowed at each box face, in model units.</param>
    /// <param name="bounds">The enclosing box on success, or empty when the enclosure cannot be proved.</param>
    /// <param name="continueEndSpans">Whether to extend the first or last polynomial or rational span beyond the active knots.</param>
    /// <param name="cancellationToken">The token polled during the subdivision search.</param>
    /// <returns>True when the box encloses the requested interval within the tolerance.</returns>
    /// <remarks>A rational continuation requires positive weights from the active endpoint to the requested parameter.
    /// A continuation through a pole or one without a finite proof returns false.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid, or the interval is outside
    /// the active domain with continuation disabled.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public static bool TryGetTightBounds(this ICurve3d curve, ParameterInterval interval, double tolerance,
        out Bounds3d bounds, bool continueEndSpans, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(tolerance);
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var outside = interval.Min < curve.DomainStart || interval.Max > curve.DomainEnd;
        if (!double.IsFinite(interval.Min) || !double.IsFinite(interval.Max) ||
            interval.Min > interval.Max || outside && !continueEndSpans)
            throw new ArgumentOutOfRangeException(nameof(interval));

        bounds = default;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var read = outside
                ? CertifiedCurveSegments.TryReadContinuedProfile(curve, interval, cancellationToken, out var nets)
                : curve is SurfaceIsoCurve3d iso
                    ? CertifiedCurveSegments.TryReadIsocurve(iso, interval, out nets)
                    : CertifiedCurveSegments.TryReadProfile(curve, interval, out nets);
            if (!read ||
                !TryBoundAxis(nets, 0, tolerance, cancellationToken, out var x) ||
                !TryBoundAxis(nets, 1, tolerance, cancellationToken, out var y) ||
                !TryBoundAxis(nets, 2, tolerance, cancellationToken, out var z))
                return false;
            bounds = new(x, y, z);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryBoundAxis(List<RoundedSplineControl[]> nets, int axis, double tolerance,
        CancellationToken cancellationToken, out ParameterInterval bounds)
    {
        bounds = default;
        var minimumWitness = double.PositiveInfinity;
        var maximumWitness = double.NegativeInfinity;
        var enclosure = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        foreach (var net in nets)
            if (!Observe(net[0]) || !Observe(net[^1]))
                return false;

        var pending = new Stack<(RoundedSplineControl[] Net, int Depth)>();
        for (var i = nets.Count - 1; i >= 0; i--)
            pending.Push((nets[i], 0));
        var count = 0;
        while (pending.TryPop(out var node))
        {
            if ((count++ & 1023) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            if (count > MaximumNodes)
                return false;

            var first = Project(node.Net[0]);
            var last = Project(node.Net[^1]);
            var ends = first.Hull(last);
            var hull = ends;
            foreach (var control in node.Net.AsSpan(1, Math.Max(0, node.Net.Length - 2)))
            {
                var projected = Project(control);
                if (!projected.IsFinite)
                    return false;
                hull = hull.Hull(projected);
            }
            if (WithinTolerance(hull))
            {
                enclosure = enclosure.Hull(hull);
                continue;
            }

            // A definite sign of the rational derivative puts the extremes at the two span ends.
            if (HasMonotoneCoordinate(node.Net, axis))
            {
                enclosure = enclosure.Hull(ends);
                continue;
            }
            if (node.Depth == MaximumDepth)
                return false;
            var (left, right) = BSplineSurface.BisectControlGrid(node.Net, node.Net.Length - 1, 0, alongU: true);
            if (!Observe(left[^1]))
                return false;
            pending.Push((right, node.Depth + 1));
            pending.Push((left, node.Depth + 1));
        }

        if (!WithinTolerance(enclosure))
            return false;
        bounds = new(enclosure.Low, enclosure.High);
        return true;

        bool Observe(RoundedSplineControl control)
        {
            var coordinate = Project(control);
            if (!coordinate.IsFinite)
                return false;
            minimumWitness = Math.Min(minimumWitness, coordinate.High);
            maximumWitness = Math.Max(maximumWitness, coordinate.Low);
            return true;
        }

        Interval Project(RoundedSplineControl control) => Coordinate(control, axis).TightDivide(control.Weight);
        bool WithinTolerance(Interval hull) =>
            ((Interval)minimumWitness).TightSubtract(hull.Low).High <= tolerance &&
            ((Interval)hull.High).TightSubtract(maximumWitness).High <= tolerance;
    }

    private static bool HasMonotoneCoordinate(RoundedSplineControl[] controls, int axis)
    {
        if (controls.Length <= 2)
            return true;
        var numerator = new Interval[controls.Length];
        var weights = new Interval[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            numerator[i] = Coordinate(controls[i], axis);
            weights[i] = controls[i].Weight;
        }
        var coordinateScale = numerator.Max(value => value.Magnitude);
        var weightScale = weights.Max(value => value.High);
        if (coordinateScale == 0)
            return true;
        if (!double.IsFinite(coordinateScale) || !double.IsFinite(weightScale))
            return false;
        for (var i = 0; i < numerator.Length; i++)
        {
            numerator[i] = numerator[i].TightDivide(coordinateScale);
            weights[i] = weights[i].TightDivide(weightScale);
        }

        var nc = new Interval[controls.Length - 1];
        var nw = new Interval[controls.Length - 1];
        for (var i = 0; i < nc.Length; i++)
        {
            // The shared degree factor does not affect the derivative's sign.
            nc[i] = numerator[i + 1].TightSubtract(numerator[i]);
            nw[i] = weights[i + 1].TightSubtract(weights[i]);
        }
        var direct = RoundedBernstein.Product(nc, weights);
        var quotient = RoundedBernstein.Product(nw, numerator);
        var nonNegative = true;
        var nonPositive = true;
        for (var i = 0; i < direct.Length; i++)
        {
            var value = direct[i].TightSubtract(quotient[i]);
            nonNegative &= value.Low >= 0;
            nonPositive &= value.High <= 0;
        }
        return nonNegative || nonPositive;
    }

    private static Interval Coordinate(RoundedSplineControl control, int axis) =>
        axis switch { 0 => control.X, 1 => control.Y, _ => control.Z };
}
