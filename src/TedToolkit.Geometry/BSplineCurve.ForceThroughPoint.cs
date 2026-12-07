// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::ForceThroughPoint and N_CrvFitToPt in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Moves the control points supported at a parameter so the curve passes through a target.</summary>
    /// <param name="point">The finite target point.</param>
    /// <param name="parameter">An optional fixed parameter. Values outside the active domain use the nearer endpoint.</param>
    /// <param name="initialParameter">An optional finite seed for a local point drop when no fixed parameter is supplied.</param>
    /// <param name="tolerance">The finite nonnegative distance below which the original curve is returned.</param>
    /// <param name="side">The evaluation side for a fixed interior knot. A point drop selects its own side.</param>
    /// <returns>The result curve, its change flag, and the parameter and side used for the interpolation.</returns>
    /// <remarks>
    /// A point drop uses a global search when there is no seed or the local search fails.
    /// The spline degree, knot vector, and weights stay fixed. The update minimizes the sum
    /// of squared Cartesian control displacements at the chosen parameter and side.
    /// </remarks>
    /// <exception cref="ArgumentException">The target has a nonfinite component.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, parameter, seed, or side is invalid.</exception>
    /// <exception cref="ArithmeticException">A point drop or an interpolating control net cannot be represented at the available precision.</exception>
    public (BSplineCurve Curve, bool WasModified, double Parameter, SplineKnotSide Side) ForceThroughPoint(Point3d point,
        double? parameter = null, double? initialParameter = null, double tolerance = 1e-12,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The target point must be finite.", nameof(point));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));

        double u;
        Point3d position;
        if (parameter is { } requested)
        {
            if (!double.IsFinite(requested))
                throw new ArgumentOutOfRangeException(nameof(parameter));
            u = Math.Clamp(requested, DomainStart, DomainEnd);
            position = Evaluate(u, side);
        }
        else
        {
            if (initialParameter is { } seed && !double.IsFinite(seed))
                throw new ArgumentOutOfRangeException(nameof(initialParameter));
            var solution = this.DropPoint(point, new(InitialParameter: initialParameter)).Solution ??
                throw new ArithmeticException("A curve point to move could not be determined.");
            (u, position, side) = (solution.Parameters.Min, solution.Point, solution.Side);
        }
        if (u == DomainStart)
            side = SplineKnotSide.Right;
        else if (u == DomainEnd)
            side = SplineKnotSide.Left;
        if (position == point || point.OffsetFrom(position).Length < tolerance)
            return (this, false, u, side);

        var stride = Degree + 1;
        Span<double> basis = stride <= 64 ? stackalloc double[stride] : new double[stride];
        var first = SplineBasis.Evaluate(_knots, u, basis, [], side);
        if (_weights.Length > 0)
            Rationalize(basis, [], _weights.AsSpan(first, stride));
        var squared = 0d;
        foreach (var coefficient in basis)
            squared += coefficient * coefficient;

        var points = (Point3d[])_controlPoints.Clone();
        var changed = false;
        var magnitude = point.MaximumMagnitude;
        for (var i = 0; i < basis.Length; i++)
        {
            if (basis[i] == 0)
                continue;
            var index = first + i;
            var control = _controlPoints[index];
            var factor = basis[i] / squared;
            var moved = basis[i] == 1 && squared == 1
                ? point
                : new Point3d(MoveCoordinate(control.X, position.X, point.X, factor),
                    MoveCoordinate(control.Y, position.Y, point.Y, factor),
                    MoveCoordinate(control.Z, position.Z, point.Z, factor));
            if (!moved.IsFinite)
                throw new ArithmeticException("The point edit would produce a nonfinite control point.");
            points[index] = moved;
            changed |= control != moved;
            magnitude = Math.Max(magnitude, Math.Max(control.MaximumMagnitude, moved.MaximumMagnitude));
        }
        var curve = changed ? FromControlNet(Degree, points, _knots, _weights) : this;
        var residual = point.OffsetFrom(curve.Evaluate(u, side)).Length;
        if (!(residual <= 64 * PointQueryRoundoff * magnitude))
            throw new ArithmeticException("The edited curve could not interpolate the target at the available precision.");
        return (curve, changed, u, side);
    }

    private static double MoveCoordinate(double control, double position, double target, double factor)
    {
        var delta = target - position;
        if (double.IsFinite(delta))
            return Math.FusedMultiplyAdd(factor, delta, control);

        // Scale before differencing opposite-sign coordinates whose difference itself overflows.
        var power = Math.ILogB(Math.Max(Math.Abs(control), Math.Max(Math.Abs(position), Math.Abs(target))));
        var scaledDelta = Math.ScaleB(target, -power) - Math.ScaleB(position, -power);
        return Math.ScaleB(Math.FusedMultiplyAdd(factor, scaledDelta, Math.ScaleB(control, -power)), power);
    }
}
