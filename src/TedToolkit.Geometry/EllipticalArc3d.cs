// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::CreateEllipseSegment and N_CreateEllipticalArcAngTypeTol, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A directed portion of an ellipse parameterized by the fraction of its angular sweep.</summary>
public readonly partial record struct EllipticalArc3d : ICurve3d
{
    private readonly Vector2d _startDirection;
    private readonly Vector2d _endDirection;

    /// <summary>Creates an arc using ellipse parameter angles in radians.</summary>
    /// <param name="ellipse">The supporting ellipse with positive semiaxis lengths.</param>
    /// <param name="startAngleRadians">The start angle in the ellipse's scaled frame.</param>
    /// <param name="sweepRadians">The signed change in angle, from minus one turn to plus one turn.</param>
    /// <exception cref="ArgumentException">The ellipse is the default value.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angles are nonfinite or the sweep exceeds one turn.</exception>
    public EllipticalArc3d(Ellipse3d ellipse, double startAngleRadians, double sweepRadians)
    {
        Validate(ellipse, startAngleRadians, sweepRadians);
        Ellipse = ellipse;
        StartAngleRadians = ReduceAngle(startAngleRadians);
        SweepRadians = sweepRadians;
        _startDirection = DirectionAtAngle(StartAngleRadians);
        _endDirection = Math.Abs(sweepRadians) == Math.Tau ? _startDirection : DirectionAtAngle(StartAngleRadians + sweepRadians);
    }

    private EllipticalArc3d(Ellipse3d ellipse, Vector2d start, Vector2d end, double sweepRadians)
    {
        Ellipse = ellipse;
        StartAngleRadians = Math.Atan2(start.Y, start.X);
        SweepRadians = sweepRadians;
        _startDirection = start;
        _endDirection = end;
    }

    /// <summary>The supporting ellipse.</summary>
    public Ellipse3d Ellipse { get; }

    /// <summary>The start angle in the scaled frame, reduced to [-π, π].</summary>
    public double StartAngleRadians { get; }

    /// <summary>The signed change in ellipse parameter angle, in radians.</summary>
    public double SweepRadians { get; }

    internal (Vector2d Start, Vector2d End) EndpointDirections => (_startDirection, _endDirection);

    /// <summary>Creates an arc from rays measured in the unscaled XY plane of the ellipse.</summary>
    /// <param name="ellipse">The supporting ellipse with positive semiaxis lengths.</param>
    /// <param name="startAngleRadians">The angle from the X axis to the start ray, in radians.</param>
    /// <param name="sweepRadians">The signed change in ray angle, from minus one turn to plus one turn.</param>
    /// <returns>An arc with ellipse parameter angles and the requested traversal direction.</returns>
    /// <exception cref="ArgumentException">The ellipse is the default value.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angles are nonfinite or the sweep exceeds one turn.</exception>
    public static EllipticalArc3d FromPolarAngles(Ellipse3d ellipse, double startAngleRadians, double sweepRadians)
    {
        Validate(ellipse, startAngleRadians, sweepRadians);
        var startRay = ReduceAngle(startAngleRadians);
        var start = MapRay(ellipse, startRay);
        var magnitude = Math.Abs(sweepRadians);
        if (magnitude == 0 || magnitude == Math.Tau)
            return new(ellipse, start, start, sweepRadians);
        if (magnitude == Math.PI)
            return new(ellipse, start, new(-start.X, -start.Y), sweepRadians);

        var end = MapRay(ellipse, ReduceAngle(startRay + sweepRadians));
        var sign = Math.CopySign(1, sweepRadians);
        var determinant = start.X * end.Y - start.Y * end.X;
        var dot = start.X * end.X + start.Y * end.Y;
        var span = sign * Math.Atan2(determinant, dot);
        if (span < 0)
            span += Math.Tau;
        if (span == 0 && magnitude > Math.PI)
            span = Math.Tau;
        return new(ellipse, start, span == Math.Tau ? start : end, sign * span);
    }

    /// <summary>Evaluates a point at a fraction of the ellipse parameter angle sweep.</summary>
    /// <param name="fraction">The fraction in [0, 1], with zero at the start.</param>
    public Point3d Evaluate(double fraction) => MapControl(DirectionAt(fraction));

    /// <summary>Evaluates the point and its first three derivatives with respect to the fraction of the sweep.</summary>
    /// <param name="fraction">The fraction in [0, 1], with zero at the start.</param>
    public CurveDerivatives3d EvaluateJet(double fraction)
    {
        if (SweepRadians == 0)
            return new(Evaluate(fraction), default, default, default(Vector3d));

        var direction = DirectionAt(fraction);
        var jet = PlanarConic.EvaluateAngularJet(Ellipse.Frame, Ellipse.XRadius, Ellipse.YRadius,
            direction.Y, direction.X);
        var secondScale = SweepRadians * SweepRadians;
        return new(jet.Position, jet.FirstDerivative.Scale(SweepRadians), jet.SecondDerivative.Scale(secondScale),
            jet.FirstDerivative.Scale(-secondScale * SweepRadians));
    }

    double ICurve3d.DomainStart => 0;

    double ICurve3d.DomainEnd => 1;

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => EvaluateJet(parameter);

    /// <summary>Converts this arc to a clamped rational spline preserving its traversal direction.</summary>
    /// <param name="degree">The degree and parameterization of the circular basis before affine scaling.</param>
    /// <param name="fullTurnToleranceRadians">A nonnegative remaining angular gap below which a nonzero sweep is extended to one turn.</param>
    /// <returns>The spline on [0, 1], or on the retained full-turn parameter interval for a partial quintic.</returns>
    /// <exception cref="InvalidOperationException">The arc is the default value.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree is unsupported or the tolerance falls outside [0, 2π].</exception>
    /// <exception cref="ArithmeticException">The control net or spline parameter interval exceeds double precision.</exception>
    public BSplineCurve ToBSplineCurve(CircularSplineDegree degree = CircularSplineDegree.Quadratic,
        double fullTurnToleranceRadians = 0)
    {
        if (!(Ellipse.XRadius > 0 && Ellipse.YRadius > 0))
            throw new InvalidOperationException("An ellipse with positive semiaxis lengths is required.");
        if (!(fullTurnToleranceRadians >= 0 && fullTurnToleranceRadians <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(fullTurnToleranceRadians));

        var sweep = Math.Abs(SweepRadians);
        if (sweep > 0 && sweep > Math.Tau - fullTurnToleranceRadians)
            sweep = Math.Tau;

        var unitArc = new CircularArc3d(new Circle3d(default, 1), 0, sweep).ToBSplineCurve(degree);
        var direction = Math.CopySign(1, SweepRadians);
        var unitControls = unitArc.ControlPoints;
        Span<Point3d> controls = stackalloc Point3d[unitControls.Length];
        controls[0] = MapControl(_startDirection);
        controls[^1] = sweep == Math.Tau ? controls[0] : Evaluate(1);
        for (var i = 1; i < controls.Length - 1; i++)
        {
            controls[i] = MapControl(Rotate(new(unitControls[i].X, unitControls[i].Y * direction)));
        }
        foreach (var point in controls)
        {
            if (!point.IsFinite)
                throw new ArithmeticException("The elliptical spline controls must be finite.");
        }
        return new(unitArc.Degree, controls, unitArc.Knots, unitArc.Weights);
    }

    private Vector2d DirectionAt(double fraction) => fraction switch
    {
        0 => _startDirection,
        1 => _endDirection,
        _ => Rotate(DirectionAtAngle(fraction * SweepRadians)),
    };

    private Vector2d Rotate(Vector2d direction) => new(
        _startDirection.X * direction.X - _startDirection.Y * direction.Y,
        _startDirection.Y * direction.X + _startDirection.X * direction.Y);

    // Apply both semiaxes before translation so a small radius cannot erase the other one.
    private Point3d MapControl(Vector2d direction) =>
        Ellipse.Frame.EvaluatePlane(new(direction.X * Ellipse.XRadius, direction.Y * Ellipse.YRadius));

    private static Vector2d DirectionAtAngle(double angle)
    {
        var (sin, cos) = PlanarConic.SinCos(angle);
        return new(cos, sin);
    }

    private static void Validate(Ellipse3d ellipse, double startAngleRadians, double sweepRadians)
    {
        if (!(ellipse.XRadius > 0 && ellipse.YRadius > 0))
            throw new ArgumentException("An ellipse with positive semiaxis lengths is required.", nameof(ellipse));
        if (!double.IsFinite(startAngleRadians))
            throw new ArgumentOutOfRangeException(nameof(startAngleRadians));
        if (!(Math.Abs(sweepRadians) <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(sweepRadians));
    }

    private static double ReduceAngle(double angle)
    {
        if (Math.Abs(angle) <= Math.Tau)
            return Math.IEEERemainder(angle, Math.Tau);
        var (sin, cos) = Math.SinCos(angle);
        return Math.Atan2(sin, cos);
    }

    private static Vector2d MapRay(Ellipse3d ellipse, double polarAngle)
    {
        // Principal-axis rays stay on their axes even when the semiaxis ratio is extreme.
        var (sin, cos) = PlanarConic.SinCos(polarAngle);
        var xRadius = ellipse.XRadius;
        var yRadius = ellipse.YRadius;
        var largest = Math.Max(xRadius, yRadius);
        if (largest < 1)
        {
            xRadius /= largest;
            yRadius /= largest;
        }
        var x = yRadius * cos;
        var y = xRadius * sin;
        // Keep the Cartesian unit direction. Converting to an angle first would lose
        // a small but geometrically significant component near an axis.
        var scale = Math.Max(Math.Abs(x), Math.Abs(y));
        x /= scale;
        y /= scale;
        var length = double.Hypot(x, y);
        return new(x / length, y / length);
    }
}
