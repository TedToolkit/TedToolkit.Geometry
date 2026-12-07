// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/conic.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The natural form of a rational planar conic.</summary>
public enum RationalConicKind
{
    /// <summary>An ellipse using two rational half-turns.</summary>
    Ellipse,
    /// <summary>A hyperbola with poles at -1 and 1.</summary>
    Hyperbola,
    /// <summary>A parabola opening along the local X axis for a positive scale.</summary>
    Parabola,
    /// <summary>A line parallel to the local X axis.</summary>
    Line,
}

/// <summary>A placed planar conic using SolidCore's rational parameterization.</summary>
public sealed partial class RationalConic2d : ICurve2d, ICurve3d
{
    private const double EffectiveZero = 1e-12;
    private const double RootTolerance = 1e-6;
    private readonly double _sine;
    private readonly double _cosine;

    /// <summary>Creates a conic in its natural form and places it in the plane.</summary>
    /// <param name="kind">The equation family.</param>
    /// <param name="a">The X semiaxis for an ellipse or hyperbola, focal scale for a parabola, or Y ordinate for a line.</param>
    /// <param name="b">The Y semiaxis of an ellipse or hyperbola, or a stored value for the other forms.</param>
    /// <param name="origin">The translation applied after rotation.</param>
    /// <param name="rotationRadians">The counterclockwise rotation from the natural form.</param>
    /// <exception cref="ArgumentException">The kind or a placement or shape component is invalid.</exception>
    public RationalConic2d(RationalConicKind kind, double a, double b = 0, Point2d origin = default, double rotationRadians = 0)
    {
        if (!Enum.IsDefined(kind) || !double.IsFinite(a) || !double.IsFinite(b) || !origin.IsFinite || !double.IsFinite(rotationRadians))
            throw new ArgumentException("A conic requires a known kind and finite shape and placement values.");
        Kind = kind;
        A = a;
        B = b;
        Origin = origin;
        RotationRadians = rotationRadians;
        (_sine, _cosine) = Math.SinCos(rotationRadians);
    }

    /// <summary>Gets the equation family.</summary>
    public RationalConicKind Kind { get; }

    /// <summary>Gets the X semiaxis, focal scale, or ordinate of the natural conic.</summary>
    public double A { get; }

    /// <summary>Gets the Y semiaxis or the stored value for a form that uses only A.</summary>
    public double B { get; }

    /// <summary>Gets the planar placement's origin.</summary>
    public Point2d Origin { get; }

    /// <summary>Gets the counterclockwise placement angle in radians.</summary>
    public double RotationRadians { get; }

    /// <summary>Gets the natural interval used by intersection queries.</summary>
    public ParameterInterval Domain => Kind switch
    {
        RationalConicKind.Ellipse => new(-1, 3),
        RationalConicKind.Hyperbola => new(-1 + RootTolerance, 1 - RootTolerance),
        _ => new(-999, 999),
    };

    /// <inheritdoc/>
    public double DomainStart => Domain.Min;

    /// <inheritdoc/>
    public double DomainEnd => Domain.Max;

    /// <summary>Returns the natural interval bounds and their native knot multiplicities.</summary>
    /// <param name="within">An optional interval that filters the bounds inclusively.</param>
    public (double Parameter, int Multiplicity)[] GetKnotRuns(ParameterInterval? within = null)
    {
        var domain = Domain;
        var first = within is not { } range || range.Contains(domain.Min);
        var last = within is not { } filter || filter.Contains(domain.Max);
        return (first, last) switch
        {
            (true, true) => [(domain.Min, 3), (domain.Max, 3)],
            (true, false) => [(domain.Min, 3)],
            (false, true) => [(domain.Max, 3)],
            _ => [],
        };
    }

    /// <summary>Checks the kind, shape values, placement, and unwrapped rotation with the native tolerances.</summary>
    public bool ApproximatelyEquals(RationalConic2d? other) =>
        other is not null && Kind == other.Kind && Math.Abs(A - other.A) < EffectiveZero &&
        Math.Abs(B - other.B) < EffectiveZero && Origin.OffsetFrom(default).ApproximatelyEquals(other.Origin.OffsetFrom(default)) &&
        Math.Abs(RotationRadians - other.RotationRadians) < EffectiveZero;

    /// <summary>Rotates the placed curve about the plane origin, then translates it.</summary>
    /// <exception cref="ArgumentException">The rotation or resulting placement exceeds the finite range.</exception>
    public RationalConic2d Transform(double rotationRadians, Vector2d translation)
    {
        var origin = Origin.OffsetFrom(default).Rotate(rotationRadians);
        return new(Kind, A, B, new(origin.X + translation.X, origin.Y + translation.Y), RotationRadians + rotationRadians);
    }

    /// <summary>Evaluates the point. The rational formula extends outside the natural interval where finite.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The parameter is at a pole or the point exceeds the finite range.</exception>
    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) => ReadJet(parameter, 0).Point;

    /// <inheritdoc/>
    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        var (point, derivative, _) = ReadJet(parameter, 1);
        return (point, derivative);
    }

    /// <summary>Evaluates two parametric derivatives and optionally repairs a stationary tangent.</summary>
    /// <param name="parameter">The finite parameter. The ellipse join at 1 uses its lower span.</param>
    /// <param name="repairStationaryTangent">Uses the second derivative to orient a tangent below the native scaled zero.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A point or derivative exceeds the finite range.</exception>
    public (Point2d Point, Vector2d FirstDerivative, Vector2d SecondDerivative) EvaluateWithSecondDerivative(
        double parameter, bool repairStationaryTangent = false)
    {
        var (point, first, second) = ReadJet(parameter, 2);
        if (repairStationaryTangent)
        {
            var threshold = 1.1 * EffectiveZero * (1 + point.OffsetFrom(default).MaximumMagnitude);
            var length = double.Hypot(second.X, second.Y);
            if (double.Hypot(first.X, first.Y) < threshold && length > threshold)
            {
                var sign = parameter > Domain.Midpoint ? -1 : 1;
                first = new(sign * threshold * (second.X / length), sign * threshold * (second.Y / length));
            }
        }
        return (point, first, second);
    }

    Point3d ICurve3d.Evaluate(double parameter, SplineKnotSide side)
    {
        var point = Evaluate(parameter, side);
        return new(point.X, point.Y, 0);
    }

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side)
    {
        var (point, first, second) = EvaluateWithSecondDerivative(parameter);
        return new(new(point.X, point.Y, 0), new(first.X, first.Y, 0), new(second.X, second.Y, 0));
    }

    private (Point2d Point, Vector2d First, Vector2d Second) ReadJet(double parameter, int order)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var (position, first, second) = Kind switch
        {
            RationalConicKind.Ellipse when parameter > 1 => ReadRationalJet(parameter - 2, -A, -B, 1, order),
            RationalConicKind.Ellipse => ReadRationalJet(parameter, A, B, 1, order),
            RationalConicKind.Hyperbola => ReadRationalJet(parameter, A, B, -1, order),
            RationalConicKind.Parabola => (new Vector2d((A * parameter) * parameter, 2 * (A * parameter)),
                order > 0 ? new Vector2d(2 * (A * parameter), 2 * A) : default,
                order > 1 ? new Vector2d(2 * A, 0) : default),
            _ => (new Vector2d(parameter, A), new Vector2d(1, 0), default),
        };
        position = Rotate(position);
        var point = new Point2d(position.X + Origin.X, position.Y + Origin.Y);
        first = Rotate(first);
        second = Rotate(second);
        if (!point.IsFinite || !double.IsFinite(first.MaximumMagnitude) || !double.IsFinite(second.MaximumMagnitude))
            throw new ArithmeticException("The conic evaluation exceeds the finite range.");
        return (point, first, second);
    }

    private static (Vector2d Position, Vector2d First, Vector2d Second) ReadRationalJet(
        double t, double a, double b, double denominatorSign, int order)
    {
        // Express the same rational chart with a reciprocal parameter when t² would overflow.
        var large = Math.Abs(t) > 1;
        var u = large ? 1 / t : t;
        var u2 = u * u;
        var signedSquare = denominatorSign * u2;
        var d = 1 + signedSquare;
        var n = 1 - signedSquare;
        var chartSign = large ? denominatorSign : 1;
        var x = (large ? -1 : 1) * a * (n / d);
        var y = b * (2 * chartSign * u / d);
        var first = default(Vector2d);
        var second = default(Vector2d);
        if (order > 0)
        {
            var d2 = d * d;
            first = large
                ? new(a * (-4 * denominatorSign * u * u2 / d2), b * (-2 * chartSign * n * u2 / d2))
                : new(a * (-4 * denominatorSign * u / d2), b * (2 * n / d2));
            if (order > 1)
            {
                var d3 = d2 * d;
                second = large
                    ? new(a * (4 * denominatorSign * u2 * u2 * (3 - signedSquare) / d3),
                        b * (4 * chartSign * u * u2 * (1 - 3 * signedSquare) / d3))
                    : new(a * (-4 * denominatorSign * (1 - 3 * signedSquare) / d3),
                        b * (-4 * denominatorSign * u * (3 - signedSquare) / d3));
            }
        }
        return (new(x, y), first, second);
    }

    private Vector2d Rotate(Vector2d vector) =>
        new(_cosine * vector.X - _sine * vector.Y, _sine * vector.X + _cosine * vector.Y);
}
