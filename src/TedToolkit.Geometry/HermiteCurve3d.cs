// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmHermiteCurve evaluation and its Bézier representation in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A spatial cubic defined by positions and first derivatives at parameters zero and one.</summary>
public readonly partial record struct HermiteCurve3d : ICurve3d
{
    private static readonly double[] CubicKnots = [0, 0, 0, 0, 1, 1, 1, 1];

    /// <summary>Creates a cubic Hermite curve on the closed unit interval.</summary>
    /// <param name="start">The finite position at zero.</param>
    /// <param name="startDerivative">The finite first derivative at zero.</param>
    /// <param name="end">The finite position at one.</param>
    /// <param name="endDerivative">The finite first derivative at one.</param>
    /// <exception cref="ArgumentException">An endpoint or derivative has a nonfinite coordinate.</exception>
    public HermiteCurve3d(Point3d start, Vector3d startDerivative, Point3d end, Vector3d endDerivative)
    {
        if (!start.IsFinite || !startDerivative.IsFinite || !end.IsFinite || !endDerivative.IsFinite)
            throw new ArgumentException("Hermite positions and derivatives must be finite.");
        Start = start;
        StartDerivative = startDerivative;
        End = end;
        EndDerivative = endDerivative;
    }

    /// <summary>The position at parameter zero.</summary>
    public Point3d Start { get; }
    /// <summary>The first derivative at parameter zero.</summary>
    public Vector3d StartDerivative { get; }
    /// <summary>The position at parameter one.</summary>
    public Point3d End { get; }
    /// <summary>The first derivative at parameter one.</summary>
    public Vector3d EndDerivative { get; }
    /// <summary>The inclusive lower domain bound, zero.</summary>
    public double DomainStart => 0;
    /// <summary>The inclusive upper domain bound, one.</summary>
    public double DomainEnd => 1;

    /// <summary>Evaluates the cubic position at a parameter in [0, 1].</summary>
    /// <param name="parameter">A finite parameter in the active domain.</param>
    /// <param name="side">The knot side, which has no effect on a single polynomial span.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The position exceeds the finite range.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateParameter(parameter, side);
        return EvaluateCore(parameter);
    }

    /// <summary>Evaluates the position and writes derivatives starting at the first order.</summary>
    /// <param name="parameter">A finite parameter in [0, 1].</param>
    /// <param name="derivatives">The destination. Entries above order three are set to zero.</param>
    /// <param name="side">The knot side, which has no effect on a single polynomial span.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">A requested position or derivative exceeds the finite range.</exception>
    public Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateParameter(parameter, side);
        var point = EvaluateCore(parameter);
        if (derivatives.IsEmpty)
            return point;
        if (derivatives.Length == 1 && parameter is 0 or 1)
        {
            derivatives[0] = parameter == 0 ? StartDerivative : EndDerivative;
            return point;
        }

        var (x, y, z) = GetCoordinateDerivatives();
        derivatives[0] = parameter switch
        {
            0 => StartDerivative,
            1 => EndDerivative,
            _ => new(x.First(parameter), y.First(parameter), z.First(parameter)),
        };
        if (derivatives.Length >= 2)
            derivatives[1] = new(x.Second(parameter), y.Second(parameter), z.Second(parameter));
        if (derivatives.Length >= 3)
        {
            derivatives[2] = new(x.Third, y.Third, z.Third);
            derivatives[3..].Clear();
        }
        foreach (var derivative in derivatives[..Math.Min(3, derivatives.Length)])
            if (!derivative.IsFinite)
                throw new ArithmeticException("A requested Hermite derivative exceeds the finite range.");
        return point;
    }

    /// <summary>Evaluates the position and first three derivatives, including zero derivatives at stationary points.</summary>
    /// <inheritdoc cref="Evaluate(double, SplineKnotSide)" path="/param"/>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The position or a derivative exceeds the finite range.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = EvaluateDerivatives(parameter, derivatives, side);
        return new(point, derivatives[0], derivatives[1], derivatives[2]);
    }

    /// <summary>Evaluates the position and first derivative on [0, 1].</summary>
    /// <inheritdoc cref="EvaluateJet(double, SplineKnotSide)" path="/param|/exception"/>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[1];
        var point = EvaluateDerivatives(parameter, derivatives, side);
        return (point, derivatives[0]);
    }

    /// <summary>Gets a unit tangent, using the requested one-sided limit at a stationary point.</summary>
    /// <param name="parameter">A finite parameter in [0, 1].</param>
    /// <param name="tangent">The unit tangent on success, otherwise the zero vector.</param>
    /// <param name="side">The requested side of a stationary interior point. Endpoints use the side inside the domain.</param>
    /// <returns>Whether the curve has a nonzero directional derivative or tangent limit.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public bool TryGetTangentDirection(double parameter, out Vector3d tangent, SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateParameter(parameter, side);
        var (x, y, z) = GetCoordinateDerivatives();
        if (parameter is 0 or 1)
        {
            var endpoint = parameter == 0 ? StartDerivative : EndDerivative;
            if (endpoint.TryNormalizeDirection(out tangent))
                return true;
        }
        else if (TryDirection(x.FirstScaled(parameter), y.FirstScaled(parameter), z.FirstScaled(parameter), out tangent))
            return true;

        if (TryDirection(x.SecondScaled(parameter), y.SecondScaled(parameter), z.SecondScaled(parameter), out tangent))
        {
            if (parameter == 1 || (parameter > 0 && side == SplineKnotSide.Left))
                tangent = tangent.Scale(-1);
            return true;
        }
        return TryDirection(x.Quadratic, y.Quadratic, z.Quadratic, out tangent);

        bool TryDirection(double vx, double vy, double vz, out Vector3d direction)
        {
            // Align the independently scaled coordinate derivatives before normalizing the vector.
            var exponent = Math.Max(vx == 0 ? int.MinValue : x.Exponent + Math.ILogB(vx),
                Math.Max(vy == 0 ? int.MinValue : y.Exponent + Math.ILogB(vy), vz == 0 ? int.MinValue : z.Exponent + Math.ILogB(vz)));
            direction = default;
            if (exponent == int.MinValue)
                return false;
            return new Vector3d(Math.ScaleB(vx, x.Exponent - exponent), Math.ScaleB(vy, y.Exponent - exponent),
                Math.ScaleB(vz, z.Exponent - exponent)).TryNormalizeDirection(out direction);
        }
    }

    /// <summary>Writes the four Bézier control points of the same cubic.</summary>
    /// <exception cref="ArgumentException">The destination has fewer than four entries.</exception>
    /// <exception cref="ArithmeticException">A Bézier control point exceeds the finite range.</exception>
    public void CopyBezierControlPoints(Span<Point3d> destination)
    {
        if (destination.Length < 4)
            throw new ArgumentException("The destination must hold four control points.", nameof(destination));
        if (!TryGetBezierHandles(Start, StartDerivative, End, EndDerivative, 1, out var first, out var second))
            throw new ArithmeticException("A Hermite control point exceeds the finite range.");
        destination[0] = Start;
        destination[1] = first;
        destination[2] = second;
        destination[3] = End;
    }

    /// <summary>Converts the cubic to a clamped polynomial B-spline with the same parameterization.</summary>
    /// <exception cref="ArithmeticException">A Bézier control point exceeds the finite range.</exception>
    public BSplineCurve ToBSplineCurve()
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        CopyBezierControlPoints(controls);
        return new(3, controls, CubicKnots);
    }

    internal static BSplineCurve CreateBezierSpline(Point3d start, Point3d first, Point3d second, Point3d end) =>
        new(3, [start, first, second, end], CubicKnots);

    internal static bool TryGetBezierHandles(Point3d start, Vector3d startDerivative, Point3d end, Vector3d endDerivative,
        double parameterWidth, out Point3d first, out Point3d second)
    {
        var scale = parameterWidth / 3;
        first = Along(start, startDerivative, scale);
        second = Along(end, endDerivative, -scale);
        return first.IsFinite && second.IsFinite;

        static Point3d Along(Point3d point, Vector3d derivative, double factor) => new(
            Math.FusedMultiplyAdd(derivative.X, factor, point.X), Math.FusedMultiplyAdd(derivative.Y, factor, point.Y),
            Math.FusedMultiplyAdd(derivative.Z, factor, point.Z));
    }

    internal static Point3d EvaluateBezier(Point3d start, Point3d first, Point3d second, Point3d end, double parameter)
    {
        var a = Blend(start, first, parameter);
        var b = Blend(first, second, parameter);
        var c = Blend(second, end, parameter);
        return Blend(Blend(a, b, parameter), Blend(b, c, parameter), parameter);

        static Point3d Blend(Point3d a, Point3d b, double t) =>
            new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t), double.Lerp(a.Z, b.Z, t));
    }

    private Point3d EvaluateCore(double t)
    {
        if (t == 0)
            return Start;
        if (t == 1)
            return End;

        var complement = 1 - t;
        var blend = t * t * (1 + 2 * complement);
        var startWeight = t * complement * complement;
        var endWeight = -t * t * complement;
        var point = new Point3d(
            Coordinate(Start.X, End.X, StartDerivative.X, EndDerivative.X),
            Coordinate(Start.Y, End.Y, StartDerivative.Y, EndDerivative.Y),
            Coordinate(Start.Z, End.Z, StartDerivative.Z, EndDerivative.Z));
        if (!point.IsFinite)
            throw new ArithmeticException("The Hermite position exceeds the finite range.");
        return point;

        double Coordinate(double start, double end, double first, double last) =>
            (start == end ? start : double.Lerp(start, end, blend)) + Math.FusedMultiplyAdd(first, startWeight, last * endWeight);
    }

    private (CoordinateDerivative X, CoordinateDerivative Y, CoordinateDerivative Z) GetCoordinateDerivatives() => (
        CoordinateDerivative.Create(Start.X, End.X, StartDerivative.X, EndDerivative.X),
        CoordinateDerivative.Create(Start.Y, End.Y, StartDerivative.Y, EndDerivative.Y),
        CoordinateDerivative.Create(Start.Z, End.Z, StartDerivative.Z, EndDerivative.Z));

    private static void ValidateParameter(double parameter, SplineKnotSide side)
    {
        if (!(parameter >= 0 && parameter <= 1))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
    }

    private readonly record struct CoordinateDerivative(double Constant, double Linear, double Quadratic, int Exponent)
    {
        public static CoordinateDerivative Create(double start, double end, double first, double last)
        {
            var chord = end - start;
            var magnitude = Math.Max(double.IsFinite(chord) ? Math.Abs(chord) : Math.Max(Math.Abs(start), Math.Abs(end)),
                Math.Max(Math.Abs(first), Math.Abs(last)));
            if (magnitude == 0)
                return default;

            // Form the power coefficients in scaled chord units, including when the chord itself would overflow.
            var exponent = Math.ILogB(magnitude);
            chord = double.IsFinite(chord) ? Math.ScaleB(chord, -exponent) : Math.ScaleB(end, -exponent) - Math.ScaleB(start, -exponent);
            first = Math.ScaleB(first, -exponent);
            last = Math.ScaleB(last, -exponent);
            var startDelta = first - chord;
            var endDelta = last - chord;
            return new(first, -4 * startDelta - 2 * endDelta, 3 * (startDelta + endDelta), exponent);
        }

        public double FirstScaled(double parameter) => Math.FusedMultiplyAdd(parameter,
            Math.FusedMultiplyAdd(parameter, Quadratic, Linear), Constant);
        public double SecondScaled(double parameter) => Math.FusedMultiplyAdd(2 * parameter, Quadratic, Linear);
        public double First(double parameter) => Math.ScaleB(FirstScaled(parameter), Exponent);
        public double Second(double parameter) => Math.ScaleB(SecondScaled(parameter), Exponent);
        public double Third => Math.ScaleB(2 * Quadratic, Exponent);
    }
}
