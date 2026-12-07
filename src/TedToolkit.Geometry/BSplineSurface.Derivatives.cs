// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the tensor-product derivative matrices and rational projection in NL_SrfNurb.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates the position and a rectangular range of Cartesian partial derivatives.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="maxOrderU">The highest U differentiation order, inclusive.</param>
    /// <param name="maxOrderV">The highest V differentiation order, inclusive.</param>
    /// <param name="derivatives">
    /// The destination in U-major order, with V varying fastest and the position omitted.
    /// The partial of orders <c>(i, j)</c> is at <c>i * (maxOrderV + 1) + j - 1</c>.
    /// The required length is <c>(maxOrderU + 1) * (maxOrderV + 1) - 1</c>.
    /// </param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>The evaluated position. Extra destination entries are left untouched.</returns>
    /// <remarks>Rational surfaces can have nonzero partials above the polynomial degrees.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An order is negative, a parameter is outside its domain, or a side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">A result is nonfinite or the requested workspace exceeds the supported size.</exception>
    public Point3d EvaluateDerivatives(
        double u, double v, int maxOrderU, int maxOrderV, Span<Vector3d> derivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxOrderU);
        ArgumentOutOfRangeException.ThrowIfNegative(maxOrderV);
        return EvaluateDerivativeGrid(u, v, new(maxOrderU, maxOrderV, false), derivatives, sideU, sideV);
    }

    /// <summary>Evaluates the position and Cartesian partials through the specified total order.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="maxTotalOrder">The highest sum of U and V differentiation orders, inclusive.</param>
    /// <param name="derivatives">
    /// The packed destination in U-major order, with V varying fastest and the position omitted.
    /// For order two, the sequence is V, VV, U, UV, UU. The required length is
    /// <c>(maxTotalOrder + 1) * (maxTotalOrder + 2) / 2 - 1</c>.
    /// </param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>The evaluated position. Extra destination entries are left untouched.</returns>
    /// <remarks>Rational surfaces can have nonzero partials above the polynomial degrees.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The order is negative, a parameter is outside its domain, or a side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">A result is nonfinite or the requested workspace exceeds the supported size.</exception>
    public Point3d EvaluateDerivatives(
        double u, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxTotalOrder);
        return EvaluateDerivativeGrid(u, v, new(maxTotalOrder, maxTotalOrder, true), derivatives, sideU, sideV);
    }

    private Point3d EvaluateDerivativeGrid(
        double u, double v, SurfaceDerivativeGrid grid, Span<Vector3d> derivatives,
        SplineKnotSide sideU, SplineKnotSide sideV)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        if (grid.Count - 1 > derivatives.Length)
            throw new ArgumentException("The destination does not hold every requested partial.", nameof(derivatives));
        return EvaluateDerivativeGridCore(u, v, grid, sideU, sideV, derivatives, []);
    }

    private void ValidateDerivativeLocation(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        if (!(u >= DomainU.Start && u <= DomainU.End))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!(v >= DomainV.Start && v <= DomainV.End))
            throw new ArgumentOutOfRangeException(nameof(v));
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
    }

    private Point3d ReadScaledSurfaceTangents(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV, out SurfaceTaylorControl du, out SurfaceTaylorControl dv)
    {
        Span<SurfaceTaylorControl> first = stackalloc SurfaceTaylorControl[2];
        var point = EvaluateDerivativeGridCore(u, v, new(1, 1, true), sideU, sideV, [], first);
        du = first[1];
        dv = first[0];
        return point;
    }

    internal Point3d EvaluateContinuedEndSpans(double u, double v, int order, Span<Vector3d> derivatives,
        SplineKnotSide sideU, SplineKnotSide sideV) =>
        EvaluateDerivativeGridCore(u, v, new(order, order, true), sideU, sideV, derivatives, []);

    private Point3d EvaluateDerivativeGridCore(
        double u, double v, SurfaceDerivativeGrid grid, SplineKnotSide sideU, SplineKnotSide sideV,
        Span<Vector3d> derivatives, Span<SurfaceTaylorControl> scaledDerivatives)
    {
        var rational = _weights.Length != 0;
        if (grid.Count > (rational ? Array.MaxLength : int.MaxValue))
            throw new ArithmeticException("The requested derivative workspace exceeds the supported size.");

        var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, u, sideU);
        var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, v, sideV);
        var origin = GetDerivativeOrigin(spanU, spanV);
        var orderU = Math.Min(grid.OrderU, DegreeU);
        var orderV = Math.Min(grid.OrderV, DegreeV);
        var stride = orderV + 1;
        var polynomialCount = (orderU + 1) * stride;
        Span<SurfaceTaylorControl> polynomial = polynomialCount <= 32
            ? stackalloc SurfaceTaylorControl[polynomialCount]
            : new SurfaceTaylorControl[polynomialCount];
        EvaluateSurfaceTaylor(u, v, spanU, spanV, grid, orderU, orderV, origin, polynomial);
        var weight = polynomial[0].Weight;
        var inverseWeight = ScaledNumber.From(1).Divide(weight);
        var position = polynomial[0].Project(inverseWeight);
        var point = new SurfaceTaylorControl(
            position.X.Add(ScaledNumber.From(origin.X)), position.Y.Add(ScaledNumber.From(origin.Y)),
            position.Z.Add(ScaledNumber.From(origin.Z)), default).ToVector();

        var projectedCount = rational ? (int)grid.Count : 0;
        Span<SurfaceTaylorControl> projected = projectedCount <= 32
            ? stackalloc SurfaceTaylorControl[projectedCount]
            : new SurfaceTaylorControl[projectedCount];
        if (rational)
            projected[0] = position;

        var unit = ScaledNumber.From(1);
        var factorialU = unit;
        for (var i = 0; i <= grid.OrderU; i++)
        {
            if (i > 1)
                factorialU = factorialU.Multiply(ScaledNumber.From(i));
            var factorial = factorialU;
            for (var j = 0; j <= grid.LastV(i); j++)
            {
                var index = grid.Index(i, j);
                if (index == 0)
                    continue;
                if (j > 1)
                    factorial = factorial.Multiply(ScaledNumber.From(j));
                var coefficient = i <= orderU && j <= orderV ? polynomial[i * stride + j] : default;
                if (rational)
                {
                    // In Taylor units H = W * P. Each nonconstant weight term uses
                    // an already projected coefficient, so no binomial terms are needed.
                    for (var a = 0; a <= Math.Min(i, orderU); a++)
                        for (var b = a == 0 ? 1 : 0; b <= Math.Min(j, orderV); b++)
                        {
                            var weightTerm = polynomial[a * stride + b].Weight;
                            if (!weightTerm.IsZero)
                                coefficient = coefficient.Subtract(projected[grid.Index(i - a, j - b)].Scale(weightTerm));
                        }
                    coefficient = coefficient.Project(inverseWeight);
                    projected[index] = coefficient;
                }

                var derivative = coefficient.Scale(factorial);
                if (scaledDerivatives.IsEmpty)
                    derivatives[index - 1] = derivative.ToVector();
                else
                    scaledDerivatives[index - 1] = derivative;
            }
        }

        return new(point.X, point.Y, point.Z);
    }

    internal Point3d GetDerivativeOrigin(int spanU, int spanV)
    {
        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var bounds = new Bounds3d(_controlPoints[firstU * _countV + firstV]);
        for (var i = firstU; i <= spanU; i++)
            for (var j = firstV; j <= spanV; j++)
                bounds = bounds.Include(_controlPoints[i * _countV + j]);
        return ChooseDerivativeOrigin(bounds);
    }

    private static Point3d ChooseDerivativeOrigin(Bounds3d bounds)
    {
        return new(Choose(bounds.Min.X, bounds.Max.X), Choose(bounds.Min.Y, bounds.Max.Y),
            Choose(bounds.Min.Z, bounds.Max.Z));

        // Center only where every subtraction is exact (Sterbenz's lemma).
        static double Choose(double min, double max) =>
            min > 0 && min >= max * .5 ? min : max < 0 && max <= min * .5 ? max : 0;
    }

    private void EvaluateSurfaceTaylor(
        double u, double v, int spanU, int spanV, SurfaceDerivativeGrid grid,
        int orderU, int orderV, Point3d origin, Span<SurfaceTaylorControl> polynomial)
    {
        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var length = countU * countV;
        Span<SurfaceTaylorControl> active = length <= 32
            ? stackalloc SurfaceTaylorControl[length]
            : new SurfaceTaylorControl[length];
        Span<SurfaceTaylorControl> column = countU <= 32
            ? stackalloc SurfaceTaylorControl[countU]
            : new SurfaceTaylorControl[countU];
        Span<SurfaceTaylorControl> row = countV <= 32
            ? stackalloc SurfaceTaylorControl[countV]
            : new SurfaceTaylorControl[countV];
        Span<SurfaceTaylorControl> workV = countV <= 32
            ? stackalloc SurfaceTaylorControl[countV]
            : new SurfaceTaylorControl[countV];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                var index = (firstU + i) * _countV + firstV + j;
                var point = _controlPoints[index];
                var weight = ScaledNumber.From(_weights.Length == 0 ? 1 : _weights[index]);
                active[i * countV + j] = new(
                    ScaledNumber.From(point.X - origin.X).Multiply(weight),
                    ScaledNumber.From(point.Y - origin.Y).Multiply(weight),
                    ScaledNumber.From(point.Z - origin.Z).Multiply(weight), weight);
            }

        // Repeated control differences give each derivative net. Evaluate along U
        // first to leave a reduced V polygon, then apply the same recurrence in V.
        for (var i = 0; i <= orderU; i++)
        {
            var activeU = countU - i;
            for (var j = 0; j < countV; j++)
            {
                for (var k = 0; k < activeU; k++)
                    column[k] = active[k * countV + j];
                row[j] = EvaluateDerivativePolygon(column[..activeU], _knotsU, firstU, DegreeU, i, u);
            }

            var lastV = Math.Min(orderV, grid.LastV(i));
            for (var j = 0; j <= lastV; j++)
            {
                var activeV = countV - j;
                if (j > 0)
                    DifferentiateControls(row, activeV, 1, _knotsV, firstV, DegreeV, j);
                row[..activeV].CopyTo(workV);
                polynomial[i * (orderV + 1) + j] =
                    EvaluateDerivativePolygon(workV[..activeV], _knotsV, firstV, DegreeV, j, v);
            }

            if (i < orderU)
                DifferentiateControls(active, activeU - 1, countV, _knotsU, firstU, DegreeU, i + 1);
        }
    }

    private static void DifferentiateControls(
        Span<SurfaceTaylorControl> controls, int count, int stride, ReadOnlySpan<double> knots,
        int first, int degree, int order)
    {
        var factor = ScaledNumber.From(count).Divide(ScaledNumber.From(order));
        for (var i = 0; i < count; i++)
        {
            var width = knots[first + i + degree + 1] - knots[first + i + order];
            var scale = factor.Divide(ScaledNumber.From(width));
            for (var j = 0; j < stride; j++)
            {
                var index = i * stride + j;
                controls[index] = controls[index + stride].Subtract(controls[index]).Scale(scale);
            }
        }
    }

    private static SurfaceTaylorControl EvaluateDerivativePolygon(
        Span<SurfaceTaylorControl> controls, ReadOnlySpan<double> knots, int first,
        int degree, int order, double parameter)
    {
        for (var level = 1; level < controls.Length; level++)
            for (var i = controls.Length - 1; i >= level; i--)
            {
                var lower = knots[first + i + order];
                var upper = knots[first + i + degree + 1 - level];
                if (parameter == lower || controls[i] == controls[i - 1])
                    controls[i] = controls[i - 1];
                else if (parameter != upper)
                {
                    var width = ScaledNumber.From(upper - lower);
                    var left = ScaledNumber.From(upper - parameter).Divide(width);
                    var right = ScaledNumber.From(parameter - lower).Divide(width);
                    controls[i] = controls[i - 1].Scale(left).Add(controls[i].Scale(right));
                }
            }
        return controls[^1];
    }

    private readonly record struct SurfaceDerivativeGrid(int OrderU, int OrderV, bool TotalOrder)
    {
        public long Count => TotalOrder
            ? ((long)OrderU + 1) * (OrderU + 2L) / 2
            : ((long)OrderU + 1) * (OrderV + 1L);

        public int LastV(int i) => TotalOrder ? OrderU - i : OrderV;

        public int Index(int i, int j) =>
            (int)(i * (OrderV + 1L) - (TotalOrder ? (long)i * (i - 1) / 2 : 0) + j);
    }

    private static SurfaceTaylorControl CreateWeightedTaylorControl(Point3d point, ScaledNumber weight) =>
        new(ScaledNumber.From(point.X).Multiply(weight), ScaledNumber.From(point.Y).Multiply(weight),
            ScaledNumber.From(point.Z).Multiply(weight), weight);

    private readonly record struct SurfaceTaylorControl(ScaledNumber X, ScaledNumber Y, ScaledNumber Z, ScaledNumber Weight)
        : ISplineControl<SurfaceTaylorControl>
    {
        public ScaledVector3d Coordinates => new(X, Y, Z);

        public SurfaceTaylorControl Add(SurfaceTaylorControl other) =>
            new(X.Add(other.X), Y.Add(other.Y), Z.Add(other.Z), Weight.Add(other.Weight));

        public SurfaceTaylorControl Subtract(SurfaceTaylorControl other) =>
            new(X.Subtract(other.X), Y.Subtract(other.Y), Z.Subtract(other.Z), Weight.Subtract(other.Weight));

        public SurfaceTaylorControl Scale(ScaledNumber factor) =>
            new(X.Multiply(factor), Y.Multiply(factor), Z.Multiply(factor), Weight.Multiply(factor));

        public static SurfaceTaylorControl Blend(SurfaceTaylorControl left, SurfaceTaylorControl right, double fraction) =>
            left.Scale(ScaledNumber.From(1 - fraction)).Add(right.Scale(ScaledNumber.From(fraction)));

        public static SurfaceTaylorControl Blend(SurfaceTaylorControl left, SurfaceTaylorControl right,
            double parameter, double lower, double upper)
        {
            if (parameter == lower || left == right)
                return left;
            if (parameter == upper)
                return right;
            var width = ScaledNumber.From(upper - lower);
            return left.Scale(ScaledNumber.From(upper - parameter).Divide(width))
                .Add(right.Scale(ScaledNumber.From(parameter - lower).Divide(width)));
        }

        public SurfaceTaylorControl Project(ScaledNumber inverseWeight) =>
            new(X.Multiply(inverseWeight), Y.Multiply(inverseWeight), Z.Multiply(inverseWeight), default);

        public Vector3d ToVector()
        {
            var vector = new Vector3d(X.ToDouble(), Y.ToDouble(), Z.ToDouble());
            if (!vector.IsFinite)
                throw new ArithmeticException("A surface partial derivative or position exceeds the finite coordinate range.");
            return vector;
        }
    }
}
