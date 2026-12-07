// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the composition-matrix fit and all-cell proof in ssi/src/algebraic.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An implicit polynomial whose zero set contains a spline chart within the fitting proof's rounding bound.</summary>
public sealed class SplineAlgebraicForm
{
    /// <summary>The largest total degree considered by the implicit fit.</summary>
    public const int MaximumDegree = 10;

    private const double RankThreshold = 1e-13;
    private const double ProofThreshold = 1e-11;
    private const double EvaluationRounding = 64 * 2.2204460492503131e-16;
    private readonly Exponents[] _terms;
    private readonly double[] _coefficients;

    private SplineAlgebraicForm(int degree, Point3d center, double lengthScale, Exponents[] terms, double[] coefficients,
        double maximumRelativeResidual)
    {
        (Degree, Center, LengthScale, MaximumRelativeResidual) = (degree, center, lengthScale, maximumRelativeResidual);
        (_terms, _coefficients) = (terms, coefficients);
    }

    /// <summary>The total degree of the polynomial.</summary>
    public int Degree { get; }

    /// <summary>The origin used to normalize the polynomial's coordinates.</summary>
    public Point3d Center { get; }

    /// <summary>The distance in model units represented by one unit in the normalized coordinates.</summary>
    public double LengthScale { get; }

    /// <summary>The largest absolute normalized Bernstein coefficient found over the fitted chart.</summary>
    public double MaximumRelativeResidual { get; }

    internal bool TryReadQuadraticPart(out QuadraticSplineForm part)
    {
        part = default;
        if (Degree != 2)
            return false;
        // GetTerms orders degree two as 1, X, Y, Z, XX, XY, XZ, YY, YZ, ZZ.
        var xy = .5 * _coefficients[5];
        var xz = .5 * _coefficients[6];
        var yz = .5 * _coefficients[8];
        part = new(new(_coefficients[4], xy, xz), new(xy, _coefficients[7], yz), new(xz, yz, _coefficients[9]),
            new(.5 * _coefficients[1], .5 * _coefficients[2], .5 * _coefficients[3]));
        return true;
    }

    /// <summary>Evaluates the equation, its world-coordinate gradient, and the sum of absolute term magnitudes at a point.</summary>
    /// <remarks>The form's coefficient vector has unit length. Its sign is arbitrary.</remarks>
    public (double Value, Vector3d Gradient, double TermMagnitude) Evaluate(Point3d point)
    {
        var offset = point.OffsetFrom(Center).Divide(LengthScale);
        Span<double> x = stackalloc double[Degree + 1];
        Span<double> y = stackalloc double[Degree + 1];
        Span<double> z = stackalloc double[Degree + 1];
        x[0] = y[0] = z[0] = 1;
        for (var i = 1; i <= Degree; i++)
        {
            x[i] = x[i - 1] * offset.X;
            y[i] = y[i - 1] * offset.Y;
            z[i] = z[i - 1] * offset.Z;
        }

        double value = 0, magnitude = 0, dx = 0, dy = 0, dz = 0;
        for (var i = 0; i < _terms.Length; i++)
        {
            var (a, b, c, _) = _terms[i];
            var coefficient = _coefficients[i];
            var term = coefficient * x[a] * y[b] * z[c];
            value += term;
            magnitude += Math.Abs(term);
            if (a > 0)
                dx += coefficient * a * x[a - 1] * y[b] * z[c];
            if (b > 0)
                dy += coefficient * b * x[a] * y[b - 1] * z[c];
            if (c > 0)
                dz += coefficient * c * x[a] * y[b] * z[c - 1];
        }
        return (value, new Vector3d(dx, dy, dz).Divide(LengthScale), magnitude);
    }

    /// <summary>Projects along successive local gradients to a zero of the implicit equation.</summary>
    /// <param name="point">The initial point in world coordinates.</param>
    /// <param name="projection">The converged world point on success.</param>
    /// <returns>True if the iteration reaches a zero to evaluation precision.</returns>
    /// <remarks>The zero set can extend beyond the chart and the iteration can select any branch it reaches.</remarks>
    public bool TryProjectPoint(Point3d point, out Point3d projection)
    {
        projection = default;
        for (var iteration = 0; iteration <= 50; iteration++)
        {
            var (value, gradient, magnitude) = Evaluate(point);
            if (!(double.IsFinite(value) && double.IsFinite(magnitude)))
                break;
            if (Math.Abs(value) <= EvaluationRounding * magnitude)
            {
                projection = point;
                return true;
            }
            var length = gradient.Length;
            if (!(length > 0 && double.IsFinite(length)))
                break;
            var next = point.Along(gradient.Divide(length), -value / length);
            if (!next.IsFinite || next == point)
                break;
            point = next;
        }
        return false;
    }

    /// <summary>Composes the equation with a clamped Bézier cell.</summary>
    /// <param name="piece">The exact spline cell in its original parameter domain.</param>
    /// <param name="field">The normalized homogeneous equation on success.</param>
    /// <returns>True when the cell and product can be represented with finite coefficients.</returns>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    public bool TryCompose(SplineIntersectionBezierPiece piece, [NotNullWhen(true)] out SplineImplicitField? field)
    {
        var cell = piece.ReadBezierCell();
        field = null;
        if (Degree > CellDegreeLimit(cell) || !CellPowers.TryCreate(cell, Center, LengthScale, out var powers))
            return false;
        for (var degree = 1; degree <= Degree; degree++)
            powers.Raise(GetTerms(degree));
        var values = new double[powers.CoefficientCount];
        for (var i = 0; i < _terms.Length; i++)
        {
            var term = powers[_terms[i]].Coefficients;
            for (var row = 0; row < values.Length; row++)
                values[row] += _coefficients[i] * term[row];
        }
        field = new(new(Degree * cell.DegreeU, Degree * cell.DegreeV, values.AsSpan()), cell.ActiveSurfaceBounds,
            true, piece.ContinuesAfterU, piece.ContinuesAfterV);
        return true;
    }

    internal static bool TryFit(ReadOnlySpan<SplineIntersectionBezierPiece> pieces, int maximumDegree,
        CancellationToken cancellationToken, [NotNullWhen(true)] out SplineAlgebraicForm? form)
    {
        form = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (pieces.IsEmpty)
            return false;

        var origin = pieces[0].Surface.ControlPoints[0];
        var sum = default(Vector3d);
        long count = 0;
        foreach (var piece in pieces)
        {
            foreach (var point in piece.Surface.ControlPoints)
            {
                count++;
                var offset = point.OffsetFrom(origin);
                sum = sum.Add(offset.Subtract(sum).Divide(count));
            }
        }
        var center = origin.Along(sum, 1);
        var length = 0d;
        var first = pieces[0].Surface;
        var cap = (int)Math.Min(maximumDegree, Math.Max(1L, 2L * first.DegreeU * first.DegreeV));
        foreach (var piece in pieces)
        {
            foreach (var point in piece.Surface.ControlPoints)
                length = Math.Max(length, point.OffsetFrom(center).Length);
            cap = Math.Min(cap, CellDegreeLimit(piece.Surface));
        }
        if (cap < 1 || !(length > 0 && double.IsFinite(length)))
            return false;

        var cells = new CellPowers[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            if (!CellPowers.TryCreate(pieces[i].Surface, center, length, out var powers))
                return false;
            cells[i] = powers;
        }

        for (var degree = 1; degree <= cap; degree++)
        {
            var terms = GetTerms(degree);
            var rows = 0;
            foreach (var cell in cells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                cell.Raise(terms);
                rows = checked(rows + cell.CoefficientCount);
            }
            if (rows < terms.Length)
                continue;

            // Select enough rows to propose a null vector. Every cell participates in the coefficient proof.
            var stride = Math.Max(rows / (4 * terms.Length), 1);
            if (!TryFindNullVector(cells, terms, rows, stride, out var coefficients))
                continue;
            if (!TryProve(cells, terms, coefficients, out var residual))
            {
                if (stride == 1 || !TryFindNullVector(cells, terms, rows, 1, out coefficients) ||
                    !TryProve(cells, terms, coefficients, out residual))
                    continue;
            }
            form = new(degree, center, length, terms, coefficients, residual);
            return true;
        }
        return false;
    }

    private static bool TryFindNullVector(CellPowers[] cells, Exponents[] terms, int rows, int stride,
        [NotNullWhen(true)] out double[]? coefficients)
    {
        coefficients = null;
        var matrix = new DenseMatrix((rows - 1) / stride + 1, terms.Length);
        var start = 0;
        foreach (var cell in cells)
        {
            var count = cell.CoefficientCount;
            var first = (stride - start % stride) % stride;
            for (var column = 0; column < terms.Length; column++)
            {
                var term = cell[terms[column]].Coefficients;
                for (var row = first; row < count; row += stride)
                    matrix[(start + row) / stride, column] = term[row];
            }
            start += count;
        }
        if (!matrix.TryFactorSvd(out var factors))
            return false;
        var singular = factors.SingularValues;
        var smallest = 0;
        var largest = 0d;
        for (var i = 0; i < singular.Length; i++)
        {
            if (singular[i] < singular[smallest])
                smallest = i;
            largest = Math.Max(largest, singular[i]);
        }
        if (!(largest > 0 && singular[smallest] <= RankThreshold * largest))
            return false;

        var right = factors.GetRightVectors();
        coefficients = new double[terms.Length];
        for (var i = 0; i < terms.Length; i++)
            coefficients[i] = right[i, smallest];
        return true;
    }

    private static bool TryProve(CellPowers[] cells, Exponents[] terms, double[] coefficients, out double residual)
    {
        residual = 0;
        var values = new double[cells.Max(cell => cell.CoefficientCount)];
        foreach (var cell in cells)
        {
            var count = cell.CoefficientCount;
            Array.Clear(values, 0, count);
            for (var column = 0; column < terms.Length; column++)
            {
                var term = cell[terms[column]].Coefficients;
                for (var row = 0; row < count; row++)
                    values[row] += coefficients[column] * term[row];
            }
            for (var row = 0; row < count; row++)
                residual = Math.Max(residual, Math.Abs(values[row]));
            if (!(residual <= ProofThreshold))
                return false;
        }
        return true;
    }

    private static int CellDegreeLimit(BSplineSurface cell) =>
        BernsteinSurfacePolynomial.MaximumDegree / Math.Max(1, Math.Max(cell.DegreeU, cell.DegreeV));

    private static Exponents[] GetTerms(int degree)
    {
        var terms = new Exponents[(degree + 1) * (degree + 2) * (degree + 3) / 6];
        var index = 0;
        for (var total = 0; total <= degree; total++)
        for (var x = total; x >= 0; x--)
        for (var y = total - x; y >= 0; y--)
            terms[index++] = new(x, y, total - x - y, degree - total);
        return terms;
    }

    private readonly record struct Exponents(int X, int Y, int Z, int W);

    private sealed class CellPowers(BernsteinSurfacePolynomial[] coordinates)
    {
        private int _degree;
        private Dictionary<Exponents, BernsteinSurfacePolynomial> _level = new()
        {
            [default] = BernsteinSurfacePolynomial.Constant(1),
        };

        public int CoefficientCount => (_degree * coordinates[0].DegreeU + 1) * (_degree * coordinates[0].DegreeV + 1);

        public BernsteinSurfacePolynomial this[Exponents term] => _level[term];

        public static bool TryCreate(BSplineSurface cell, Point3d center, double length, [NotNullWhen(true)] out CellPowers? powers)
        {
            powers = null;
            var points = cell.ControlPoints;
            var weights = cell.Weights;
            var weightScale = weights.IsEmpty ? 1d : 0d;
            foreach (var weight in weights)
                weightScale = Math.Max(weightScale, weight);
            double[][] values = [new double[points.Length], new double[points.Length], new double[points.Length], new double[points.Length]];
            var scale = 0d;
            for (var i = 0; i < points.Length; i++)
            {
                var w = weights.IsEmpty ? 1 : weights[i] / weightScale;
                var xyz = points[i].OffsetFrom(center).Divide(length).Scale(w);
                if (!(w > 0) || !xyz.IsFinite)
                    return false;
                (values[0][i], values[1][i], values[2][i], values[3][i]) = (xyz.X, xyz.Y, xyz.Z, w);
                scale = Math.Max(scale, Math.Max(w, xyz.MaximumMagnitude));
            }
            // A uniform homogeneous rescaling keeps the surface and normalizes the proof's term bound to one.
            var coordinates = new BernsteinSurfacePolynomial[4];
            for (var axis = 0; axis < coordinates.Length; axis++)
            {
                for (var i = 0; i < points.Length; i++)
                    values[axis][i] /= scale;
                coordinates[axis] = new(cell.DegreeU, cell.DegreeV, values[axis].AsSpan());
            }
            powers = new(coordinates);
            return true;
        }

        public void Raise(Exponents[] terms)
        {
            _degree++;
            var next = new Dictionary<Exponents, BernsteinSurfacePolynomial>(terms.Length);
            foreach (var term in terms)
            {
                var (x, y, z, w) = term;
                var (axis, previous) = w > 0 ? (3, term with { W = w - 1 })
                    : z > 0 ? (2, term with { Z = z - 1 })
                    : y > 0 ? (1, term with { Y = y - 1 })
                    : (0, term with { X = x - 1 });
                next.Add(term, _level[previous].Multiply(coordinates[axis]));
            }
            _level = next;
        }
    }
}

internal readonly record struct QuadraticSplineForm(Vector3d RowX, Vector3d RowY, Vector3d RowZ, Vector3d LinearHalf)
{
    public Vector3d Multiply(Vector3d vector) => new(RowX.Dot(vector), RowY.Dot(vector), RowZ.Dot(vector));
}

public sealed partial class PreparedSplineIntersectionPatch
{
    /// <summary>Finds the lowest-degree implicit polynomial certified over every Bézier cell of the chart.</summary>
    /// <param name="form">The certified form on success.</param>
    /// <param name="maximumDegree">The highest total degree to try, from one to <see cref="SplineAlgebraicForm.MaximumDegree"/>.</param>
    /// <param name="cancellationToken">A token observed during the fit.</param>
    /// <returns>True if the composition matrix admits a form whose coefficients pass the rounding proof.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The degree limit is outside the supported range.</exception>
    /// <exception cref="OperationCanceledException">The fit was canceled.</exception>
    public bool TryFitAlgebraicSupport([NotNullWhen(true)] out SplineAlgebraicForm? form,
        int maximumDegree = SplineAlgebraicForm.MaximumDegree, CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumDegree, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(maximumDegree, SplineAlgebraicForm.MaximumDegree);
        return SplineAlgebraicForm.TryFit(Pieces.Span, maximumDegree, cancellationToken, out form);
    }
}
