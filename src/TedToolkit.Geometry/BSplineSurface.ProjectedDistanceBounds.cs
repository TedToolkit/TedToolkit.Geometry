// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's intersect/topology_solver/projected_residual.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int ProjectedBoundDegree = 8;
    private const int ProjectedBoundCellLimit = 4096;
    private const int ProjectedBoundDepthLimit = 64;

    /// <summary>Certifies a projected-distance upper bound over a closed UV rectangle.</summary>
    /// <param name="target">The finite spatial query point.</param>
    /// <param name="projectionNormal">The finite projection vector. A unit vector gives orthogonal distance.</param>
    /// <param name="upperBound">The finite nonnegative distance to prove.</param>
    /// <param name="domain">An active rectangle of positive area, or null for the full spline domain.</param>
    /// <param name="cancellationToken">Cancels the proof search.</param>
    /// <returns>True when every point in the rectangle is proved within the projected distance.</returns>
    /// <remarks>The metric is the length of the displacement crossed with the projection normal twice.
    /// Scaling the normal scales the distance by the square of that factor. A false result can mean an
    /// unsupported degree, a discontinuity touching the rectangle's upper boundary or crossing its interior,
    /// or an unresolved interval proof. The proof supports degrees one through eight on each axis.</remarks>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool IsProjectedDistanceBounded(Point3d target, Vector3d projectionNormal, double upperBound,
        Bounds2d? domain = null, CancellationToken cancellationToken = default) =>
        ProveProjectedDistanceBound(DegreeU, DegreeV, KnotsU, KnotsV, ControlPoints, Weights, [],
            domain ?? ActiveSurfaceBounds, target, projectionNormal, upperBound, cancellationToken);

    internal static bool ProveProjectedDistanceBound(int degreeU, int degreeV, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        ReadOnlySpan<HomogeneousPoint3d> homogeneous, Bounds2d domain, Point3d target, Vector3d normal,
        double upperBound, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (degreeU is <= 0 or > ProjectedBoundDegree || degreeV is <= 0 or > ProjectedBoundDegree ||
            !target.IsFinite || !normal.IsFinite || !(upperBound >= 0 && double.IsFinite(upperBound)) ||
            !IsContinuousDomain(knotsU, degreeU, domain.Min.X, domain.Max.X) ||
            !IsContinuousDomain(knotsV, degreeV, domain.Min.Y, domain.Max.Y))
            return false;

        var spansU = ReadSpans(knotsU, degreeU, domain.U);
        var spansV = ReadSpans(knotsV, degreeV, domain.V);
        if (spansU.Length == 0 || spansV.Length == 0 || (long)spansU.Length * spansV.Length > ProjectedBoundCellLimit)
            return false;
        var product = new SquareBernsteinGrid(degreeU, degreeV);
        var axis = new RoundedVector3d(normal);
        var query = new RoundedVector3d(target);
        var limit = ((Interval)upperBound).TightMultiply(upperBound);
        var stride = knotsV.Length - degreeV - 1;
        var pending = new Stack<(Coefficient[] Controls, int Depth)>();
        var visited = 0;

        foreach (var (u, spanU) in spansU)
        foreach (var (v, spanV) in spansV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var firstU = spanU - degreeU;
            var firstV = spanV - degreeV;
            var countV = degreeV + 1;
            var controls = new ProofControl[(degreeU + 1) * countV];
            for (var i = 0; i <= degreeU; i++)
            for (var j = 0; j <= degreeV; j++)
            {
                var at = (firstU + i) * stride + firstV + j;
                if (homogeneous.IsEmpty)
                {
                    var weight = (Interval)(weights.IsEmpty ? 1d : weights[at]);
                    var p = new RoundedVector3d(points[at]);
                    controls[i * countV + j] = new(new(p.X.TightMultiply(weight), p.Y.TightMultiply(weight), p.Z.TightMultiply(weight)), weight);
                }
                else
                {
                    var (numerator, weight) = homogeneous[at];
                    controls[i * countV + j] = new(new(numerator), weight);
                }
            }

            controls = ExtractAxis(controls, degreeU + 1, countV, firstU, knotsU, u.Min, u.Max, alongU: true);
            controls = ExtractAxis(controls, degreeU + 1, countV, firstV, knotsV, v.Min, v.Max, alongU: false);
            if (!TryBuildResidual(controls, product, query, axis, limit, out var coefficients) ||
                !ProveResidualGrid(coefficients, degreeU, degreeV, pending, ref visited, cancellationToken))
                return false;
        }
        return true;
    }

    internal static bool ProveProjectedCurveDistanceBound(List<RoundedSplineControl[]> segments,
        Point3d target, Vector3d normal, double upperBound, CancellationToken cancellationToken)
    {
        var pending = new Stack<(Coefficient[] Controls, int Depth)>();
        var products = new SquareBernsteinGrid?[ProjectedBoundDegree + 1];
        var query = new RoundedVector3d(target);
        var axis = new RoundedVector3d(normal);
        var limit = ((Interval)upperBound).TightMultiply(upperBound);
        var visited = 0;
        foreach (var segment in segments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var degree = segment.Length - 1;
            if (degree > ProjectedBoundDegree)
                return false;
            var product = products[degree] ??= new(degree, 0);
            var controls = Array.ConvertAll(segment, c => new ProofControl(new(c.X, c.Y, c.Z), c.Weight));
            if (!TryBuildResidual(controls, product, query, axis, limit, out var coefficients) ||
                !ProveResidualGrid(coefficients, degree, 0, pending, ref visited, cancellationToken))
                return false;
        }
        return true;
    }

    private static bool ProveResidualGrid(Coefficient[] coefficients, int degreeU, int degreeV,
        Stack<(Coefficient[] Controls, int Depth)> pending, ref int visited, CancellationToken cancellationToken)
    {
        pending.Push((coefficients, 0));
        while (pending.TryPop(out var cell))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++visited > ProjectedBoundCellLimit || Array.Exists(cell.Controls, static c => !c.Value.IsFinite))
                return false;
            if (Array.TrueForAll(cell.Controls, static c => c.Value.Low >= 0))
                continue;
            if (cell.Depth == ProjectedBoundDepthLimit || (degreeU == 0 && degreeV == 0) ||
                Array.TrueForAll(cell.Controls, static c => c.Value.High < 0))
                return false;
            var (left, right) = BisectControlGrid(cell.Controls, 2 * degreeU, 2 * degreeV,
                alongU: degreeV == 0 || cell.Depth % 2 == 0);
            pending.Push((right, cell.Depth + 1));
            pending.Push((left, cell.Depth + 1));
        }
        return true;
    }

    private static bool IsContinuousDomain(ReadOnlySpan<double> knots, int degree, double start, double end)
    {
        var last = knots[knots.Length - degree - 1];
        if (!(start >= knots[degree] && end <= last && start < end))
            return false;
        var run = 0;
        var previous = double.NaN;
        foreach (var knot in knots)
        {
            if (knot <= start)
                continue;
            if (knot > end || knot == last)
                break;
            run = knot == previous ? run + 1 : 1;
            if (run > degree)
                return false;
            previous = knot;
        }
        return true;
    }

    private static bool TryBuildResidual(ProofControl[] controls, SquareBernsteinGrid product, RoundedVector3d query,
        RoundedVector3d axis, Interval squaredLimit, out Coefficient[] residual)
    {
        residual = [];
        var count = controls.Length;
        var weights = new Interval[count];
        var x = new Interval[count];
        var y = new Interval[count];
        var z = new Interval[count];
        for (var i = 0; i < count; i++)
        {
            var (numerator, w) = controls[i];
            if (!w.IsFinite || w.Low <= 0 || !numerator.IsFinite)
                return false;
            var delta = new RoundedVector3d(numerator.X.TightSubtract(query.X.TightMultiply(w)),
                numerator.Y.TightSubtract(query.Y.TightMultiply(w)), numerator.Z.TightSubtract(query.Z.TightMultiply(w)));
            var projected = Cross(Cross(axis, delta), axis);
            weights[i] = w;
            x[i] = projected.X;
            y[i] = projected.Y;
            z[i] = projected.Z;
        }

        // With positive W the distance inequality is U² W² - |N × (H - QW) × N|² >= 0.
        // Nonnegative Bernstein coefficients certify it throughout a cell.
        var ww = product.Square(weights);
        var xx = product.Square(x);
        var yy = product.Square(y);
        var zz = product.Square(z);
        residual = new Coefficient[ww.Length];
        for (var i = 0; i < ww.Length; i++)
            residual[i] = new(ww[i].TightMultiply(squaredLimit).TightSubtract(xx[i]).TightSubtract(yy[i]).TightSubtract(zz[i]));
        return true;

        static RoundedVector3d Cross(RoundedVector3d a, RoundedVector3d b) => new(
            a.Y.TightMultiply(b.Z).TightSubtract(a.Z.TightMultiply(b.Y)),
            a.Z.TightMultiply(b.X).TightSubtract(a.X.TightMultiply(b.Z)),
            a.X.TightMultiply(b.Y).TightSubtract(a.Y.TightMultiply(b.X)));
    }

    private readonly record struct ProofControl(RoundedVector3d Numerator, Interval Weight) : ISplineControl<ProofControl>
    {
        private static ProofControl Invalid
        {
            get
            {
                var interval = new Interval(double.NegativeInfinity, double.PositiveInfinity);
                return new(new(interval, interval, interval), interval);
            }
        }

        public static ProofControl Blend(ProofControl a, ProofControl b, double fraction) => Blend(a, b, (Interval)fraction);

        public static ProofControl Blend(ProofControl a, ProofControl b, double parameter, double lower, double upper)
        {
            if (!(lower < upper && parameter >= lower && parameter <= upper))
                return Invalid;
            if (parameter == lower)
                return a;
            if (parameter == upper)
                return b;
            var fraction = ((Interval)parameter).TightSubtract(lower).TightDivide(((Interval)upper).TightSubtract(lower));
            return fraction.IsFinite ? Blend(a, b, new Interval(Math.Max(0, fraction.Low), Math.Min(1, fraction.High))) : Invalid;
        }

        private static ProofControl Blend(ProofControl a, ProofControl b, Interval fraction) => new(new(
            Interval.InterpolateConvex(a.Numerator.X, b.Numerator.X, fraction),
            Interval.InterpolateConvex(a.Numerator.Y, b.Numerator.Y, fraction),
            Interval.InterpolateConvex(a.Numerator.Z, b.Numerator.Z, fraction)),
            Interval.InterpolateConvex(a.Weight, b.Weight, fraction));
    }

    private readonly record struct Coefficient(Interval Value) : ISplineControl<Coefficient>
    {
        public static Coefficient Blend(Coefficient a, Coefficient b, double fraction) =>
            new(Interval.InterpolateConvex(a.Value, b.Value, fraction));

        public static Coefficient Blend(Coefficient a, Coefficient b, double parameter, double lower, double upper) =>
            new(Interval.InterpolateConvex(a.Value, b.Value, ((Interval)parameter).TightSubtract(lower)
                .TightDivide(((Interval)upper).TightSubtract(lower))));
    }

    private sealed class SquareBernsteinGrid(int degreeU, int degreeV)
    {
        private readonly Interval[] _weightsU = ReadWeights(degreeU);
        private readonly Interval[] _weightsV = ReadWeights(degreeV);

        internal Interval[] Square(ReadOnlySpan<Interval> input)
        {
            var countV = degreeV + 1;
            var outputStride = 2 * degreeV + 1;
            var output = new Interval[(2 * degreeU + 1) * outputStride];
            for (var ai = 0; ai <= degreeU; ai++)
            for (var bi = 0; bi <= degreeU; bi++)
            {
                var uWeight = _weightsU[ai * (degreeU + 1) + bi];
                for (var aj = 0; aj <= degreeV; aj++)
                for (var bj = 0; bj <= degreeV; bj++)
                {
                    var vWeight = _weightsV[aj * countV + bj];
                    var term = input[ai * countV + aj].TightMultiply(input[bi * countV + bj]);
                    var at = (ai + bi) * outputStride + aj + bj;
                    output[at] = output[at].TightAdd(uWeight.TightMultiply(vWeight).TightMultiply(term));
                }
            }
            return output;
        }

        private static Interval[] ReadWeights(int degree)
        {
            var count = degree + 1;
            var weights = new Interval[count * count];
            for (var i = 0; i < count; i++)
                for (var j = 0; j < count; j++)
                {
                    // At these degrees the binomial products are exact in double precision.
                    var numerator = (Interval)(RoundedBernstein.Binomial(degree, i) * RoundedBernstein.Binomial(degree, j));
                    weights[i * count + j] = numerator.TightDivide(RoundedBernstein.Binomial(2 * degree, i + j));
                }
            return weights;
        }
    }
}

public sealed partial class HomogeneousBSplineSurface
{
    /// <inheritdoc cref="BSplineSurface.IsProjectedDistanceBounded"/>
    /// <remarks>On each extracted Bézier cell every homogeneous weight must have a positive lower bound.</remarks>
    public bool IsProjectedDistanceBounded(Point3d target, Vector3d projectionNormal, double upperBound,
        Bounds2d? domain = null, CancellationToken cancellationToken = default) =>
        BSplineSurface.ProveProjectedDistanceBound(DegreeU, DegreeV, KnotsU, KnotsV, [], [], ControlPoints,
            domain ?? new Bounds2d(DomainU.Start, DomainV.Start, DomainU.End, DomainV.End),
            target, projectionNormal, upperBound, cancellationToken);
}
