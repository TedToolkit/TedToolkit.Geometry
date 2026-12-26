// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Boolean question and exact common-grid checking in surface/bspline_coincide.rs
// and surface/bspline_coincide/exact_verify.rs.

using System.Numerics;
using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private const int MaximumExactPatchDegree = 31;
    private const int MaximumExactGridCells = 262_144;
    private const int MaximumBooleanRawWitnessKnots = 16_384;
    private const int MaximumRawWitnessDegree = 8;

    internal readonly record struct BooleanCommonGridProof(BooleanSplineAffineMap? Map, int DecompositionWork,
        int RestrictionWork, int CornerRejections, int RawPointRejections)
    {
        internal int ChartProbeRejections { get; init; }
        internal int WorkSpent => DecompositionWork + RestrictionWork;
    }

    // This question concerns exact identity of both complete charts; a partial overlap or an
    // unresolved candidate leaves the existing tolerant face-pair path available. The general
    // exact proof uses the union of the affine-mapped knot grids, including unequal degrees,
    // knot refinement and positive rational weight gauges.
    internal static BooleanCommonGridProof CertifyBooleanCommonGrid(BSplineSurface first, BSplineSurface second,
        CancellationToken cancellationToken = default, int workLimit = BooleanSplineCoincidenceWork,
        BooleanSplineAffineMap? singleMap = null, bool useRawWitness = true)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentOutOfRangeException.ThrowIfNegative(workLimit);
        workLimit = Math.Min(workLimit, BooleanSplineCoincidenceWork);
        cancellationToken.ThrowIfCancellationRequested();
        var decomposed = 0;
        var restricted = 0;
        var corners = 0;
        var rawPoints = 0;
        var chartProbes = 0;
        var pieceCount = CountPieces(first, cancellationToken) + CountPieces(second, cancellationToken);
        var canProbe = useRawWitness && CanProbe(first) && CanProbe(second);
        var checkDenseMap = useRawWitness && ((long)first.KnotsU.Length + first.KnotsV.Length > 256 ||
            (long)second.KnotsU.Length + second.KnotsV.Length > 256);
        if (!SupportsExactGrid(first) || !SupportsExactGrid(second) || !canProbe && pieceCount > workLimit)
            return Result(null);

        try
        {
            var left = new ExactSplineData(first, cancellationToken);
            var right = new ExactSplineData(second, cancellationToken);
            var a = new ExactSplineChart(left, default, cancellationToken);
            foreach (var map in CandidateMaps(singleMap))
            {
                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    var b = new ExactSplineChart(right, map, cancellationToken);
                    if (useRawWitness && a.HasClampedCorners && b.HasClampedCorners && !CornersAgree(a, b))
                    {
                        corners++;
                        continue;
                    }
                    if (canProbe && RawPointMismatch(a, b, cancellationToken))
                    {
                        rawPoints++;
                        continue;
                    }

                    if (checkDenseMap && ChartPointMismatch(a, b, cancellationToken))
                    {
                        chartProbes++;
                        continue;
                    }

                    // Native reserves one unit per source Bézier piece once for the pair.
                    // Here the exact polar blossom restricts a source span directly to each
                    // common cell, algebraically the same as exact Boehm decomposition followed
                    // by de Casteljau restriction. Reserve the same decomposition charge even
                    // though unused source pieces need not be materialized.
                    if (decomposed == 0)
                    {
                        if (pieceCount > workLimit)
                            return Result(null);
                        decomposed = (int)pieceCount;
                    }

                    var u = CommonBreaks(a.UKnots, b.UKnots);
                    var v = CommonBreaks(a.VKnots, b.VKnots);
                    var cells = (long)(u.Length - 1) * (v.Length - 1);
                    if (cells <= 0 || cells > MaximumExactGridCells)
                        continue;
                    if (ReadCells(a, b, u, v, cancellationToken))
                        return Result(map);
                    if (decomposed + restricted >= workLimit)
                        return Result(null);
                }
                catch (ArithmeticException)
                {
                    // Too many bits or an unrepresentable exact candidate is not a certificate.
                    // Other maps may still be proved using the remaining shared work.
                }
            }
        }
        catch (ArithmeticException)
        {
            return Result(null);
        }
        return Result(null);

        bool ReadCells(ExactSplineChart a, ExactSplineChart b, Exact[] u, Exact[] v, CancellationToken token)
        {
            for (var i = 1; i < u.Length; i++)
                for (var j = 1; j < v.Length; j++)
                {
                    token.ThrowIfCancellationRequested();
                    if (decomposed + restricted >= workLimit)
                        return false;
                    restricted++;
                    var aPatch = a.Restrict(u[i - 1], u[i], v[j - 1], v[j], token);
                    var bPatch = b.Restrict(u[i - 1], u[i], v[j - 1], v[j], token);
                    if (!SameBezierPatch(aPatch, bPatch, token))
                        return false;
                }
            return true;
        }

        BooleanCommonGridProof Result(BooleanSplineAffineMap? map) => new(map, decomposed, restricted, corners, rawPoints)
            { ChartProbeRejections = chartProbes };

        static long CountPieces(BSplineSurface surface, CancellationToken token) =>
            (long)CountSpans(surface.KnotsU, surface.DegreeU, surface.ControlPointCountU, token) *
            CountSpans(surface.KnotsV, surface.DegreeV, surface.ControlPointCountV, token);

        static int CountSpans(ReadOnlySpan<double> knots, int degree, int count, CancellationToken token)
        {
            var spans = 0;
            for (var i = degree; i < count; i++)
            {
                token.ThrowIfCancellationRequested();
                if (knots[i] < knots[i + 1])
                    spans++;
            }
            return spans;
        }

        static bool CanProbe(BSplineSurface surface) => Math.Max(surface.DegreeU, surface.DegreeV) <= MaximumRawWitnessDegree &&
            (long)surface.KnotsU.Length + surface.KnotsV.Length <= MaximumBooleanRawWitnessKnots;

        // The common-grid proof cannot remove an interior boundary across a positional jump.
        static bool SupportsExactGrid(BSplineSurface surface) =>
            Math.Max(surface.DegreeU, surface.DegreeV) <= MaximumExactPatchDegree &&
            IsContinuous(surface.KnotsU, surface.DegreeU, surface.ControlPointCountU) &&
            IsContinuous(surface.KnotsV, surface.DegreeV, surface.ControlPointCountV);

        static bool IsContinuous(ReadOnlySpan<double> knots, int degree, int count)
        {
            for (var i = degree + 1; i < count;)
            {
                var value = knots[i];
                var end = i + 1;
                while (end < count && knots[end] == value)
                    end++;
                if (knots[degree] < value && value < knots[count] && end - i > degree)
                    return false;
                i = end;
            }
            return true;
        }
    }

    private static IEnumerable<BooleanSplineAffineMap> CandidateMaps(BooleanSplineAffineMap? single)
    {
        if (single is { } candidate)
        {
            yield return candidate;
            yield break;
        }
        // Native ordering is swap, then U reversal, then V reversal.
        for (var i = 0; i < 8; i++)
            yield return new((i & 4) != 0, (i & 2) != 0, (i & 1) != 0);
    }

    private static Exact[] CommonBreaks(Exact[] a, Exact[] b) => a.Concat(b)
        .Where(knot => knot > default(Exact) && knot < Exact.One).Append(default).Append(Exact.One)
        .Distinct().Order().ToArray();

    private static bool CornersAgree(ExactSplineChart a, ExactSplineChart b)
    {
        for (var i = 0; i < 2; i++)
            for (var j = 0; j < 2; j++)
                if (a.CartesianPole(i * (a.CountU - 1), j * (a.CountV - 1)) !=
                    b.CartesianPole(i * (b.CountU - 1), j * (b.CountV - 1)))
                    return false;
        return true;
    }

    private static bool RawPointMismatch(ExactSplineChart a, ExactSplineChart b, CancellationToken cancellationToken)
    {
        // The last two stations are tried only if every earlier station landed on a
        // knot. The fifth is deliberately off the dyadic grid of a long regular loft.
        (double U, double V)[] probes = [(.5, .5), (.25, .75), (.75, .25), (.125, .375),
            (.3819660112501051, .6180339887498949)];
        var compared = false;
        try
        {
            for (var i = 0; i < probes.Length && (i < 3 || !compared); i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var u = Exact.FromDouble(probes[i].U);
                var v = Exact.FromDouble(probes[i].V);
                if (!a.ReadStrictPoint(u, v, cancellationToken, out var p) ||
                    !b.ReadStrictPoint(u, v, cancellationToken, out var q))
                    continue;
                compared = true;
                if (!p.HasSamePoint(q))
                    return true;
            }
        }
        catch (ArithmeticException)
        {
            // A witness that exceeds the rational limit excludes nothing.
        }
        return false;
    }

    // bspline_coincide.rs::fp_map_has_point_mismatch includes continuous knot lines.
    // Evaluate on the original chart with the bounded exact blossom, so even extreme
    // rational gauges cannot manufacture a mismatch through floating normalization.
    // Equal stations leave the exact grid and its cancellation budget in charge.
    private static bool ChartPointMismatch(ExactSplineChart a, ExactSplineChart b, CancellationToken token)
    {
        ReadOnlySpan<(double U, double V)> probes = [(.5, .5), (.25, .75), (.75, .25), (.375, .125)];
        try
        {
            foreach (var (u, v) in probes)
            {
                token.ThrowIfCancellationRequested();
                var x = Exact.FromDouble(u);
                var y = Exact.FromDouble(v);
                if (!a.ReadPoint(x, y, token).HasSamePoint(b.ReadPoint(x, y, token)))
                    return true;
            }
        }
        catch (ArithmeticException)
        {
            // A larger rational witness can fail where the cell restriction succeeds.
        }
        return false;
    }

    private sealed class ExactSplineData(BSplineSurface surface, CancellationToken token)
    {
        internal BSplineSurface Surface { get; } = surface;
        internal Exact[] U { get; } = Normalize(surface.KnotsU, surface.DegreeU, surface.ControlPointCountU, token);
        internal Exact[] V { get; } = Normalize(surface.KnotsV, surface.DegreeV, surface.ControlPointCountV, token);

        private static Exact[] Normalize(ReadOnlySpan<double> knots, int degree, int count, CancellationToken token)
        {
            var origin = Exact.FromDouble(knots[degree]);
            var width = Exact.FromDouble(knots[count]) - origin;
            var result = new Exact[knots.Length];
            for (var i = 0; i < result.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                result[i] = (Exact.FromDouble(knots[i]) - origin) / width;
            }
            return result;
        }
    }

    // Both axes of an oriented chart use exact [0,1] coordinates of the first chart.
    private sealed class ExactSplineChart
    {
        private readonly BSplineSurface _surface;
        private readonly BooleanSplineAffineMap _map;
        internal Exact[] UKnots { get; }
        internal Exact[] VKnots { get; }
        internal int DegreeU => _map.Swap ? _surface.DegreeV : _surface.DegreeU;
        internal int DegreeV => _map.Swap ? _surface.DegreeU : _surface.DegreeV;
        internal int CountU => _map.Swap ? _surface.ControlPointCountV : _surface.ControlPointCountU;
        internal int CountV => _map.Swap ? _surface.ControlPointCountU : _surface.ControlPointCountV;
        internal bool HasClampedCorners => IsClamped(UKnots, DegreeU, CountU) && IsClamped(VKnots, DegreeV, CountV);

        internal ExactSplineChart(ExactSplineData data, BooleanSplineAffineMap map, CancellationToken token)
        {
            _surface = data.Surface;
            _map = map;
            UKnots = Orient(map.Swap ? data.V : data.U, map.ReverseU, token);
            VKnots = Orient(map.Swap ? data.U : data.V, map.ReverseV, token);
        }

        internal Point3d CartesianPole(int i, int j) => _surface.ControlPoints[SourceIndex(i, j)];

        internal bool ReadStrictPoint(Exact u, Exact v, CancellationToken token, out ExactPole point)
        {
            point = default;
            var i = FindSpan(UKnots, DegreeU, CountU, u);
            var j = FindSpan(VKnots, DegreeV, CountV, v);
            if (!(UKnots[i] < u && u < UKnots[i + 1] && VKnots[j] < v && v < VKnots[j + 1]))
                return false;
            point = ReadPoint(u, v, token, i, j);
            return true;
        }

        internal ExactPole ReadPoint(Exact u, Exact v, CancellationToken token) =>
            ReadPoint(u, v, token, FindSpan(UKnots, DegreeU, CountU, u), FindSpan(VKnots, DegreeV, CountV, v));

        private ExactPole ReadPoint(Exact u, Exact v, CancellationToken token, int i, int j)
        {
            var rows = new ExactPole[DegreeU + 1];
            var vLine = new ExactPole[DegreeV + 1];
            var vWork = new ExactPole[vLine.Length];
            for (var k = 0; k <= DegreeU; k++)
            {
                token.ThrowIfCancellationRequested();
                for (var l = 0; l <= DegreeV; l++)
                    vLine[l] = ReadPole(i - DegreeU + k, j - DegreeV + l);
                rows[k] = Blossom(vLine, vWork, VKnots, j, v, v, DegreeV);
            }
            return Blossom(rows, new ExactPole[rows.Length], UKnots, i, u, u, DegreeU);
        }

        // Restrict a single source knot rectangle to a subrectangle without rounding.
        // The polar blossom at p-i lower and i upper arguments is the i-th Bernstein
        // pole of the restricted interval; its tensor product gives the restricted cell.
        internal ExactBezierPatch Restrict(Exact u0, Exact u1, Exact v0, Exact v1, CancellationToken token)
        {
            var i = FindSpan(UKnots, DegreeU, CountU, u0);
            var j = FindSpan(VKnots, DegreeV, CountV, v0);
            if (!(UKnots[i] <= u0 && u0 < u1 && u1 <= UKnots[i + 1] &&
                  VKnots[j] <= v0 && v0 < v1 && v1 <= VKnots[j + 1]))
                throw new ArithmeticException("The exact common cell crosses a source knot.");

            var nu = DegreeU + 1;
            var nv = DegreeV + 1;
            var intermediate = new ExactPole[nu * nv];
            var result = new ExactPole[intermediate.Length];
            var lineV = new ExactPole[nv];
            var workV = new ExactPole[nv];
            for (var k = 0; k < nu; k++)
            {
                token.ThrowIfCancellationRequested();
                for (var l = 0; l < nv; l++)
                    lineV[l] = ReadPole(i - DegreeU + k, j - DegreeV + l);
                for (var l = 0; l < nv; l++)
                    intermediate[k * nv + l] = Blossom(lineV, workV, VKnots, j, v0, v1, l);
            }
            var lineU = new ExactPole[nu];
            var workU = new ExactPole[nu];
            for (var l = 0; l < nv; l++)
            {
                token.ThrowIfCancellationRequested();
                for (var k = 0; k < nu; k++)
                    lineU[k] = intermediate[k * nv + l];
                for (var k = 0; k < nu; k++)
                    result[k * nv + l] = Blossom(lineU, workU, UKnots, i, u0, u1, k);
            }
            return new(DegreeU, DegreeV, result);
        }

        private ExactPole ReadPole(int i, int j)
        {
            var index = SourceIndex(i, j);
            var p = _surface.ControlPoints[index];
            var w = _surface.Weights.IsEmpty ? Exact.One : Exact.FromDouble(_surface.Weights[index]);
            return new(Exact.FromDouble(p.X) * w, Exact.FromDouble(p.Y) * w, Exact.FromDouble(p.Z) * w, w);
        }

        private int SourceIndex(int i, int j)
        {
            if (_map.ReverseU)
                i = CountU - 1 - i;
            if (_map.ReverseV)
                j = CountV - 1 - j;
            return _map.Swap ? j * _surface.ControlPointCountV + i : i * _surface.ControlPointCountV + j;
        }

        private static Exact[] Orient(Exact[] knots, bool reverse, CancellationToken token)
        {
            if (!reverse)
                return knots;
            var result = new Exact[knots.Length];
            for (var i = 0; i < result.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                result[i] = Exact.One - knots[^(i + 1)];
            }
            return result;
        }

        private static bool IsClamped(Exact[] knots, int degree, int count) =>
            knots[0] == knots[degree] && knots[^1] == knots[count] &&
            knots[degree] < knots[degree + 1] && knots[count - 1] < knots[count];

        internal static int FindSpan(Exact[] knots, int degree, int count, Exact value)
        {
            var lo = degree;
            var hi = count;
            while (hi - lo > 1)
            {
                var middle = lo + (hi - lo) / 2;
                if (knots[middle] <= value)
                    lo = middle;
                else
                    hi = middle;
            }
            return lo;
        }

        internal static ExactPole Blossom(ExactPole[] line, ExactPole[] work, Exact[] knots, int span,
            Exact lower, Exact upper, int upperCount)
        {
            line.CopyTo(work, 0);
            var degree = line.Length - 1;
            for (var r = 1; r <= degree; r++)
            {
                var value = r <= degree - upperCount ? lower : upper;
                for (var j = degree; j >= r; j--)
                {
                    var lo = knots[span - degree + j];
                    var hi = knots[span + j - r + 1];
                    if (value == hi || work[j - 1] == work[j])
                        continue;
                    if (value == lo)
                        work[j] = work[j - 1];
                    else
                        work[j] = work[j - 1].Blend(work[j], (value - lo) / (hi - lo));
                }
            }
            return work[degree];
        }
    }

    private readonly record struct ExactPole(Exact X, Exact Y, Exact Z, Exact W)
    {
        internal bool HasSamePoint(ExactPole other) => X * other.W == other.X * W &&
            Y * other.W == other.Y * W && Z * other.W == other.Z * W;

        internal ExactPole Blend(ExactPole other, Exact weight)
        {
            var rest = Exact.One - weight;
            return new(X * rest + other.X * weight, Y * rest + other.Y * weight,
                Z * rest + other.Z * weight, W * rest + other.W * weight);
        }
    }

    private sealed record ExactBezierPatch(int DegreeU, int DegreeV, ExactPole[] Poles)
    {
        internal ExactPole At(int i, int j) => Poles[i * (DegreeV + 1) + j];
    }

    private static bool SameBezierPatch(ExactBezierPatch a, ExactBezierPatch b, CancellationToken cancellationToken)
    {
        for (var i = 0; i < 2; i++)
            for (var j = 0; j < 2; j++)
                if (!a.At(i * a.DegreeU, j * a.DegreeV).HasSamePoint(b.At(i * b.DegreeU, j * b.DegreeV)))
                    return false;

        // A common scale of the equally-sized weight nets makes their rational bases
        // identical, so projective equality reduces to a direct comparison of poles.
        if (a.DegreeU == b.DegreeU && a.DegreeV == b.DegreeV)
        {
            var wa = a.Poles[0].W;
            var wb = b.Poles[0].W;
            var sameGauge = true;
            for (var i = 0; i < a.Poles.Length; i++)
                if (a.Poles[i].W * wb != b.Poles[i].W * wa)
                {
                    sameGauge = false;
                    break;
                }
            if (sameGauge)
                return a.Poles.Zip(b.Poles).All(pair => pair.First.HasSamePoint(pair.Second));
        }

        // Every Bernstein coefficient of X_A W_B - X_B W_A must vanish. The
        // positive binomial denominator is common to all terms of each coefficient,
        // so omit that denominator when testing for zero. The weights remain exact.
        var au = BinomialRow(a.DegreeU);
        var av = BinomialRow(a.DegreeV);
        var bu = BinomialRow(b.DegreeU);
        var bv = BinomialRow(b.DegreeV);
        for (var u = 0; u <= a.DegreeU + b.DegreeU; u++)
            for (var v = 0; v <= a.DegreeV + b.DegreeV; v++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                Exact x = default, y = default, z = default;
                for (var i = Math.Max(0, u - b.DegreeU); i <= Math.Min(u, a.DegreeU); i++)
                    for (var j = Math.Max(0, v - b.DegreeV); j <= Math.Min(v, a.DegreeV); j++)
                    {
                        var m = u - i;
                        var n = v - j;
                        var p = a.At(i, j);
                        var q = b.At(m, n);
                        var factor = Exact.FromInteger(au[i] * av[j] * bu[m] * bv[n]);
                        x += (p.X * q.W - q.X * p.W) * factor;
                        y += (p.Y * q.W - q.Y * p.W) * factor;
                        z += (p.Z * q.W - q.Z * p.W) * factor;
                    }
                if (!x.IsZero || !y.IsZero || !z.IsZero)
                    return false;
            }
        return true;

        static BigInteger[] BinomialRow(int degree)
        {
            var row = new BigInteger[degree + 1];
            row[0] = BigInteger.One;
            for (var i = 1; i < row.Length; i++)
                row[i] = row[i - 1] * (degree - i + 1) / i;
            return row;
        }
    }
}
