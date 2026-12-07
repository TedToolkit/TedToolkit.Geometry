// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the directed chart and seam proof in SolidCore's geom/form_fill/regularity.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int FillProofDepth = 24;
    private const int FillCornerProofDepth = 96;
    private const int FillCornerNeighborDepth = 6;
    internal const int FillProofControlLimit = 16_384;

    internal static bool CertifyFormFillRegularity(HomogeneousBSplineSurface surface)
    {
        var u = new SplineSpace(surface.DegreeU, surface.KnotsU);
        var v = new SplineSpace(surface.DegreeV, surface.KnotsV);
        if (surface.ControlPoints.Length > FillProofControlLimit)
            throw new ArithmeticException("The cap exceeds the regularity proof control limit.");
        foreach (var control in surface.ControlPoints)
            if (control.Weight <= 0)
                throw new ArgumentException("The regularity proof requires positive homogeneous weights.", nameof(surface));
        var spansU = ReadSpans(u.Knots, u.Degree, new(u.Domain.Start, u.Domain.End));
        var spansV = ReadSpans(v.Knots, v.Degree, new(v.Domain.Start, v.Domain.End));
        if ((long)(spansU.Length * u.Degree + 1) * (spansV.Length * v.Degree + 1) > FillProofControlLimit)
            throw new ArithmeticException("The inserted cap grid exceeds the regularity proof control limit.");

        var cornerNormals = new RoundedVector3d?[4];
        for (var corner = 0; corner < cornerNormals.Length; corner++)
            cornerNormals[corner] = ReadExactFillCorner(surface, corner, u.ControlCount, v.ControlCount);
        var tiles = new OffsetPolynomialVector[spansU.Length * spansV.Length];
        var work = 20_000_000L;
        var width = u.Degree + 1;
        var height = v.Degree + 1;
        for (var i = 0; i < spansU.Length; i++)
        for (var j = 0; j < spansV.Length; j++)
        {
            var du = (width - 1) * height;
            var dv = width * (height - 1);
            var count = width * height;
            SpendFillWork(ref work, 6L * (du * dv + (du + dv) * count) + 12L * u.Degree * v.Degree * count +
                6L * u.Degree * (2 * v.Degree + 1) * dv + 6L * v.Degree * (2 * u.Degree + 1) * du);
            var (intervalU, spanU) = spansU[i];
            var (intervalV, spanV) = spansV[j];
            var controlNet = ExtractHomogeneousDistanceControls(surface, new(intervalU, intervalV), spanU, spanV, default);
            if (Array.Exists(controlNet, c => !c.Weight.IsFinite || c.Weight.Low <= 0))
                return false;
            var normal = OffsetPolynomialPatch.Read(controlNet, u.Degree, v.Degree, rational: true).ReadReducedNormal();
            if (!normal.X.Bounds.IsFinite || !normal.Y.Bounds.IsFinite || !normal.Z.Bounds.IsFinite)
                throw new ArithmeticException("The regularity proof has nonfinite Bernstein coefficients.");
            var original = 0;
            var zeros = 0;
            for (var corner = 0; corner < 4; corner++)
            {
                if (i != ((corner & 1) == 0 ? 0 : spansU.Length - 1) ||
                    j != ((corner & 2) == 0 ? 0 : spansV.Length - 1))
                    continue;
                original |= 1 << corner;
                if (cornerNormals[corner] is not { } exact)
                    continue;
                normal.X.IntersectCorner(corner, exact.X);
                normal.Y.IntersectCorner(corner, exact.Y);
                normal.Z.IntersectCorner(corner, exact.Z);
                if (exact == default)
                    zeros |= 1 << corner;
            }
            if (!ProveFillNormal(normal, zeros, original, ref work))
                return false;
            tiles[i * spansV.Length + j] = normal;
        }
        for (var i = 0; i < spansU.Length; i++)
        for (var j = 0; j < spansV.Length; j++)
        {
            var index = i * spansV.Length + j;
            if (i + 1 < spansU.Length && !ProveFillSeam(tiles[index], tiles[index + spansV.Length], true, ref work))
                return false;
            if (j + 1 < spansV.Length && !ProveFillSeam(tiles[index], tiles[index + 1], false, ref work))
                return false;
        }
        return true;
    }

    private static bool ProveFillNormal(OffsetPolynomialVector normal, int zeros, int original, ref long work)
    {
        var pending = new Stack<FillNormalCell>();
        pending.Push(new(normal, zeros, original, 0, 0, 0));
        while (pending.TryPop(out var cell))
        {
            var (current, allowed, originalCorners, splitsU, splitsV, depth) = cell;
            var p = current.X;
            SpendFillWork(ref work, 3 * (p.FillSplitCost(true) + p.FillSplitCost(false)) + 10 * p.FillCount);
            var direction = FillMidpoint(current.AtMiddle());
            if (!direction.IsFinite || direction == default)
                return false;
            if (current.Dot(direction).IsPositiveApartFrom(allowed) || p.HasStrictFillSign(allowed) ||
                current.Y.HasStrictFillSign(allowed) || current.Z.HasStrictFillSign(allowed) ||
                HasEqualAngleFillSeparation(current, allowed))
                continue;

            if (depth >= (originalCorners == 0 ? FillProofDepth : FillCornerProofDepth))
                return false;
            var alongU = originalCorners != 0 && depth >= FillProofDepth && splitsU != splitsV
                ? splitsU < splitsV
                : FillVariation(current, true) >= FillVariation(current, false);
            SpendFillWork(ref work, 3 * p.FillSplitCost(alongU));
            var (before, after) = current.Split(alongU);
            var lower = alongU ? 0b0101 : 0b0011;
            var upper = 0b1111 ^ lower;
            pending.Push(Child(after, upper));
            pending.Push(Child(before, lower));

            FillNormalCell Child(OffsetPolynomialVector value, int mask)
            {
                var retained = originalCorners & mask;
                var next = originalCorners != 0 && retained == 0
                    ? Math.Min(depth + 1, FillProofDepth - FillCornerNeighborDepth)
                    : depth + 1;
                return new(value, allowed & mask, retained, splitsU + (alongU ? 1 : 0), splitsV + (alongU ? 0 : 1), next);
            }
        }
        return true;
    }

    private static bool HasEqualAngleFillSeparation(OffsetPolynomialVector normal, int allowed)
    {
        Span<Vector3d> corners = stackalloc Vector3d[4];
        for (var i = 0; i < corners.Length; i++)
        {
            var upperU = (i & 1) != 0;
            var upperV = (i & 2) != 0;
            var bound = new RoundedVector3d(normal.X.AtCorner(upperU, upperV),
                normal.Y.AtCorner(upperU, upperV), normal.Z.AtCorner(upperU, upperV));
            FillMidpoint(bound).TryNormalizeDirection(out corners[i]);
        }
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % 4];
            var c = corners[(i + 2) % 4];
            var side = a.Dot(b.Cross(c));
            if (side == 0)
                continue;
            var direction = a.Cross(b).Add(b.Cross(c)).Add(c.Cross(a)).Scale(Math.CopySign(1, side));
            if (direction.TryNormalizeDirection(out var unit) && normal.Dot(unit).IsPositiveApartFrom(allowed))
                return true;
        }
        return false;
    }

    private static double FillVariation(OffsetPolynomialVector normal, bool alongU) =>
        Math.Max(normal.X.FillVariation(alongU), Math.Max(normal.Y.FillVariation(alongU), normal.Z.FillVariation(alongU)));

    private static bool ProveFillSeam(OffsetPolynomialVector a, OffsetPolynomialVector b, bool alongU, ref long work)
    {
        var end = a.Edge(alongU, true);
        var start = b.Edge(alongU, false);
        SpendFillWork(ref work, 3L * end.X.FillCount * start.X.FillCount);
        var pending = new Stack<(OffsetPolynomial Polynomial, int Depth)>();
        pending.Push((end.Dot(start), 0));
        while (pending.TryPop(out var cell))
        {
            var (polynomial, depth) = cell;
            var bounds = polynomial.Bounds;
            if (bounds.IsFinite && bounds.Low > 0)
                continue;
            if (!bounds.IsFinite || bounds.High <= 0 || depth == FillProofDepth)
                return false;
            SpendFillWork(ref work, polynomial.FillSplitCost(!alongU));
            var (before, after) = polynomial.Split(!alongU);
            pending.Push((after, depth + 1));
            pending.Push((before, depth + 1));
        }
        return true;
    }

    private static void SpendFillWork(ref long work, long cost)
    {
        work -= cost;
        if (work < 0)
            throw new ArithmeticException("The cap exceeds the bounded regularity proof work.");
    }

    private static double FillMidpoint(Interval value) => .5 * value.Low + .5 * value.High;

    private static Vector3d FillMidpoint(RoundedVector3d value) => new(FillMidpoint(value.X), FillMidpoint(value.Y), FillMidpoint(value.Z));

    private static RoundedVector3d? ReadExactFillCorner(HomogeneousBSplineSurface surface, int corner, int countU, int countV)
    {
        var highU = (corner & 1) != 0;
        var highV = (corner & 2) != 0;
        var index = (highU ? countU - 1 : 0) * countV + (highV ? countV - 1 : 0);
        var controls = surface.ControlPoints;
        var point = controls[index];
        var a = ExactTangent(point, controls[index + (highU ? -countV : countV)]);
        var b = ExactTangent(point, controls[index + (highV ? -1 : 1)]);
        var factor = surface.DegreeU * surface.DegreeV * (highU != highV ? -1 : 1);
        var x = CrossComponent(a[1], b[2], a[2], b[1]);
        var y = CrossComponent(a[2], b[0], a[0], b[2]);
        var z = CrossComponent(a[0], b[1], a[1], b[0]);
        return x is { } bx && y is { } by && z is { } bz ? new RoundedVector3d(bx, by, bz) : null;

        Interval? CrossComponent(double[]? ax, double[]? by, double[]? ay, double[]? bx)
        {
            var first = Product(ax, by);
            var second = Product(ay, bx);
            if (first is null || second is null)
                return null;
            Interval sum = default;
            foreach (var term in FloatingPointExpansion.Subtract(first, second))
                sum = sum.TightAdd(term);
            var bound = sum.TightDivide(point.Weight).TightMultiply(factor);
            return bound.IsFinite ? bound : null;
        }

        static double[]?[] ExactTangent(HomogeneousPoint3d c, HomogeneousPoint3d next)
        {
            return [Component(next.Numerator.X, c.Numerator.X), Component(next.Numerator.Y, c.Numerator.Y),
                Component(next.Numerator.Z, c.Numerator.Z)];

            double[]? Component(double neighbor, double center) =>
                FloatingPointExpansion.TryProduct(c.Weight, neighbor, out var first) &&
                FloatingPointExpansion.TryProduct(next.Weight, center, out var second)
                    ? FloatingPointExpansion.Subtract(first, second)
                    : null;
        }

        static double[]? Product(double[]? a, double[]? b)
        {
            if (a is null || b is null || !Array.TrueForAll(a, double.IsFinite) || !Array.TrueForAll(b, double.IsFinite))
                return null;
            double[] result = [];
            foreach (var term in b)
            {
                if (term == 0)
                    continue;
                if (!FloatingPointExpansion.TryScale(a, term, out var scaled))
                    return null;
                result = FloatingPointExpansion.Add(result, scaled);
                if (!Array.TrueForAll(result, double.IsFinite))
                    return null;
            }
            return result;
        }
    }

    private readonly record struct FillNormalCell(OffsetPolynomialVector Normal, int Zeros, int Original,
        int SplitsU, int SplitsV, int Depth);

    private sealed partial class OffsetPolynomial
    {
        internal int FillCount => Coefficients.Length;

        internal int FillSplitCost(bool alongU) => Coefficients.Length * ((alongU ? DegreeU : DegreeV) + 1);

        internal void IntersectCorner(int corner, Interval exact)
        {
            var index = ((corner & 1) != 0 ? DegreeU * (DegreeV + 1) : 0) + ((corner & 2) != 0 ? DegreeV : 0);
            var current = Coefficients[index].Value;
            var bound = new Interval(Math.Max(current.Low, exact.Low), Math.Min(current.High, exact.High));
            if (!bound.IsFinite)
                throw new ArithmeticException("The exact and interval cap corner normals disagree.");
            SetCoefficient(index, new(bound));
        }

        internal bool HasStrictFillSign(int allowed) => IsPositiveApartFrom(allowed) || Scale(-1).IsPositiveApartFrom(allowed);

        internal bool IsPositiveApartFrom(int allowed)
        {
            foreach (var item in Coefficients)
                if (!item.Value.IsFinite || item.Value.Low < 0)
                    return false;
            for (var i = 0; i < 4; i++)
            {
                var value = AtCorner((i & 1) != 0, (i & 2) != 0);
                if (!(value.Low > 0 || (allowed & (1 << i)) != 0 && value == default))
                    return false;
            }
            // A strict coefficient on each edge rules out an entire zero edge.
            return HasPositiveEdge(true, false) && HasPositiveEdge(true, true) &&
                HasPositiveEdge(false, false) && HasPositiveEdge(false, true);
        }

        private bool HasPositiveEdge(bool alongU, bool upper)
        {
            var degree = alongU ? DegreeV : DegreeU;
            var stride = alongU ? 1 : DegreeV + 1;
            var start = upper ? (alongU ? DegreeU * (DegreeV + 1) : DegreeV) : 0;
            for (var i = 0; i <= degree; i++)
                if (Coefficients[start + i * stride].Value.Low > 0)
                    return true;
            return false;
        }

        internal double FillVariation(bool alongU)
        {
            var variation = 0d;
            var stride = alongU ? DegreeV + 1 : 1;
            var countU = DegreeU + (alongU ? 0 : 1);
            var countV = DegreeV + (alongU ? 1 : 0);
            for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                var k = i * (DegreeV + 1) + j;
                var a = FillMidpoint(Coefficients[k].Value);
                var b = FillMidpoint(Coefficients[k + stride].Value);
                variation = Math.Max(variation, Math.Abs(a - b));
            }
            return variation;
        }
    }
}
