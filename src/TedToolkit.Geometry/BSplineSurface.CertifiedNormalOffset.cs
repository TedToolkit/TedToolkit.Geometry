// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts certified_offset, offset_knots, and joint_meets in SolidCore's offset/construction/sheets.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int OffsetFitDegree = 3;
    private const int OffsetFitRounds = 14;
    private const int OffsetFitSpans = 2048;

    /// <summary>Fits and certifies a bicubic spline to the normal offset over the full active parameter rectangle.</summary>
    /// <param name="distance">The finite nonzero offset along the U-by-V unit normal.</param>
    /// <param name="tolerance">The finite positive model-space error tolerance.</param>
    /// <param name="approximation">The polynomial bicubic surface in the original UV domain on success.</param>
    /// <param name="errorBound">The certified maximum distance between corresponding parameters on success.</param>
    /// <param name="cancellationToken">Cancels fitting and certification.</param>
    /// <returns>True when the returned surface meets the error tolerance everywhere.</returns>
    /// <remarks>The fit preserves the base's breaks and inserts knots where the pointwise error bound exceeds tolerance.
    /// A crease whose offsets do not meet, an undefined base normal, or exhausted refinement can prevent certification.
    /// To check local regularity separately, call <see cref="CheckOffsetRegularity"/>.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryFitNormalOffset(double distance, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? approximation, out double errorBound,
        CancellationToken cancellationToken = default) =>
        TryFitNormalOffsetOnDomain(distance, tolerance, ActiveSurfaceBounds, out approximation, out errorBound, cancellationToken);

    internal bool TryFitNormalOffsetOnDomain(double distance, double tolerance, Bounds2d domain,
        [NotNullWhen(true)] out BSplineSurface? approximation, out double errorBound,
        CancellationToken cancellationToken = default)
    {
        if (!(double.IsFinite(distance) && distance != 0))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(double.IsFinite(tolerance) && tolerance > 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        approximation = null;
        errorBound = default;

        var rational = _weights.Length != 0;
        var basisDegree = Math.Max(DegreeU, DegreeV);
        var maximumDegree = rational ? 8L * basisDegree + 2 * OffsetFitDegree - 2 :
            4L * basisDegree + 2L * Math.Max(basisDegree, OffsetFitDegree) - 2;
        if (maximumDegree > BernsteinSurfacePolynomial.MaximumDegree)
            return false;
        var baseU = ReadSpans(_knotsU, DegreeU, domain.U);
        var baseV = ReadSpans(_knotsV, DegreeV, domain.V);
        var direction = Math.Sign(distance);
        var magnitude = Math.Abs(distance);
        var allowedJoin = ((Interval)tolerance).Square().TightDivide(((Interval)magnitude).Square().TightMultiply(8));
        if (baseU.Length > OffsetFitSpans || baseV.Length > OffsetFitSpans ||
            !TryOffsetFitKnots(baseU, baseV, alongU: true, allowedJoin, cancellationToken, out var uKnots) ||
            !TryOffsetFitKnots(baseV, baseU, alongU: false, allowedJoin, cancellationToken, out var vKnots))
            return false;

        var offset = new OffsetSurface3d(this, distance);
        for (var round = 0; round < OffsetFitRounds; round++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ku = ExpandOffsetKnots(uKnots);
            var kv = ExpandOffsetKnots(vKnots);
            if (!TryInterpolateOffset(offset, ku, kv, cancellationToken, out var candidate))
                return false;
            var (worst, addU, addV) = ReadOffsetFitError(candidate, direction, magnitude, tolerance, cancellationToken);
            if (worst <= tolerance)
            {
                approximation = candidate;
                errorBound = worst;
                return true;
            }

            var previousCount = uKnots.Count + vKnots.Count;
            foreach (var u in addU)
                uKnots.TryAdd(u, 1);
            foreach (var v in addV)
                vKnots.TryAdd(v, 1);
            if (uKnots.Count + vKnots.Count == previousCount ||
                uKnots.Count - 1 > OffsetFitSpans || vKnots.Count - 1 > OffsetFitSpans)
                return false;
        }
        return false;
    }

    private bool TryOffsetFitKnots((ParameterInterval Interval, int Span)[] along,
        (ParameterInterval Interval, int Span)[] across, bool alongU, Interval allowedJoin, CancellationToken cancellationToken,
        out SortedDictionary<double, int> knots)
    {
        knots = new();
        knots.Add(along[0].Interval.Min, OffsetFitDegree + 1);
        knots.Add(along[^1].Interval.Max, OffsetFitDegree + 1);
        var degree = alongU ? DegreeU : DegreeV;
        var sourceKnots = alongU ? _knotsU : _knotsV;
        for (var i = 1; i < along.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var knot = along[i].Interval.Min;
            var multiplicity = SplineBasis.ReadKnotMultiplicity(sourceKnots, knot);
            var continuity = degree - multiplicity - 1;
            if (continuity < 0)
            {
                if (multiplicity != degree ||
                    !OffsetJointMeets(along[i - 1], along[i], across, alongU, allowedJoin, cancellationToken))
                    return false;
                continuity = 0;
            }
            knots.Add(knot, OffsetFitDegree - Math.Min(continuity, OffsetFitDegree - 1));
        }
        return true;
    }

    private static double[] ExpandOffsetKnots(SortedDictionary<double, int> knots)
    {
        var expanded = new double[knots.Values.Sum()];
        var index = 0;
        foreach (var (knot, count) in knots)
        {
            expanded.AsSpan(index, count).Fill(knot);
            index += count;
        }
        return expanded;
    }

    private static bool TryInterpolateOffset(OffsetSurface3d offset, double[] ku, double[] kv, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BSplineSurface? result)
    {
        result = null;
        var u = ReadSites(ku);
        var v = ReadSites(kv);
        if ((long)u.Length * v.Length > Array.MaxLength)
            return false;
        var points = new Point3d[u.Length * v.Length];
        try
        {
            ForOffsetWork(u.Length, (long)u.Length * v.Length > OffsetPreparationBatchSize, i =>
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var j = 0; j < v.Length; j++)
                    points[i * v.Length + j] = offset.Evaluate(u[i], v[j]);
            }, cancellationToken);
            result = InterpolateGrid(points, u, v, OffsetFitDegree, OffsetFitDegree, ku, kv);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }

        static double[] ReadSites(double[] knots)
        {
            var sites = new double[knots.Length - OffsetFitDegree - 1];
            for (var i = 0; i < sites.Length; i++)
                sites[i] = SplineKnots.Average(knots.AsSpan(i + 1, OffsetFitDegree));
            return sites;
        }
    }

    private bool OffsetJointMeets((ParameterInterval Interval, int Span) before, (ParameterInterval Interval, int Span) after,
        (ParameterInterval Interval, int Span)[] across, bool alongU, Interval allowedSquared, CancellationToken cancellationToken)
    {
        if (!(allowedSquared.Low > 0 && allowedSquared.IsFinite))
            return false;
        foreach (var cross in across)
        {
            var left = ReadJointNormal(before, cross, alongU, upper: true);
            var right = ReadJointNormal(after, cross, alongU, upper: false);
            var work = new Stack<(OffsetPolynomialVector Left, OffsetPolynomialVector Right)>();
            work.Push((left, right));
            var pieces = 0;
            while (work.TryPop(out var piece))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (++pieces > 256)
                    return false;
                var a = piece.Left;
                var b = piece.Right;
                var product = a.Dot(b).Bounds;
                var areaA = a.Dot(a).Bounds;
                var areaB = b.Dot(b).Bounds;
                var angleSquared = a.Cross(b).Bounds.LengthSquared();
                if (product.Low > 0 && areaA.Low > 0 && areaB.Low > 0 &&
                    angleSquared.High <= (allowedSquared * areaA * areaB).Low)
                    continue;
                if (product.High <= 0 || areaA.High <= 0 || areaB.High <= 0 ||
                    angleSquared.Low > (allowedSquared * areaA * areaB).High)
                    return false;
                var (a0, a1) = a.Split(!alongU);
                var (b0, b1) = b.Split(!alongU);
                work.Push((a0, b0));
                work.Push((a1, b1));
            }
        }
        return true;
    }

    private OffsetPolynomialVector ReadJointNormal((ParameterInterval Interval, int Span) along,
        (ParameterInterval Interval, int Span) across, bool alongU, bool upper)
    {
        var (u, v) = alongU ? (along, across) : (across, along);
        var origin = _controlPoints[(u.Span - DegreeU) * _countV + v.Span - DegreeV];
        var controls = ExtractSectionControls(this, new(u.Interval, v.Interval), u.Span, v.Span, origin, 1);
        return OffsetPolynomialPatch.Read(controls, DegreeU, DegreeV, _weights.Length != 0)
            .ReadReducedNormal().Edge(alongU, upper);
    }
}
