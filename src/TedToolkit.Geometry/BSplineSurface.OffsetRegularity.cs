// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts certify_regular, RegularityForms, and proved_fold in SolidCore's offset/construction/sheets.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The result of checking a normal offset for an orientation-preserving local chart.</summary>
public enum SurfaceOffsetRegularity
{
    /// <summary>The certificate could not settle the sign throughout the rectangle or prove a fold.</summary>
    Unproven,
    /// <summary>The orientation-preserving regularity condition holds throughout the rectangle.</summary>
    Regular,
    /// <summary>A point with a strictly negative offset determinant was proved.</summary>
    Fold,
}

/// <summary>Reports the regularity certificate and any fold witness.</summary>
/// <param name="Status">The result of the certificate.</param>
/// <param name="FoldParameters">A proved fold location in the spline chart, when available.</param>
/// <param name="EstimatedOffsetLimit">The smallest curvature radius found on the displaced side when a fold is proved.</param>
public readonly record struct SurfaceOffsetRegularityResult(SurfaceOffsetRegularity Status,
    Point2d? FoldParameters = null, double? EstimatedOffsetLimit = null);

public sealed partial class BSplineSurface
{
    /// <summary>Checks a normal offset for the positive determinant condition over a whole parameter rectangle.</summary>
    /// <param name="distance">The finite signed offset distance along the U-by-V normal.</param>
    /// <param name="domain">The search rectangle, or the active surface rectangle.</param>
    /// <param name="cancellationToken">Cancels patch construction, subdivision and fold sizing.</param>
    /// <returns>The result of the determinant certificate and the fold location and sampled offset limit when proved.</returns>
    /// <remarks>The test checks the one-sided regularity condition on each knot cell. It covers local orientation and
    /// leaves global self-intersection and the joining of adjacent offset sheets to the caller. Degenerate normals,
    /// collapse and numerical ambiguity can produce <see cref="SurfaceOffsetRegularity.Unproven"/>.
    /// A zero-area rectangle contains no cells and returns <see cref="SurfaceOffsetRegularity.Regular"/>.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or rectangle is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public SurfaceOffsetRegularityResult CheckOffsetRegularity(double distance, Bounds2d? domain = null,
        CancellationToken cancellationToken = default) =>
        EvaluateOffsetRegularity(distance, domain, requirePositiveFactors: false, cancellationToken);

    internal bool CertifyUnfoldedOffset(double distance, CancellationToken cancellationToken) =>
        EvaluateOffsetRegularity(distance, null, requirePositiveFactors: true, cancellationToken).Status ==
            SurfaceOffsetRegularity.Regular;

    private SurfaceOffsetRegularityResult EvaluateOffsetRegularity(double distance, Bounds2d? domain,
        bool requirePositiveFactors, CancellationToken cancellationToken)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        cancellationToken.ThrowIfCancellationRequested();
        if (bounds.Width == 0 || bounds.Height == 0)
            return new(SurfaceOffsetRegularity.Regular);

        var rational = _weights.Length > 0;
        var maximumFormDegree = (rational ? 12L : 8L) * Math.Max(DegreeU, DegreeV) - 4;
        if (maximumFormDegree > BernsteinSurfacePolynomial.MaximumDegree)
            return default;
        const int maximumAdditionalPatches = 20_000;
        const int maximumDepth = 24;
        var spansU = ReadSpans(_knotsU, DegreeU, bounds.U);
        var spansV = ReadSpans(_knotsV, DegreeV, bounds.V);
        // Account for every original knot cell as well as the refinement allowance.
        // Stream the original cells to keep their polynomial forms out of the subdivision stack.
        var budget = (long)spansU.Length * spansV.Length + maximumAdditionalPatches;
        var examined = 0L;
        var allRegular = true;
        var pending = new Stack<OffsetRegularityCell>();
        foreach (var (u, spanU) in spansU)
        foreach (var (v, spanV) in spansV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var box = new Bounds2d(u, v);
            var origin = _controlPoints[(spanU - DegreeU) * _countV + spanV - DegreeV];
            var controls = ExtractSectionControls(this, box, spanU, spanV, origin, 1);
            if (!RoundedSplineControl.TryMakeWeightsPositive(controls))
            {
                allRegular = false;
                continue;
            }
            pending.Push(new(box, OffsetRegularityForms.Read(OffsetPolynomialPatch.Read(controls, DegreeU, DegreeV, rational),
                distance, requirePositiveFactors), 0));
            while (pending.TryPop(out var current))
            {
                cancellationToken.ThrowIfCancellationRequested();
                examined++;
                if (current.Forms.IsPositive)
                    continue;
                if (current.Forms.FirstDiagonal.High < 0)
                    return default;
                var middle = current.Bounds.Midpoint;
                var value = current.Forms.AtMiddle();
                if (value.Low < 0 && ProvesOffsetFold(middle, distance))
                {
                    return TryFindOffsetRadius(bounds, distance > 0, cancellationToken, out var site)
                        ? new(SurfaceOffsetRegularity.Fold, middle, site.Radius)
                        : default;
                }
                // The native budget only stops work on a patch that remains uncertified without a proved fold.
                if (examined > budget)
                    return default;
                if (current.Depth >= maximumDepth || !value.IsFinite || current.Forms.AreAllSamplesAmbiguous(value) ||
                    !current.TrySplit(out var first, out var second))
                {
                    allRegular = false;
                    continue;
                }
                // Visit the lower determinant estimate first, so a local fold can close the search early.
                if (first.Forms.AtMiddle().Low < second.Forms.AtMiddle().Low)
                    (first, second) = (second, first);
                pending.Push(first);
                pending.Push(second);
            }
        }
        return allRegular ? new(SurfaceOffsetRegularity.Regular) : default;
    }

    private bool ProvesOffsetFold(Point2d uv, double distance)
    {
        if (!SurfaceCertification.TryReadGapSurfaceJet(this, uv.X, uv.Y, 2, out var jet))
            return false;
        var normal = jet.U.Cross(jet.V);
        var area = normal.Length();
        if (!(area.Low > 0))
            return false;
        var areaSquared = normal.LengthSquared();
        var f = jet.U.Dot(jet.V);
        var l = normal.Dot(jet.UU);
        var m = normal.Dot(jet.UV);
        var n = normal.Dot(jet.VV);
        var h = jet.U.LengthSquared() * n + jet.V.LengthSquared() * l - 2 * f * m;
        var k = l * n - m.Square();
        var d = (Interval)distance;
        var determinant = areaSquared.Square() - d * area * h + d.Square() * k;
        return determinant.IsFinite && determinant.High < 0;
    }

    private readonly record struct OffsetRegularityCell(Bounds2d Bounds, OffsetRegularityForms Forms, int Depth)
    {
        internal bool TrySplit(out OffsetRegularityCell first, out OffsetRegularityCell second)
        {
            first = second = default;
            var alongU = Depth % 2 == 0;
            var along = alongU ? Bounds.U : Bounds.V;
            var middle = along.Midpoint;
            if (!(middle > along.Min && middle < along.Max))
                return false;
            var (a, b) = Forms.Split(alongU);
            var before = new ParameterInterval(along.Min, middle);
            var after = new ParameterInterval(middle, along.Max);
            first = new(alongU ? new(before, Bounds.V) : new(Bounds.U, before), a, Depth + 1);
            second = new(alongU ? new(after, Bounds.V) : new(Bounds.U, after), b, Depth + 1);
            return true;
        }
    }

    private sealed record OffsetRegularityForms(OffsetPolynomial Q0, OffsetPolynomial Q1, OffsetPolynomial NormalSquared,
        OffsetPolynomial? MetricU = null, OffsetPolynomial? SignedBendU = null)
    {
        internal bool IsPositive
        {
            get
            {
                var squared = NormalSquared.Bounds;
                return squared.Low > 0 && ReadDeterminant(Q0.Bounds, Q1.Bounds, squared).Low > 0 && FirstDiagonal.Low > 0;
            }
        }

        // With positive weights the first diagonal of I - d II has the sign of
        // |N'| (U' · U') - d W² (N' · U''), after removing the positive denominator.
        internal Interval FirstDiagonal
        {
            get
            {
                if (MetricU is not { } metric || SignedBendU is not { } bend)
                    return (Interval)1;
                var opposite = ReadDeterminant(bend.Bounds, metric.Bounds, NormalSquared.Bounds);
                return new(-opposite.High, -opposite.Low);
            }
        }

        internal static OffsetRegularityForms Read(OffsetPolynomialPatch patch, double distance, bool requirePositiveFactors)
        {
            var (u, v, normal) = patch.ReadTangents();
            var squared = normal.Dot(normal);
            if (distance == 0)
                return new(squared, OffsetPolynomial.Constant(0), squared);

            var l = Second(true, true);
            var m = Second(true, false);
            var n = Second(false, false);
            var e = u.Dot(u);
            var h = e.Multiply(n).Add(v.Dot(v).Multiply(l), 1).Add(u.Dot(v).Multiply(m), -2);
            var k = l.Multiply(n).Add(m.Multiply(m), -1);
            var bend = l.Scale(distance);
            if (patch.Weight is { } weight)
            {
                var weightSquared = weight.Multiply(weight);
                k = k.Multiply(weightSquared);
                if (requirePositiveFactors)
                    bend = bend.Multiply(weightSquared);
            }
            // Q = |N'|^4 - d |N'| H' + d² w² K'. The removed factor w^4 is positive.
            return new(squared.Multiply(squared).Add(k, ((Interval)distance).Square()), h.Scale(distance), squared,
                requirePositiveFactors ? e : null, requirePositiveFactors ? bend : null);

            OffsetPolynomial Second(bool firstU, bool secondU)
            {
                var partial = patch.Numerator.Differentiate(firstU).Differentiate(secondU);
                if (patch.Weight is { } basisWeight)
                {
                    var mixedWeight = basisWeight.Differentiate(firstU).Differentiate(secondU);
                    partial = partial.Multiply(basisWeight).Subtract(patch.Numerator.Multiply(mixedWeight));
                }
                return partial.Dot(normal);
            }
        }

        internal Interval AtMiddle() => ReadDeterminant(Q0.AtMiddle(), Q1.AtMiddle(), NormalSquared.AtMiddle());

        internal bool AreAllSamplesAmbiguous(Interval middle)
        {
            // Splitting cannot shrink coefficient uncertainty at a fixed point. An entirely ambiguous
            // stencil (for example an exact collapse) leaves this box unresolved.
            return StraddlesZero(middle) && StraddlesZero(AtCorner(false, false)) &&
                StraddlesZero(AtCorner(false, true)) && StraddlesZero(AtCorner(true, false)) && StraddlesZero(AtCorner(true, true));

            Interval AtCorner(bool u, bool v) => ReadDeterminant(Q0.AtCorner(u, v), Q1.AtCorner(u, v), NormalSquared.AtCorner(u, v));
            static bool StraddlesZero(Interval value) => value.Low <= 0 && value.High >= 0;
        }

        internal (OffsetRegularityForms Before, OffsetRegularityForms After) Split(bool alongU)
        {
            var (a, b) = Q0.Split(alongU);
            var (c, d) = Q1.Split(alongU);
            var (e, f) = NormalSquared.Split(alongU);
            if (MetricU is not { } metric || SignedBendU is not { } bend)
                return (new(a, c, e), new(b, d, f));
            var (g, h) = metric.Split(alongU);
            var (i, j) = bend.Split(alongU);
            return (new(a, c, e, g, i), new(b, d, f, h, j));
        }

        private static Interval ReadDeterminant(Interval q0, Interval q1, Interval squared)
        {
            if (!(squared.High >= 0 && squared.IsFinite))
                return new(double.NegativeInfinity, double.PositiveInfinity);
            var length = Interval.Outward(Math.Sqrt(Math.Max(0, squared.Low)), Math.Sqrt(squared.High));
            return q0.TightSubtract(length.TightMultiply(q1));
        }
    }
}
