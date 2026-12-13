// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts EaseRamp, ease_surface and ease_nets in SolidCore's blend/blend_setback.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Specifies a C2 transition between round sections in the parameter along their rails.</summary>
/// <param name="From">The parameter where the original section has full weight.</param>
/// <param name="To">The parameter where the target section first has full weight. Full weight continues beyond this end.</param>
public readonly record struct RoundEaseRamp(double From, double To);

/// <summary>Two round ease ramps demand incompatible target weights over one rail span.</summary>
/// <param name="Span">The first conflicting span in the source rail parameter.</param>
/// <param name="IncludesFullTargetWeight">Whether an active ramp conflicts with the full-weight side of another ramp.</param>
public readonly record struct RoundEaseRampOverlap(ParameterInterval Span, bool IncludesFullTargetWeight);

public static partial class ExactRoundBuilder
{
    /// <summary>Builds the exact spline that eases between two round surfaces in homogeneous coordinates.</summary>
    /// <param name="source">The round's original spline form.</param>
    /// <param name="target">The target section swept over the same interval along the rails.</param>
    /// <param name="along">The surface parameter that runs along the rails in both forms.</param>
    /// <param name="ramps">The nonconflicting transitions between original and target sections.</param>
    /// <returns>A spline in the source chart with a quintic transition law along the rails.</returns>
    /// <remarks>The target is aligned with the source across the rails. Each transition agrees
    /// with the corresponding form through second order at its ends. An empty ramp sequence
    /// gives the original surface in the common elevated basis.</remarks>
    /// <exception cref="ArgumentNullException">A source or target form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rail axis is invalid or a ramp has nonfinite, coincident, or out-of-domain ends.</exception>
    /// <exception cref="ArgumentException">The rail domains or spline bases are incompatible, or the ramps conflict.</exception>
    /// <exception cref="ArithmeticException">The result requires a nonfinite control or a weight at or below the kernel floor.</exception>
    public static BSplineSurface CreateEasedRound(BSplineSurface source, BSplineSurface target, SurfaceParameterAxis along,
        ReadOnlySpan<RoundEaseRamp> ramps)
    {
        if (TryCreateEasedRoundWithRefusal(source, target, along, ramps, out var result, out var overlap))
            return result;
        var message = overlap is { IncludesFullTargetWeight: true }
            ? "An ease ramp overlaps a region at full target weight."
            : "Two ease ramps overlap on the same span.";
        throw new ArgumentException(message, nameof(ramps));
    }

    /// <summary>Builds the eased round spline or reports the first span where two ramps conflict.</summary>
    /// <param name="source">The round's original spline form.</param>
    /// <param name="target">The target section swept over the same interval along the rails.</param>
    /// <param name="along">The surface parameter that runs along the rails in both forms.</param>
    /// <param name="ramps">Transitions between original and target sections.</param>
    /// <param name="result">The spline in the source chart on success.</param>
    /// <param name="overlap">The conflicting span and its cause on refusal.</param>
    /// <returns>True when the transitions produce the eased spline.</returns>
    /// <exception cref="ArgumentNullException">A source or target form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rail axis is invalid or a ramp has nonfinite, coincident, or out-of-domain ends.</exception>
    /// <exception cref="ArgumentException">The rail domains or spline bases are incompatible.</exception>
    /// <exception cref="ArithmeticException">The result requires a nonfinite control or a weight at or below the kernel floor.</exception>
    public static bool TryCreateEasedRoundWithRefusal(BSplineSurface source, BSplineSurface target, SurfaceParameterAxis along,
        ReadOnlySpan<RoundEaseRamp> ramps, [NotNullWhen(true)] out BSplineSurface? result, out RoundEaseRampOverlap? overlap)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(target);
        if (along is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(along));
        result = along == SurfaceParameterAxis.V
            ? EaseAlongU(source.SwapUV(), target.SwapUV(), ramps, out overlap)?.SwapUV()
            : EaseAlongU(source, target, ramps, out overlap);
        return result is not null;
    }

    private static BSplineSurface ReadPlanarEaseTarget(BSplineSurface sectionSweep)
    {
        // The executive takes SolidCore's G2 Hermite form from net_of_spans in
        // blend/fillet_section/section.rs. The weight scale affects the ease even
        // though it leaves the target's Cartesian shape unchanged.
        var cubic = sectionSweep.ElevateDegreeU(3);
        var weights = cubic.Weights.ToArray();
        var scale = 1 / Math.Sqrt(weights.Min() * weights.Max());
        for (var i = 0; i < weights.Length; i++)
            weights[i] *= scale;
        return new(cubic.DegreeU, cubic.DegreeV, cubic.ControlPoints, cubic.KnotsU, cubic.KnotsV, weights);
    }

    private static BSplineSurface? EaseAlongU(BSplineSurface source, BSplineSurface target, ReadOnlySpan<RoundEaseRamp> ramps,
        out RoundEaseRampOverlap? overlap)
    {
        overlap = null;
        var domain = source.ActiveSurfaceBounds;
        var other = target.ActiveSurfaceBounds;
        var tolerance = 1e-9 * (1 + domain.U.Length);
        if (Math.Abs(domain.U.Min - other.U.Min) > tolerance || Math.Abs(domain.U.Max - other.U.Max) > tolerance)
            throw new ArgumentException("Both rounds must share the rail parameter interval.", nameof(target));
        target = target.Reparameterize(domain);
        var middle = domain.U.Evaluate(.5);
        var start = source.Evaluate(middle, domain.V.Min);
        var first = target.Evaluate(middle, domain.V.Min);
        var last = target.Evaluate(middle, domain.V.Max);
        if (start.OffsetFrom(last).Length < start.OffsetFrom(first).Length)
            target = target.ReverseV().Reparameterize(domain);

        var u = Math.Max(source.DegreeU, target.DegreeU);
        var v = Math.Max(source.DegreeV, target.DegreeV);
        source = source.ElevateDegreeU(u).ElevateDegreeV(v);
        target = target.ElevateDegreeU(u).ElevateDegreeV(v);
        source = MatchEaseKnots(source, target, tolerance);
        target = MatchEaseKnots(target, source, tolerance);
        foreach (var ramp in ramps)
        {
            if (!double.IsFinite(ramp.From) || !double.IsFinite(ramp.To) || ramp.From == ramp.To)
                throw new ArgumentOutOfRangeException(nameof(ramps), "The start and end of an ease must be finite and distinct.");
            InsertRampEnd(ramp.From);
            InsertRampEnd(ramp.To);
        }

        source = FillEaseSpans(source, tolerance);
        target = FillEaseSpans(target, tolerance);
        if (!SameEaseKnots(source.KnotsU, target.KnotsU, tolerance) || !SameEaseKnots(source.KnotsV, target.KnotsV, tolerance))
            throw new ArgumentException("The two rounds could not be refined to compatible knot vectors.", nameof(target));
        var breaks = source.KnotsU.ToArray().Distinct().ToArray();
        var spans = breaks.Length - 1;
        var width = source.ControlPointCountV;
        if (source.ControlPointCountU != (long)spans * u + 1)
            throw new ArgumentException("The rounds must have a continuous Bézier span partition along their rails.", nameof(source));
        for (var i = 1; i < spans; i++)
            if (source.KnotsU[(i - 1) * u + u + 1] != breaks[i] || source.KnotsU[i * u + u] != breaks[i])
                throw new ArgumentException("Every interior rail knot must have Bézier multiplicity.", nameof(source));

        var a = ReadEaseControls(source);
        var b = ReadEaseControls(target);
        var degree = u + 5;
        var rows = checked(spans * degree + 1);
        var points = new Point3d[checked(rows * width)];
        var weights = new double[points.Length];
        for (var span = 0; span < spans; span++)
        {
            var startParameter = breaks[span];
            var endParameter = breaks[span + 1];
            var law = ReadEaseLaw(ramps, startParameter, endParameter, out var fullWeightConflict);
            if (law is null)
            {
                overlap = new(new(startParameter, endParameter), fullWeightConflict);
                return null;
            }
            for (var m = 0; m <= degree; m++)
            for (var j = 0; j < width; j++)
            {
                var numerator = default(Vector3d);
                var weight = 0d;
                for (var i = Math.Max(0, m - 5); i <= Math.Min(u, m); i++)
                {
                    var index = (span * u + i) * width + j;
                    var l = m - i;
                    var factor = ReadEaseBinomial(u, i) * ReadEaseBinomial(5, l) / ReadEaseBinomial(degree, m);
                    var w = law[l];
                    numerator = numerator.Add(a[index].Numerator.Scale(1 - w).Add(b[index].Numerator.Scale(w)).Scale(factor));
                    weight += factor * ((1 - w) * a[index].Weight + w * b[index].Weight);
                }
                var k = (span * degree + m) * width + j;
                var control = new HomogeneousPoint3d(numerator, weight);
                if (!(weight > 1e-12) || !control.TryGetCartesianPoint(out points[k]))
                    throw new ArithmeticException("An eased round requires finite controls and weights above 1e-12.");
                weights[k] = weight;
            }
        }
        var knots = new double[checked(rows + degree + 1)];
        knots.AsSpan(0, degree + 1).Fill(breaks[0]);
        for (var i = 1; i < spans; i++)
            knots.AsSpan(i * degree + 1, degree).Fill(breaks[i]);
        knots.AsSpan(rows).Fill(breaks[^1]);
        return new(degree, v, points, knots, source.KnotsV, source.Weights.IsEmpty && target.Weights.IsEmpty ? [] : weights);

        void InsertRampEnd(double parameter)
        {
            if (parameter < domain.U.Min - tolerance || parameter > domain.U.Max + tolerance)
                throw new ArgumentOutOfRangeException(nameof(ramps), "A ramp end lies outside the rail parameter interval.");
            if (parameter > domain.U.Min + tolerance && parameter < domain.U.Max - tolerance)
            {
                source = RaiseEaseKnot(source, true, parameter, u, tolerance);
                target = RaiseEaseKnot(target, true, parameter, u, tolerance);
            }
        }
    }

    private static BSplineSurface MatchEaseKnots(BSplineSurface surface, BSplineSurface guide, double tolerance)
    {
        RaiseInteriorKnots(guide.KnotsU, guide.DegreeU, true);
        RaiseInteriorKnots(guide.KnotsV, guide.DegreeV, false);
        return surface;

        void RaiseInteriorKnots(ReadOnlySpan<double> knots, int degree, bool alongU)
        {
            var end = knots.Length - degree - 1;
            for (var i = degree + 1; i < end;)
            {
                var j = i + 1;
                while (j < end && knots[j] == knots[i])
                    j++;
                surface = RaiseEaseKnot(surface, alongU, knots[i], j - i, tolerance);
                i = j;
            }
        }
    }

    private static BSplineSurface FillEaseSpans(BSplineSurface surface, double tolerance)
    {
        var knots = surface.KnotsU.ToArray();
        var degree = surface.DegreeU;
        for (var i = degree + 1; i < knots.Length - degree - 1; i++)
            if (knots[i] != knots[i - 1])
                surface = RaiseEaseKnot(surface, true, knots[i], degree, tolerance);
        return surface;
    }

    private static BSplineSurface RaiseEaseKnot(BSplineSurface surface, bool alongU, double knot, int degree, double tolerance)
    {
        var knots = alongU ? surface.KnotsU : surface.KnotsV;
        var count = 0;
        var matched = knot;
        foreach (var k in knots)
        {
            if (Math.Abs(k - knot) > tolerance)
                continue;
            count = k == matched ? count + 1 : 1;
            matched = k;
        }
        if (count >= degree)
            return surface;
        return alongU ? surface.InsertKnotU(matched, degree - count) : surface.InsertKnotV(matched, degree - count);
    }

    private static bool SameEaseKnots(ReadOnlySpan<double> first, ReadOnlySpan<double> second, double tolerance)
    {
        if (first.Length != second.Length)
            return false;
        for (var i = 0; i < first.Length; i++)
            if (Math.Abs(first[i] - second[i]) > tolerance || (i > 0 && (first[i] == first[i - 1]) != (second[i] == second[i - 1])))
                return false;
        return true;
    }

    private static HomogeneousPoint3d[] ReadEaseControls(BSplineSurface surface)
    {
        var controls = new HomogeneousPoint3d[surface.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(surface.ControlPoints[i], surface.Weights.IsEmpty ? 1 : surface.Weights[i]);
        return controls;
    }

    private static double[]? ReadEaseLaw(ReadOnlySpan<RoundEaseRamp> ramps, double a, double b, out bool fullWeightConflict)
    {
        fullWeightConflict = false;
        double[]? section = null;
        var complete = false;
        var middle = .5 * (a + b);
        foreach (var ramp in ramps)
        {
            var lo = Math.Min(ramp.From, ramp.To);
            var hi = Math.Max(ramp.From, ramp.To);
            var rising = ramp.From < ramp.To;
            if (middle > lo && middle < hi)
            {
                if (section is not null)
                    return null;
                double[] coefficients = rising ? [0, 0, 0, 1, 1, 1] : [1, 1, 1, 0, 0, 0];
                var end = (b - lo) / (hi - lo);
                var (left, _) = SplitEaseLaw(coefficients, end);
                (_, section) = SplitEaseLaw(left, end > 0 ? (a - lo) / (hi - lo) / end : 0);
            }
            else if (rising ? middle >= hi : middle <= lo)
                complete = true;
        }
        fullWeightConflict = section is not null && complete;
        if (fullWeightConflict)
            return null;
        return section ?? (complete ? [1, 1, 1, 1, 1, 1] : [0, 0, 0, 0, 0, 0]);
    }

    private static (double[] Left, double[] Right) SplitEaseLaw(double[] coefficients, double parameter)
    {
        var work = (double[])coefficients.Clone();
        var left = new double[work.Length];
        var right = new double[work.Length];
        left[0] = work[0];
        right[^1] = work[^1];
        for (var remaining = work.Length - 1; remaining > 0; remaining--)
        {
            for (var i = 0; i < remaining; i++)
                work[i] = (1 - parameter) * work[i] + parameter * work[i + 1];
            left[work.Length - remaining] = work[0];
            right[remaining - 1] = work[remaining - 1];
        }
        return (left, right);
    }

    private static double ReadEaseBinomial(int degree, int index)
    {
        var result = 1d;
        for (var i = 1; i <= index; i++)
            result = result * (degree + i - index) / i;
        return result;
    }
}
