// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts create_bezier_segment_block in SolidCore's curve/curve_cache.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Extracts the nonzero knot spans as exact clamped Bézier curves.</summary>
    /// <param name="interval">The interval to decompose, or the entire active domain when omitted.</param>
    /// <returns>Independent spans in increasing parameter order with the original degree and parameterization.</returns>
    /// <remarks>Each span takes its boundary values and derivatives from inside its interval.
    /// Rational spans retain positive weights and full-multiplicity knots can separate distinct points.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval is outside the active domain or has no finite positive width.</exception>
    /// <exception cref="ArithmeticException">A cut cannot be represented with finite controls and positive weights.</exception>
    public BSplineCurve[] GetBezierSpans(ParameterInterval? interval = null)
    {
        var range = interval ?? new(DomainStart, DomainEnd);
        if (!(DomainStart <= range.Min && range.Max <= DomainEnd && range.Length > 0 && double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var refined = RefinePointQuerySpans(range);
        if (refined._controlPoints.Length == Degree + 1)
            return [refined];
        var result = new List<BSplineCurve>();
        var knots = new double[2 * (Degree + 1)];
        for (var i = Degree; i < refined._controlPoints.Length; i++)
        {
            var start = refined._knots[i];
            var end = refined._knots[i + 1];
            if (start == end)
                continue;
            knots.AsSpan(0, Degree + 1).Fill(start);
            knots.AsSpan(Degree + 1).Fill(end);
            var offset = i - Degree;
            var weights = refined._weights.Length == 0 ? default : refined._weights.AsSpan(offset, Degree + 1);
            result.Add(FromControlNet(Degree, refined._controlPoints.AsSpan(offset, Degree + 1), knots, weights));
        }
        return [.. result];
    }
}
