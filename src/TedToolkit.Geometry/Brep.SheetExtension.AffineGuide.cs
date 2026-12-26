// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim_extend/curved.rs::offset_by_pieces and its authored line fixture.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // A rectangular trim can acquire the support's simple knots when the
    // original edge was a single line. Its 17 fit stations belong to the
    // original interval. Keep genuine joints and nonuniform parameter clocks.
    internal static BSplineCurve ReadMovedSheetGuide(BSplineCurve guide, double tolerance)
    {
        var degree = guide.Degree;
        var net = guide.ControlPoints;
        var knots = guide.Knots;
        var lo = guide.DomainStart;
        var hi = guide.DomainEnd;
        var width = hi - lo;
        if (!guide.IsClamped || degree == 1 || net.Length == degree + 1 ||
            !(width > 0 && double.IsFinite(width)) || !(tolerance > 0 && double.IsFinite(tolerance)))
            return guide;
        var weights = guide.Weights;
        if (!weights.IsEmpty && (!(weights[0] > 0) || weights.IndexOfAnyExcept(weights[0]) >= 0))
            return guide;
        for (var i = degree + 1; i < net.Length; i++)
            if (!(lo < knots[i] && knots[i] < hi) || knots[i] == knots[i + degree - 1])
                return guide;

        var start = net[0];
        var end = net[^1];
        if (start == end)
            return guide;

        // Linear precision of the basis: the complete control net must agree
        // with the chord at the knot averages. Bound floating-point work in
        // the clock, trim extraction and evaluation by displacement per axis,
        // never by the distance to the world origin or an offset sampling grid.
        var roundoff = CertifiedGeometry.Gamma(8 * degree + 8);
        var previous = 0d;
        for (var i = 1; i < net.Length - 1; i++)
        {
            var fraction = (guide.GetGrevilleAbscissa(i) - lo) / width;
            var p = net[i];
            if (!(previous < fraction && fraction < 1) ||
                !Agrees(p.X, start.X, end.X, fraction) || !Agrees(p.Y, start.Y, end.Y, fraction) ||
                !Agrees(p.Z, start.Z, end.Z, fraction))
                return guide;
            previous = fraction;
        }
        return new(1, [start, end], [lo, lo, hi, hi]);

        bool Agrees(double current, double a, double b, double fraction)
        {
            if (a == b)
                return current == a;
            var travel = b - a;
            var allowance = Math.Min(roundoff * Math.Abs(travel), .01 * tolerance);
            return double.IsFinite(travel) && Math.Abs((current - a) - travel * fraction) <= allowance;
        }
    }
}
