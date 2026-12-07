// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts conic_box and conic_difference in heal/stitch/bounds.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class RationalConic2d
{
    internal bool TryEnclose(ParameterInterval range, out RoundedVector3d position)
    {
        position = default;
        if (!TryGetTerms(range, out var terms))
            return false;
        var x = terms.XScale.TightMultiply(A);
        var y = terms.YScale.TightMultiply(Kind is RationalConicKind.Parabola or RationalConicKind.Line ? A : B);
        position = RotateBounds(x.TightAdd(terms.XOffset), y, Origin.X, Origin.Y);
        return position.IsFinite;
    }

    internal bool TryEncloseDifference(RationalConic2d other, ParameterInterval range, out RoundedVector3d difference)
    {
        difference = default;
        if (Kind != other.Kind || _sine != other._sine || _cosine != other._cosine ||
            range.Min < other.DomainStart || range.Max > other.DomainEnd || !TryGetTerms(range, out var terms))
            return false;
        var da = ((Interval)A).TightSubtract(other.A);
        var db = Kind is RationalConicKind.Parabola or RationalConicKind.Line ? da : ((Interval)B).TightSubtract(other.B);
        difference = RotateBounds(terms.XScale.TightMultiply(da), terms.YScale.TightMultiply(db),
            ((Interval)Origin.X).TightSubtract(other.Origin.X), ((Interval)Origin.Y).TightSubtract(other.Origin.Y));
        return difference.IsFinite;
    }

    private RoundedVector3d RotateBounds(Interval x, Interval y, Interval dx, Interval dy) => new(
        x.TightMultiply(_cosine).TightSubtract(y.TightMultiply(_sine)).TightAdd(dx),
        x.TightMultiply(_sine).TightAdd(y.TightMultiply(_cosine)).TightAdd(dy), default);

    private bool TryGetTerms(ParameterInterval range, out ConicTerms terms)
    {
        terms = default;
        if (!(DomainStart <= range.Min && range.Min <= range.Max && range.Max <= DomainEnd))
            return false;
        var t = new Interval(range.Min, range.Max);
        if (Kind == RationalConicKind.Line)
        {
            terms = new(default, 1, t);
            return true;
        }
        if (Kind == RationalConicKind.Parabola)
        {
            terms = new(t.Square(), t.TightMultiply(2), default);
            return true;
        }
        if (Kind == RationalConicKind.Hyperbola)
        {
            var square = t.Square();
            var divisor = ((Interval)1).TightSubtract(square);
            if (!(divisor.Low > 0))
                return false;
            terms = new(((Interval)1).TightAdd(square).TightDivide(divisor), t.TightMultiply(2).TightDivide(divisor), default);
            return true;
        }

        if (t.High <= 1)
        {
            terms = EllipseTerms(t, 1);
            return true;
        }
        var second = EllipseTerms(new Interval(Math.Max(t.Low, 1), t.High).TightSubtract(2), -1);
        if (t.Low > 1)
        {
            terms = second;
            return true;
        }
        var first = EllipseTerms(new(t.Low, 1), 1);
        terms = new(first.XScale.Hull(second.XScale), first.YScale.Hull(second.YScale), default);
        return true;
    }

    private static ConicTerms EllipseTerms(Interval t, double sign)
    {
        var square = t.Square();
        var divisor = ((Interval)1).TightAdd(square);
        var x = ((Interval)1).TightSubtract(square).TightDivide(divisor).TightMultiply(sign);
        var y = t.TightMultiply(2 * sign).TightDivide(divisor);
        // The rational chart lies on the unit circle on both branches.
        return new(new(Math.Max(-1, x.Low), Math.Min(1, x.High)), new(Math.Max(-1, y.Low), Math.Min(1, y.High)), default);
    }

    private readonly record struct ConicTerms(Interval XScale, Interval YScale, Interval XOffset);
}
