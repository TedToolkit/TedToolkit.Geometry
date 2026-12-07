// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts round_jets and standard_form_across in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal static partial class SetbackCorner
{
    internal static SetbackEndSection ReadEndSection(SetbackRound round, int order)
    {
        if (order is not (1 or 2))
            throw new ArgumentOutOfRangeException(nameof(order));
        var surface = round.Along switch
        {
            SurfaceParameterAxis.U => round.Surface,
            SurfaceParameterAxis.V => round.Surface.SwapUV(),
            _ => throw new ArgumentOutOfRangeException(nameof(round), "The rails run along U or V."),
        };
        var domain = surface.ActiveSurfaceBounds;
        var parameter = round.End;
        var tolerance = 1e-12 * (1 + domain.U.Length + Math.Abs(parameter));
        var valid = round.CornerAbove
            ? parameter > domain.U.Min + tolerance && parameter <= domain.U.Max + tolerance
            : parameter >= domain.U.Min - tolerance && parameter < domain.U.Max - tolerance;
        if (!valid)
            throw new ArgumentException("The end section lies outside its rails' interval.", nameof(round));
        if (surface.ControlPointCountV != surface.DegreeV + 1)
            throw new ArgumentException("A round must be one Bézier span across its rails.", nameof(round));

        var interval = ReadAdjacentSpan(surface, parameter, tolerance, round.CornerAbove);
        var span = surface.Extract(new(interval, domain.V));
        var degree = span.DegreeV;
        var columns = degree + 1;
        var position = new HomogeneousPoint3d[columns];
        var first = new HomogeneousPoint3d[columns];
        var second = new HomogeneousPoint3d[columns];
        var row = round.CornerAbove ? span.DegreeU : 0;
        var step = round.CornerAbove ? -1 : 1;
        var rate = span.DegreeU / interval.Length;
        for (var j = 0; j < columns; j++)
        {
            var a = Control(row, j);
            var b = Control(row + step, j);
            position[j] = a;
            first[j] = Add(b, a, -1, step * rate);
            if (order == 2 && span.DegreeU >= 2)
                second[j] = Add(Add(Control(row + 2 * step, j), b, -2), a, 1,
                    rate * (span.DegreeU - 1) / interval.Length);
        }

        NormalizeAcross(position, first, second);
        NormalizeAlong(position, first, second);
        var knots = BernsteinPolynomial.UnitKnots(columns);
        return new(new(degree, position, knots), new(degree, first, knots),
            order == 2 ? new(degree, second, knots) : null);

        HomogeneousPoint3d Control(int i, int j)
        {
            var index = i * columns + j;
            return HomogeneousPoint3d.FromCartesian(span.ControlPoints[index], span.Weights.IsEmpty ? 1 : span.Weights[index]);
        }
    }

    private static ParameterInterval ReadAdjacentSpan(BSplineSurface surface, double parameter, double tolerance, bool cornerAbove)
    {
        var knots = surface.KnotsU[surface.DegreeU..(surface.ControlPointCountU + 1)];
        foreach (var knot in knots)
            if (Math.Abs(knot - parameter) <= tolerance)
            {
                parameter = knot;
                break;
            }

        var other = cornerAbove ? knots[0] : knots[^1];
        foreach (var knot in knots)
        {
            if (cornerAbove && knot < parameter)
                other = knot;
            if (!cornerAbove && knot > parameter)
            {
                other = knot;
                break;
            }
        }
        var interval = new ParameterInterval(parameter, other);
        if (!(interval.Length > 0))
            throw new ArgumentException("The end section has no adjacent active span.", nameof(parameter));
        return interval;
    }

    private static void NormalizeAcross(Span<HomogeneousPoint3d> position, Span<HomogeneousPoint3d> first,
        Span<HomogeneousPoint3d> second)
    {
        var startWeight = position[0].Weight;
        var endWeight = position[^1].Weight;
        var startRate = first[0].Weight / startWeight;
        var endRate = first[^1].Weight / endWeight;
        var startAcceleration = second[0].Weight / startWeight - startRate * startRate;
        var endAcceleration = second[^1].Weight / endWeight - endRate * endRate;
        for (var j = 0; j < position.Length; j++)
        {
            // The column multiplier gives equal rail weights by a Möbius change
            // of parameter. Dividing by that common weight makes both rails unit.
            var fraction = (double)j / (position.Length - 1);
            var factor = Math.Pow(startWeight / endWeight, fraction) / startWeight;
            var logRate = (fraction - 1) * startRate - fraction * endRate;
            var logAcceleration = (fraction - 1) * startAcceleration - fraction * endAcceleration;
            second[j] = Add(Add(second[j], first[j], 2 * logRate), position[j],
                logAcceleration + logRate * logRate, factor);
            first[j] = Add(first[j], position[j], logRate, factor);
            position[j] = Scale(position[j], factor);
        }
    }

    private static void NormalizeAlong(ReadOnlySpan<HomogeneousPoint3d> position, Span<HomogeneousPoint3d> first,
        Span<HomogeneousPoint3d> second)
    {
        var speed = 0d;
        var acceleration = 0d;
        for (var j = 0; j < position.Length; j += position.Length - 1)
        {
            var w = position[j].Weight;
            var point = position[j].Numerator.Divide(w);
            var velocity = first[j].Numerator.Subtract(point.Scale(first[j].Weight)).Divide(w);
            var derivative = second[j].Numerator.Subtract(point.Scale(second[j].Weight))
                .Subtract(velocity.Scale(2 * first[j].Weight)).Divide(w);
            var length = velocity.Length;
            if (!(length > 0 && double.IsFinite(length)))
                throw new ArgumentException("A round's rails must move along the round at its end.");
            speed += .5 * length;
            acceleration += .5 * velocity.Dot(derivative) / length;
        }
        var scale = 1 / speed;
        var secondScale = -acceleration * scale * scale * scale;
        for (var j = 0; j < position.Length; j++)
        {
            second[j] = Add(Scale(second[j], scale * scale), first[j], secondScale);
            first[j] = Scale(first[j], scale);
        }
    }

    private static HomogeneousPoint3d Scale(HomogeneousPoint3d value, double scale) =>
        new(value.Numerator.Scale(scale), value.Weight * scale);

    private static HomogeneousPoint3d Add(HomogeneousPoint3d a, HomogeneousPoint3d b, double factor, double scale = 1) =>
        new(a.Numerator.Add(b.Numerator.Scale(factor)).Scale(scale), (a.Weight + b.Weight * factor) * scale);
}
