// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FootBlend::span_segments and section_size. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>One curved weld span portion in the leader's parameter domain.</summary>
/// <param name="Interval">The ascending leader parameters of the portion.</param>
/// <param name="Ramp">The law of a shaped end, or null for a full-size section.</param>
public readonly record struct WeldBeadParameterZone(ParameterInterval Interval, WeldBeadEndRamp? Ramp);

public sealed partial class WeldBeadStationEvaluator
{
    /// <summary>Plans the end zones of an open weld span by physical length along the joint.</summary>
    /// <param name="span">The portion of the leader where the weld is present.</param>
    /// <param name="firstLeg">The first leg of the whole section.</param>
    /// <param name="secondLeg">The second leg of the whole section.</param>
    /// <param name="sagitta">The signed arc height of the whole section.</param>
    /// <param name="start">The shape at the smaller parameter.</param>
    /// <param name="end">The shape at the larger parameter.</param>
    /// <param name="zones">The ordered pieces, or an empty array on refusal.</param>
    /// <param name="failure">The station, section or span check that failed.</param>
    /// <returns>True when the two end transitions fit the requested span.</returns>
    /// <remarks>Shaped spans support line, circle and spline leaders.</remarks>
    public bool TryPlanEndZones(ParameterInterval span, double firstLeg, double secondLeg, double sagitta, WeldBeadEnd start,
        WeldBeadEnd end, out ImmutableArray<WeldBeadParameterZone> zones, out WeldBeadStationFailure failure)
    {
        zones = [];
        failure = new(WeldBeadStationRefusal.EndZones);
        if (!(span.Min >= _leader.DomainStart && span.Max <= _leader.DomainEnd && span.Length > 0 && double.IsFinite(span.Length)) ||
            !Enum.IsDefined(start) || !Enum.IsDefined(end))
            return false;
        if (start == WeldBeadEnd.Square && end == WeldBeadEnd.Square)
        {
            zones = [new(span, null)];
            failure = default;
            return true;
        }
        if (!TryMeasureEnd(span.Min, start, firstLeg, secondLeg, sagitta, out var startDistance, out failure) ||
            !TryMeasureEnd(span.Max, end, firstLeg, secondLeg, sagitta, out var endDistance, out failure))
            return false;
        failure = new(WeldBeadStationRefusal.EndZones);
        double firstFull;
        double lastFull;
        try
        {
            var length = MeasureLeaderLength(span);
            if (!(length > 0 && double.IsFinite(length) && startDistance + endDistance <= length * (1 + 1e-12)))
                return false;
            firstFull = FindLeaderParameter(span, length, startDistance);
            lastFull = FindLeaderParameter(span, length, length - endDistance);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        if (!double.IsFinite(firstFull) || !double.IsFinite(lastFull))
            return false;
        if (firstFull > lastFull)
            firstFull = lastFull = double.Lerp(firstFull, lastFull, .5);
        if (start != WeldBeadEnd.Square && !(firstFull > span.Min) ||
            end != WeldBeadEnd.Square && !(lastFull < span.Max))
            return false;

        var result = ImmutableArray.CreateBuilder<WeldBeadParameterZone>(3);
        if (start != WeldBeadEnd.Square)
            result.Add(new(new(span.Min, firstFull), new WeldBeadEndRamp(span.Min, firstFull, start)));
        if (lastFull - firstFull > 1e-9 * span.Length)
            result.Add(new(new(firstFull, lastFull), null));
        if (end != WeldBeadEnd.Square)
            result.Add(new(new(lastFull, span.Max), new WeldBeadEndRamp(span.Max, lastFull, end)));
        zones = result.ToImmutable();
        failure = default;
        return true;
    }

    private bool TryMeasureEnd(double parameter, WeldBeadEnd shape, double firstLeg, double secondLeg, double sagitta,
        out double distance, out WeldBeadStationFailure failure)
    {
        distance = 0;
        failure = default;
        if (shape == WeldBeadEnd.Square)
            return true;
        if (!TryEvaluateLocalSection(parameter, firstLeg, secondLeg, sagitta, out var local, out failure))
            return false;
        var section = local.Section!;
        var root = local.Station.Root;
        var footMidpoint = local.Station.First.Point.Midpoint(local.Station.Second.Point);
        if (!footMidpoint.OffsetFrom(root).TryUnitize(out var up))
        {
            failure = new(WeldBeadStationRefusal.Section);
            return false;
        }
        for (var i = 0; i <= 64; i++)
        {
            var radial = section.Evaluate(i / 64d).OffsetFrom(root);
            distance = Math.Max(distance, shape == WeldBeadEnd.Taper ? radial.Dot(up) : radial.Length);
        }
        if (double.IsFinite(distance))
            return true;
        failure = new(WeldBeadStationRefusal.Section);
        return false;
    }

    private double MeasureLeaderLength(ParameterInterval span)
    {
        const double relativeTolerance = 1e-12;
        return _leader switch
        {
            BSplineCurve spline => spline.GetArcLength(span, relativeTolerance),
            HomogeneousBSplineCurve spline => spline.GetArcLength(span, relativeTolerance),
            Line3d line => line.Direction.Length * span.Length,
            LineSegment3d line => line.End.OffsetFrom(line.Start).Length * span.Length,
            CircularArc3d arc => arc.Circle.Radius * span.Length,
            Circle3d circle => circle.Radius * span.Length,
            _ => double.NaN,
        };
    }

    private double FindLeaderParameter(ParameterInterval span, double length, double distance)
    {
        const double relativeTolerance = 1e-12;
        if (distance <= 0)
            return span.Min;
        if (distance >= length)
            return span.Max;
        var (parameter, pastEnd) = _leader switch
        {
            BSplineCurve spline => spline.FindParameterAtArcLength(span.Min, distance, relativeTolerance),
            HomogeneousBSplineCurve spline => spline.FindParameterAtArcLength(span.Min, distance, relativeTolerance),
            _ => (double.Lerp(span.Min, span.Max, distance / length), false),
        };
        return pastEnd ? double.NaN : span.Clamp(parameter);
    }
}
