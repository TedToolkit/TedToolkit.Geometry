// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts span_segments and section_size in SolidCore's blend/foot_blend.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A section of a straight weld span with either full-size sections or a shaped end.</summary>
/// <param name="Span">Its interval as fractions of the joint's total length.</param>
/// <param name="Ramp">The law over a shaped end, using the same fractions, or null for a full-size section.</param>
public readonly record struct WeldBeadEndZone(WeldBeadSpan Span, WeldBeadEndRamp? Ramp);

public sealed partial class WeldBeadSection
{
    /// <summary>Plans the end transitions and full-size portion of a weld on a straight joint.</summary>
    /// <param name="jointLength">The length of the whole joint in model units.</param>
    /// <param name="span">The weld's interval within the joint.</param>
    /// <param name="start">The shape of the end at the smaller parameter.</param>
    /// <param name="end">The shape of the end at the larger parameter.</param>
    /// <param name="zones">The ordered pieces, or an empty array on refusal.</param>
    /// <returns>True when the two shaped ends fit within the span.</returns>
    public bool TryPlanStraightEndZones(double jointLength, WeldBeadSpan span, WeldBeadEnd start, WeldBeadEnd end,
        out ImmutableArray<WeldBeadEndZone> zones)
    {
        zones = [];
        if (!(double.IsFinite(jointLength) && jointLength > 0) ||
            !(span.StartFraction >= 0 && span.StartFraction < span.EndFraction && span.EndFraction <= 1) ||
            !Enum.IsDefined(start) || !Enum.IsDefined(end))
            return false;
        if (start == WeldBeadEnd.Square && end == WeldBeadEnd.Square)
        {
            zones = [new(span, null)];
            return true;
        }
        if (!TryMeasureEndZone(out var height, out var reach))
            return false;

        var startRun = EndDistance(start) / jointLength;
        var endRun = EndDistance(end) / jointLength;
        if (!(startRun + endRun <= span.Share * (1 + 1e-12)))
            return false;
        var firstFull = Math.Min(span.EndFraction, span.StartFraction + startRun);
        var lastFull = Math.Max(span.StartFraction, span.EndFraction - endRun);
        if (firstFull > lastFull)
            firstFull = lastFull = firstFull + (lastFull - firstFull) / 2;

        var result = ImmutableArray.CreateBuilder<WeldBeadEndZone>(3);
        if (start != WeldBeadEnd.Square)
            result.Add(new(new(span.StartFraction, firstFull), new WeldBeadEndRamp(span.StartFraction, firstFull, start)));
        if (lastFull - firstFull > 1e-9 * span.Share)
            result.Add(new(new(firstFull, lastFull), null));
        if (end != WeldBeadEnd.Square)
            result.Add(new(new(lastFull, span.EndFraction), new WeldBeadEndRamp(span.EndFraction, lastFull, end)));
        zones = result.ToImmutable();
        return true;

        double EndDistance(WeldBeadEnd shape) => shape switch
        {
            WeldBeadEnd.Taper => height,
            WeldBeadEnd.Round => reach,
            _ => 0,
        };
    }

    private bool TryMeasureEndZone(out double height, out double reach)
    {
        height = reach = 0;
        var (sin, cos) = Math.SinCos(Rails.WedgeAngleRadians);
        var first = new Point3d(_first, 0, 0);
        var second = new Point3d(_second * cos, _second * sin, 0);
        var outward = first.Midpoint(second).OffsetFrom(default);
        if (!outward.TryUnitize(out var up))
            return false;
        if (Sagitta == 0)
        {
            height = Math.Max(first.OffsetFrom(default).Dot(up), second.OffsetFrom(default).Dot(up));
            reach = Math.Max(_first, _second);
            return double.IsFinite(height) && double.IsFinite(reach);
        }
        if (!WeldBeadGeometry.TryCreateSectionCurve(default, first, second, new Vector3d(0, 0, 1), Sagitta, out var section))
            return false;
        // The upstream planner measures the same 65 rational stations when choosing a zone length.
        for (var station = 0; station <= 64; station++)
        {
            var delta = section.Evaluate(station / 64d).OffsetFrom(default);
            height = Math.Max(height, delta.Dot(up));
            reach = Math.Max(reach, delta.Length);
        }
        return double.IsFinite(height) && double.IsFinite(reach);
    }
}
