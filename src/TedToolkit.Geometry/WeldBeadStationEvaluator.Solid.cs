// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's square-ended span closure in blend/foot_blend.rs. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class WeldBeadStationEvaluator
{
    /// <summary>Closes a detached weld solid, with a planar cap at each open end.</summary>
    /// <param name="span">The portion of the joint to fill.</param>
    /// <param name="firstLeg">The first toe's distance from the root.</param>
    /// <param name="secondLeg">The second toe's distance from the root.</param>
    /// <param name="sagitta">The signed arc height above the chord.</param>
    /// <param name="tolerance">The positive model-space stitch and trim tolerance, at most 1000 model units.</param>
    /// <param name="solid">The detached closed solid on success.</param>
    /// <param name="failure">The stage that failed to build the weld.</param>
    /// <returns>True when both support strips, the section face and the end caps close into a manifold solid.</returns>
    /// <remarks>Uses sampled section fitting on planar, cylindrical and spline supports. For an existing part, face clearance requires separate checks.</remarks>
    public bool TryBuildSquareEndedSolid(ParameterInterval span, double firstLeg, double secondLeg, double sagitta,
        double tolerance, [NotNullWhen(true)] out Brep? solid, out WeldBeadStationFailure failure) =>
        TryBuildSolid(span, firstLeg, secondLeg, sagitta, WeldBeadEnd.Square, WeldBeadEnd.Square, tolerance, out solid, out failure);

    /// <summary>Closes a detached weld solid with square, tapered or rounded ends on an open span.</summary>
    /// <param name="span">The portion of the joint to fill.</param>
    /// <param name="firstLeg">The first toe's distance at the whole section.</param>
    /// <param name="secondLeg">The second toe's distance at the whole section.</param>
    /// <param name="sagitta">The signed arc height of the whole section.</param>
    /// <param name="startShape">The shape of the end at the smaller leader parameter.</param>
    /// <param name="endShape">The shape of the end at the larger leader parameter.</param>
    /// <param name="tolerance">The positive model-space stitch and trim tolerance, at most 1000 model units.</param>
    /// <param name="solid">The detached closed solid on success.</param>
    /// <param name="failure">The stage that failed to build the weld.</param>
    /// <returns>True when the fitted sections close into a manifold solid.</returns>
    /// <remarks>A complete closed joint is sewn from four segments with no end caps.
    /// Uses sampled section fitting on planar, cylindrical and spline supports. Face clearance requires separate checks.</remarks>
    public bool TryBuildSolid(ParameterInterval span, double firstLeg, double secondLeg, double sagitta, WeldBeadEnd startShape,
        WeldBeadEnd endShape, double tolerance, [NotNullWhen(true)] out Brep? solid, out WeldBeadStationFailure failure)
    {
        solid = null;
        return TryCollectWeldSheets(span, firstLeg, secondLeg, sagitta, startShape, endShape, capStart: true, capEnd: true,
                tolerance, out var sheets, out failure) &&
            TrySewWeldSheets(sheets, tolerance, out solid, out failure);
    }

    private bool TryCollectWeldSheets(ParameterInterval span, double firstLeg, double secondLeg, double sagitta,
        WeldBeadEnd startShape, WeldBeadEnd endShape, bool capStart, bool capEnd, double tolerance,
        out List<Brep> sheets, out WeldBeadStationFailure failure)
    {
        sheets = [];
        failure = new(WeldBeadStationRefusal.Fit);
        var fitTolerance = tolerance / 4;
        if (!(fitTolerance > 0 && tolerance <= 1000))
            return false;
        var closed = IsCompleteClosedJoint(span, fitTolerance);
        ImmutableArray<WeldBeadParameterZone> zones;
        if (closed)
        {
            // solidcore-ops/src/bead.rs::bead_end rejects an unknown end before
            // building the joint. A closed run skips the open span's end planner.
            if (!Enum.IsDefined(startShape) || !Enum.IsDefined(endShape))
            {
                failure = new(WeldBeadStationRefusal.EndZones);
                return false;
            }
            var q1 = double.Lerp(span.Min, span.Max, .25);
            var q2 = double.Lerp(span.Min, span.Max, .5);
            var q3 = double.Lerp(span.Min, span.Max, .75);
            zones = [new(new(span.Min, q1), null), new(new(q1, q2), null), new(new(q2, q3), null),
                new(new(q3, span.Max), null)];
        }
        else if (!TryPlanEndZones(span, firstLeg, secondLeg, sagitta, startShape, endShape, out zones, out failure))
        {
            return false;
        }
        try
        {
            sheets.EnsureCapacity(zones.Length * 3 + 2);
            WeldBeadTransverseCut? start = null;
            if ((closed || startShape == WeldBeadEnd.Square) &&
                !TryCreateTransverseCut(span.Min, firstLeg, secondLeg, sagitta, fitTolerance, out start, out failure))
                return false;
            var previous = start;
            foreach (var zone in zones)
            {
                if (!TryFitSectionFace(zone.Interval, firstLeg, secondLeg, sagitta, fitTolerance, out var face, out failure, zone.Ramp))
                    return false;
                var end = closed && zone.Interval.Max == span.Max ? start : null;
                var atTip = zone.Ramp is { } ramp && ramp.TipParameter == zone.Interval.Max;
                if (end is null && !atTip &&
                    !TryCreateTransverseCut(zone.Interval.Max, firstLeg, secondLeg, sagitta, fitTolerance, out end, out failure))
                    return false;
                failure = new(WeldBeadStationRefusal.Boundary);
                if (!BrepPrimitives.TryCreateWeldSupportStrip(_first.Support, face.Root, face.FirstToe, previous?.FirstSupportCurve,
                        end?.FirstSupportCurve, tolerance, out var firstStrip) ||
                    !BrepPrimitives.TryCreateWeldSupportStrip(_second.Support, face.Root, face.SecondToe, previous?.SecondSupportCurve,
                        end?.SecondSupportCurve, tolerance, out var secondStrip))
                    return false;
                var definition = new WeldBeadSectionDefinition(_leader, _first, _second, zone.Interval, firstLeg, secondLeg,
                    sagitta, fitTolerance, zone.Ramp);
                sheets.Add(BrepPrimitives.CreateRoundEnvelopeSheet(face.Surface, definition));
                sheets.Add(firstStrip);
                sheets.Add(secondStrip);
                previous = end;
            }
            failure = new(WeldBeadStationRefusal.Boundary);
            if (!closed && capStart && startShape == WeldBeadEnd.Square)
            {
                if (start is null || !BrepPrimitives.TryCreateWeldCutCap(start, tolerance, out var startCap, reverseNormal: true))
                    return false;
                sheets.Add(startCap);
            }
            if (!closed && capEnd && endShape == WeldBeadEnd.Square)
            {
                if (previous is null || !BrepPrimitives.TryCreateWeldCutCap(previous, tolerance, out var endCap))
                    return false;
                sheets.Add(endCap);
            }
            failure = default;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
        {
            return false;
        }
    }

    private static bool TrySewWeldSheets(List<Brep> sheets, double tolerance, [NotNullWhen(true)] out Brep? solid,
        out WeldBeadStationFailure failure)
    {
        solid = null;
        failure = new(WeldBeadStationRefusal.Stitch);
        try
        {
            var sewn = BrepStitcher.ClosePreparedOpenings([.. sheets], tolerance);
            if (!sewn.ProducesSolid)
                return false;
            solid = sewn.Body;
            failure = default;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
        {
            return false;
        }
    }

    private bool IsCompleteClosedJoint(ParameterInterval span, double tolerance)
    {
        var lo = _leader.DomainStart;
        var hi = _leader.DomainEnd;
        if (!double.IsFinite(lo) || !double.IsFinite(hi) || !(span.Length > 0 && double.IsFinite(span.Length)))
            return false;
        var parameterMargin = 1e-12 * (1 + span.MaximumMagnitude);
        return Math.Abs(span.Min - lo) <= parameterMargin && Math.Abs(span.Max - hi) <= parameterMargin &&
            TryReadLeader(span.Min, out var first, out var firstTangent) &&
            TryReadLeader(span.Max, out var last, out var lastTangent) &&
            first.OffsetFrom(last).Length <= tolerance && firstTangent.Dot(lastTangent) > 1 - 1e-9;
    }
}
