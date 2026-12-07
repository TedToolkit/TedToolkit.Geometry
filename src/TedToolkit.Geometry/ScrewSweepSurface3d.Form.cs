// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts screw wall stations and controls in SolidCore's sweep/screw.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class ScrewSweepSurface3d
{
    private const double MaximumSpanAngle = Math.Tau / 8;
    internal const int MaximumSpanCount = 12_000;
    private const int MaximumControlCount = 4_000_000;

    /// <summary>Creates a rational quadratic sweep in U whose deviation from the definition fits the tolerance.</summary>
    /// <param name="tolerance">The positive finite model-space distance allowed at corresponding parameters.</param>
    /// <param name="form">The certified form and its map to physical angles on success.</param>
    /// <returns>True when a finite net and bound fit the tolerance and the construction limits.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    public bool TryCreateNurbsForm(double tolerance, [NotNullWhen(true)] out ScrewSweepNurbsForm3d? form)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        form = null;
        if (!TryPlanForm(tolerance, BoundFormRoundoff(), GetSpanLimit(Profile.ControlPoints.Length),
            out var stations, out var deviation) || !TryBuildNurbsForm(stations, out var surface))
            return false;
        form = new(this, surface, deviation, [.. stations]);
        return true;
    }

    /// <summary>Rebuilds and certifies a screw sweep on explicitly supplied span stations.</summary>
    /// <param name="stations">The strictly increasing angles in radians, including both sweep endpoints and every interior radial-law knot.</param>
    /// <param name="form">The rebuilt spline and its independently calculated deviation bound on success.</param>
    /// <returns>True when the stations form a supported span chart and the spline and bound are finite.</returns>
    public bool TryRebuildNurbsForm(ReadOnlySpan<double> stations, [NotNullWhen(true)] out ScrewSweepNurbsForm3d? form)
    {
        form = null;
        if (stations.Length < 2 || stations.Length - 1 > GetSpanLimit(Profile.ControlPoints.Length) ||
            stations[0] != DomainU.Min || stations[^1] != DomainU.Max || !TryBoundStoredSpans(stations, out var deviation))
            return false;
        var chart = stations.ToArray();
        if (!TryBuildNurbsForm(chart, out var surface))
            return false;
        form = new(this, surface, deviation, chart);
        return true;
    }

    /// <summary>Rebuilds the station spline and certifies it against independently supplied screw angles.</summary>
    /// <param name="stations">The increasing U stations, including the nominal sweep endpoints and interior radial-law knots.</param>
    /// <param name="halfAngles">One positive half angle in radians per span, each at most one sixteenth of a turn.</param>
    /// <param name="form">The rebuilt spline, exact angle map and calculated model-space bound on success.</param>
    /// <returns>True when the station spline and the angular change can be certified.</returns>
    /// <remarks>The two sides of an interior station can have different physical angles.</remarks>
    public bool TryRebuildNurbsForm(ReadOnlySpan<double> stations, ReadOnlySpan<double> halfAngles,
        [NotNullWhen(true)] out ScrewSweepNurbsForm3d? form)
    {
        form = null;
        if (stations.Length < 2 || halfAngles.Length != stations.Length - 1 ||
            !TryRebuildNurbsForm(stations, out var canonical) || !TryBoundAngleChange(stations, halfAngles, out var change))
            return false;
        var bound = ((RoundedInterval)canonical.FormDeviationBound + change).High;
        if (!double.IsFinite(bound))
            return false;
        form = new(this, canonical.NurbsForm, bound, canonical.Stations.ToArray(), halfAngles.ToArray());
        return true;
    }

    // A body band must use one station chart so both faces induce exactly the same rail
    // at a shared vertex, even when their profiles have different degrees or weights.
    internal static ScrewSweepNurbsForm3d[] BuildScrewBand(ScrewSweepSurface3d[] definitions, double tolerance, ref int spanCount)
    {
        var roundoff = 0d;
        var available = MaximumSpanCount - spanCount;
        foreach (var definition in definitions)
        {
            roundoff = Math.Max(roundoff, definition.BoundFormRoundoff());
            available = Math.Min(available, GetSpanLimit(definition.Profile.ControlPoints.Length));
        }
        if (!definitions[0].TryPlanForm(tolerance, roundoff, available, out var stations, out var bound))
            throw new ArithmeticException("Screw wall approximation exceeds the tolerance or construction limits.");

        var forms = new ScrewSweepNurbsForm3d[definitions.Length];
        var chart = stations.ToArray();
        for (var i = 0; i < forms.Length; i++)
        {
            if (!definitions[i].TryBuildNurbsForm(stations, out var form))
                throw new ArithmeticException("A screw wall control net exceeds double precision.");
            forms[i] = new(definitions[i], form, bound, chart);
        }
        spanCount += stations.Count - 1;
        return forms;
    }

    private static int GetSpanLimit(int profileCount) =>
        Math.Min(MaximumSpanCount, (MaximumControlCount / profileCount - 1) / 2);

    private bool TryPlanForm(double tolerance, double roundoff, int maxSpans,
        out List<double> stations, out double deviation)
    {
        stations = [DomainU.Min];
        deviation = 0;
        var breaks = new List<double> { DomainU.Min };
        if (RadialLaw is { } law)
        {
            foreach (var station in law.Angles)
            {
                if (DomainU.Min < station && station < DomainU.Max)
                    breaks.Add(station);
            }
        }
        breaks.Add(DomainU.Max);

        if (breaks.Count - 1 > maxSpans)
            return false;
        var budget = Math.BitDecrement(tolerance - roundoff);
        if (!(budget > 0))
            return false;

        for (var i = 1; i < breaks.Count; i++)
        {
            var available = maxSpans - (stations.Count - 1) - (breaks.Count - 1 - i);
            if (!TryPlanSpans(breaks[i - 1], breaks[i], budget, available, stations, out var bound))
                return false;
            deviation = Math.Max(deviation, bound);
        }

        deviation = ((RoundedInterval)deviation + roundoff).High;
        return deviation <= tolerance;
    }

    private bool TryPlanSpans(double from, double to, double tolerance, int available,
        List<double> stations, out double bound)
    {
        bound = 0;
        var (axialRate, radialRate) = GetDeviationRates(from);
        // SolidCore uses the cubic lift estimate and shrinks the span for a changing offset.
        // The estimates choose a first candidate. Only the outward bounds accept a candidate.
        var width = to - from;
        var proposed = Math.Min(MaximumSpanAngle, Math.Cbrt(tolerance / (0.008 * axialRate)));
        if (radialRate > 0)
            proposed = Math.Min(proposed, Math.Sqrt(8 * (tolerance / radialRate)));
        var estimated = Math.Ceiling(width / proposed);
        if (!(estimated <= available))
            return false;

        var count = Math.Max(1, (int)estimated);
        while (true)
        {
            var previous = from;
            var minWidth = double.PositiveInfinity;
            var maxWidth = 0d;
            for (var i = 1; i <= count; i++)
            {
                var current = GetStation(from, to, i, count);
                if (!(current > previous))
                    return false;
                var actual = (RoundedInterval)current - previous;
                minWidth = Math.Min(minWidth, actual.Low);
                maxWidth = Math.Max(maxWidth, actual.High);
                previous = current;
            }

            if (maxWidth <= Math.BitIncrement(MaximumSpanAngle))
            {
                bound = BoundSpanDeviation(new RoundedInterval(minWidth, maxWidth), axialRate, radialRate);
                if (bound <= tolerance)
                {
                    for (var i = 1; i <= count; i++)
                        stations.Add(GetStation(from, to, i, count));
                    return true;
                }
            }
            if (count == available)
                return false;
            count = Math.Min(available, count + Math.Max(1, count / 4));
        }
    }

    private bool TryBoundStoredSpans(ReadOnlySpan<double> stations, out double deviation)
    {
        deviation = 0;
        var angles = RadialLaw is { } law ? law.Angles : ReadOnlySpan<double>.Empty;
        var nextKnot = 0;
        while (nextKnot < angles.Length && angles[nextKnot] <= stations[0])
            nextKnot++;
        var blockStart = stations[0];
        RoundedInterval? blockWidths = null;
        for (var i = 1; i < stations.Length; i++)
        {
            var end = stations[i];
            var width = (RoundedInterval)end - stations[i - 1];
            if (!width.IsFinite || !(width.Low > 0) || width.High > Math.BitIncrement(MaximumSpanAngle))
                return false;

            blockWidths = blockWidths is { } widths ? widths.Hull(width) : width;
            if (nextKnot < angles.Length && end > angles[nextKnot])
                return false;
            var endsAtKnot = nextKnot < angles.Length && end == angles[nextKnot];
            if (!endsAtKnot && i != stations.Length - 1)
                continue;

            // Each block has one radial slope. Enclose all span widths in the block with a single deviation calculation.
            var (axialRate, radialRate) = GetDeviationRates(blockStart);
            deviation = Math.Max(deviation, BoundSpanDeviation(blockWidths.Value, axialRate, radialRate));
            blockWidths = null;
            blockStart = end;
            if (endsAtKnot)
                nextKnot++;
        }
        deviation = ((RoundedInterval)deviation + BoundFormRoundoff()).High;
        return double.IsFinite(deviation);
    }

    private (double Axial, double Radial) GetDeviationRates(double from)
    {
        var slope = RadialLaw?.GetOutgoingSlope(from) ?? default;
        var axialRate = ((RoundedInterval)Math.Abs(Pitch) / Math.Tau).High;
        if (slope == default || RadialLaw is not { } law)
            return (axialRate, 0);

        var direction = new RoundedVector3d(law.Direction);
        var axis = new RoundedVector3d(AxisDirection);
        var axialComponent = axis.Dot(direction);
        // The vector can have a small axial component after normalization.
        axialRate = ((RoundedInterval)axialRate + (RoundedInterval)slope.Magnitude * axialComponent.Magnitude).High;
        var radialRate = ((RoundedInterval)slope.Magnitude * (direction - axis * axialComponent).Length()).High;
        return (axialRate, radialRate);
    }

    private static double GetStation(double from, double to, int index, int count) =>
        index == count ? to : from + (to - from) * ((double)index / count);

    private bool TryBuildNurbsForm(IReadOnlyList<double> stations, [NotNullWhen(true)] out BSplineSurface? form)
    {
        form = null;
        for (var i = Profile.Degree + 1; i < Profile.ControlPoints.Length; i++)
        {
            if (Profile.Knots[i] == Profile.Knots[i - Profile.Degree])
                return false;
        }
        var rows = 2 * stations.Count - 1;
        var profileCount = Profile.ControlPoints.Length;
        var controls = new Point3d[rows * profileCount];
        var weights = new double[controls.Length];
        var knots = new double[rows + 3];
        for (var j = 0; j < stations.Count; j++)
        {
            knots[2 * j + 1] = knots[2 * j + 2] = stations[j];
        }
        knots[0] = stations[0];
        knots[^1] = stations[^1];

        for (var row = 0; row < rows; row++)
        {
            var station = row / 2;
            var atMiddle = row % 2 != 0;
            var angle = stations[station];
            var half = atMiddle ? (stations[station + 1] - angle) / 2 : 0;
            if (atMiddle && !(angle < angle + half && angle + half < stations[station + 1]))
                return false;
            angle += half;
            var factor = Math.Cos(half);
            var (sin, cos) = Math.SinCos(angle);
            var (shift, _) = GetShift(angle, SplineKnotSide.Right);
            var rise = _risePerRadian * angle;
            for (var v = 0; v < profileCount; v++)
            {
                var profilePoint = Profile.ControlPoints[v];
                var arm = profilePoint.OffsetFrom(AxisOrigin).Add(shift);
                var point = angle == 0 ? profilePoint.Along(shift, 1) : AxisOrigin.Along(
                    PlaceControl(arm, rise, factor, sin, cos), 1);
                var weight = (Profile.Weights.IsEmpty ? 1 : Profile.Weights[v]) * factor;
                if (!point.IsFinite || !(weight > 0 && double.IsFinite(weight)))
                    return false;
                var index = row * profileCount + v;
                controls[index] = point;
                weights[index] = weight;
            }
        }
        form = BSplineSurface.CreateUnclamped(2, Profile.Degree, controls, knots, Profile.Knots, weights);
        return true;
    }

    private Vector3d PlaceControl(Vector3d arm, double rise, double weight, double sin, double cos)
    {
        var axial = arm.Dot(AxisDirection);
        var radial = arm.Subtract(AxisDirection.Scale(axial));
        return Rotate(radial, sin, cos).Divide(weight).Add(AxisDirection.Scale(axial + rise));
    }

    internal double BoundFormRoundoff(double? remappedAngleMagnitude = null)
    {
        var origin = new RoundedVector3d(AxisOrigin);
        var axis = new RoundedVector3d(AxisDirection);
        var size = 0d;
        var reach = 0d;
        foreach (var p in Profile.ControlPoints)
        {
            var arm = new RoundedVector3d(p) - origin;
            size = Math.Max(size, arm.Length().High);
            reach = Math.Max(reach, (arm - axis * arm.Dot(axis)).Length().High);
        }
        var largestOffset = 0d;
        var largestSlope = 0d;
        if (RadialLaw is { } law)
        {
            foreach (var offset in law.Offsets)
                largestOffset = Math.Max(largestOffset, Math.Abs(offset));
            largestSlope = law.GetOutgoingSlope(DomainU.Min).Magnitude;
            foreach (var angle in law.Angles)
                if (remappedAngleMagnitude.HasValue || DomainU.Min < angle && angle < DomainU.Max)
                    largestSlope = Math.Max(largestSlope, law.GetOutgoingSlope(angle).Magnitude);
        }
        var minWeight = Profile.Weights.IsEmpty ? 1 : double.PositiveInfinity;
        var maxWeight = Profile.Weights.IsEmpty ? 1d : 0d;
        foreach (var w in Profile.Weights)
        {
            minWeight = Math.Min(minWeight, w);
            maxWeight = Math.Max(maxWeight, w);
        }

        // SolidCore's forward-error floor with allowance for the law interpolation and variable-width chart.
        var angleMagnitude = remappedAngleMagnitude ?? Math.Max(Math.Abs(DomainU.Min), Math.Abs(DomainU.Max));
        var cosFloor = Math.BitDecrement(Math.Cos(MaximumSpanAngle / 2));
        var lambda = (RoundedInterval)Math.Abs(Pitch) / Math.Tau;
        var radialReach = (RoundedInterval)reach + largestOffset;
        var controlSize = (RoundedInterval)origin.Length().High +
            ((RoundedInterval)size + largestOffset) / cosFloor + lambda * angleMagnitude;
        var amplification = ((RoundedInterval)maxWeight / minWeight) / cosFloor;
        var floor = amplification * CertifiedGeometry.Gamma(96 + 8 * Profile.Degree) *
            (controlSize + (radialReach + lambda + largestSlope) * angleMagnitude + radialReach);
        return floor.High;
    }
}
