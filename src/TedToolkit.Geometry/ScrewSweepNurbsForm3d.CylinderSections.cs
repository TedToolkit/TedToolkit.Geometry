// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts line_crossings and clip in solidcore/src/surface/procedural_sweep/cylinder_section.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A curve cut from a screw wall's spline by a full-turn coaxial cylinder.</summary>
/// <param name="Curve">The spline isocurve clipped in height and oriented along increasing wall U.</param>
/// <param name="ProfileParameter">The constant wall V coordinate of the section.</param>
/// <param name="RadialDeviationBound">The model-space distance allowance for the cylinder's radius.</param>
public readonly record struct ScrewCylinderSection(BSplineCurve Curve, double ProfileParameter, double RadialDeviationBound);

public sealed partial class ScrewSweepNurbsForm3d
{
    /// <summary>Intersects the spline form with a bounded full-turn cylinder and cuts each section at the cylinder seam.</summary>
    /// <param name="cylinder">The cylinder whose frame supplies the axis, orientation and seam ray.</param>
    /// <param name="heights">The finite increasing heights in the cylinder frame.</param>
    /// <param name="tolerance">The positive finite allowable radial deviation in model units.</param>
    /// <param name="sections">The clipped sections in profile and sweep parameter order on success.</param>
    /// <returns>True when the axes agree within the tolerance and the coaxial solve can decide the sections.</returns>
    /// <exception cref="ArgumentNullException">The cylinder is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The heights or tolerance is invalid.</exception>
    public bool TryIntersectCylinder(CylinderSurface3d cylinder, ParameterInterval heights, double tolerance,
        out ImmutableArray<ScrewCylinderSection> sections)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        if (!(heights.Length > 0 && double.IsFinite(heights.Length)))
            throw new ArgumentOutOfRangeException(nameof(heights));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        sections = [];
        var axis = Definition.AxisDirection;
        var frame = cylinder.Frame;
        var move = frame.Origin.OffsetFrom(Definition.AxisOrigin);
        var shift = move.Dot(axis);
        var orientation = frame.ZAxis.Dot(axis);
        var moved = new RoundedVector3d(frame.Origin) - new RoundedVector3d(Definition.AxisOrigin);
        var direction = new RoundedVector3d(axis);
        var reach = (RoundedInterval)cylinder.Radius + moved.ScaledLength() + heights.MaximumMagnitude;
        var mismatch = ((moved - direction * moved.Dot(direction)).ScaledLength() +
            new RoundedVector3d(frame.ZAxis).Cross(direction).ScaledLength() * reach).High;
        if (!(Math.Abs(orientation) >= 1 - 1e-12 && mismatch <= .001 * tolerance))
            return false;
        var sign = orientation > 0 ? 1 : -1;
        var limits = new ParameterInterval(shift + sign * heights.Min, shift + sign * heights.Max);
        if (!(limits.Length > 0 && double.IsFinite(limits.Length)) ||
            !TryIntersectCoaxialCylinder(cylinder.Radius, limits, tolerance - mismatch, out var orbits))
            return false;

        var result = ImmutableArray.CreateBuilder<ScrewCylinderSection>();
        var allowance = tolerance / double.Hypot(cylinder.Radius, Definition.Pitch / Math.Tau);
        var roundoff = Definition.BoundFormRoundoff();
        foreach (var orbit in orbits)
        {
            var radius = Radial(Definition.Profile.Evaluate(orbit.ProfileParameter));
            var seam = Math.Atan2(axis.Dot(radius.Cross(frame.XAxis)), radius.Dot(frame.XAxis));
            var start = orbit.Curve.DomainStart;
            var end = orbit.Curve.DomainEnd;
            var firstAngle = StationAngle(start);
            var lastAngle = StationAngle(end);
            var turn = Math.Ceiling((firstAngle - seam) / Math.Tau);
            var angle = Math.FusedMultiplyAdd(turn, Math.Tau, seam);
            var bound = ((RoundedInterval)orbit.RadialDeviationBound + mismatch + roundoff).High;
            if (!(bound <= tolerance))
                return false;
            while (angle < lastAngle - allowance)
            {
                if (angle > firstAngle + allowance)
                {
                    var cut = GetStationParameter(angle);
                    if (!(start < cut && cut < end))
                        return false;
                    result.Add(orbit with { Curve = orbit.Curve.Extract(new(start, cut)), RadialDeviationBound = bound });
                    start = cut;
                }
                turn++;
                var next = Math.FusedMultiplyAdd(turn, Math.Tau, seam);
                if (!(next > angle))
                    return false;
                angle = next;
            }
            var tail = start == orbit.Curve.DomainStart ? orbit.Curve : orbit.Curve.Extract(new(start, end));
            result.Add(orbit with { Curve = tail, RadialDeviationBound = bound });
        }
        sections = result.ToImmutable();
        return true;

        double StationAngle(double parameter) =>
            GetSpanAngle(parameter, FindSpan(parameter, SplineKnotSide.Right, nameof(parameter)), useAuthoredAngles: false).Angle;
    }

    /// <summary>Finds the transverse isocurve sections of the spline form on a coaxial cylinder.</summary>
    /// <param name="radius">The positive finite cylinder radius in model units.</param>
    /// <param name="heights">The finite increasing cylinder heights measured from the screw's axis origin.</param>
    /// <param name="tolerance">The positive finite allowable radial deviation in model units.</param>
    /// <param name="sections">The clipped sections on success, ordered by the profile parameter.</param>
    /// <returns>True when this solve can decide the sections. The result can be empty.</returns>
    /// <remarks>The sweep must make at least one turn without a radial law. The forming spline must have polynomial
    /// linear spans. Vertex and tangent contacts require a general intersection.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The radius, heights, or tolerance is invalid.</exception>
    public bool TryIntersectCoaxialCylinder(double radius, ParameterInterval heights, double tolerance,
        out ImmutableArray<ScrewCylinderSection> sections)
    {
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        if (!(heights.Length > 0 && double.IsFinite(heights.Length)))
            throw new ArgumentOutOfRangeException(nameof(heights));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        sections = [];
        var profile = Definition.Profile;
        if (Definition.RadialLaw is not null || _stations[^1] - _stations[0] < Math.Tau ||
            profile.Degree != 1 || !profile.Weights.IsEmpty || !TryReadCylinderCrossings(profile, radius, tolerance, out var roots))
            return false;
        if (roots.Count == 0)
            return true;

        var result = ImmutableArray.CreateBuilder<ScrewCylinderSection>();
        var roundoff = Definition.BoundFormRoundoff();
        if (!(roundoff < tolerance))
            return false;
        foreach (var root in roots)
        {
            var residual = Math.Abs(Radial(profile.Evaluate(root)).Length - radius);
            var radialBound = ((RoundedInterval)residual + roundoff).High;
            if (!(radialBound <= tolerance))
                return false;
            var orbit = NurbsForm.CreateIsoCurveAtV(root);
            if (!TryClipCylinderOrbit(orbit, heights, out var retained))
                return false;
            if (retained is { } interval)
                result.Add(new(orbit.Extract(interval), root, radialBound));
        }
        sections = result.ToImmutable();
        return true;
    }

    private bool TryReadCylinderCrossings(BSplineCurve profile, double radius, double tolerance, out List<double> roots)
    {
        const int maximumRoots = 8;
        var crossings = new List<double>();
        roots = crossings;
        var controls = profile.ControlPoints;
        for (var i = 1; i < controls.Length; i++)
        {
            var radial = Radial(controls[i - 1]);
            var next = Radial(controls[i]);
            var reach = Math.Max(radius, Math.Max(radial.Length, next.Length));
            if (!double.IsFinite(reach))
                return false;
            var first = radial.Divide(reach);
            var span = next.Divide(reach).Subtract(first);
            var normalizedRadius = radius / reach;
            var length = span.Length;
            if (length == 0)
            {
                if (Math.Abs(radial.Length - radius) <= tolerance)
                    return false;
                continue;
            }

            var direction = span.Divide(length);
            var station = -first.Dot(direction);
            var nearest = first.Add(direction.Scale(station)).Length;
            var lower = profile.Knots[i];
            var upper = profile.Knots[i + 1];
            if (!(lower < upper))
                return false;

            var separation = normalizedRadius - nearest;
            if (separation < 0)
            {
                if (station >= 0 && station <= length && -separation <= tolerance / reach)
                    return false;
                continue;
            }
            var half = Math.Sqrt(separation * (normalizedRadius + nearest));
            var firstRoot = (station - half) / length;
            var secondRoot = (station + half) / length;
            var near = (tolerance / reach) / length;
            if (!AddRoot(firstRoot, lower, upper, near, half, normalizedRadius) ||
                !AddRoot(secondRoot, lower, upper, near, half, normalizedRadius))
                return false;
        }
        return true;

        bool AddRoot(double fraction, double lower, double upper, double near, double half, double normalizedRadius)
        {
            if (fraction < -near || fraction > 1 + near)
                return true;
            if (!(near < fraction && fraction < 1 - near && half > .001 * normalizedRadius) ||
                crossings.Count == maximumRoots)
                return false;
            crossings.Add(double.Lerp(lower, upper, fraction));
            return true;
        }
    }

    private bool TryClipCylinderOrbit(BSplineCurve curve, ParameterInterval heights, out ParameterInterval? interval)
    {
        interval = null;
        var sign = Math.Sign(Definition.Pitch);
        var controls = curve.ControlPoints;
        var height = Height(controls[0]) * sign;
        if (!double.IsFinite(height))
            return false;
        for (var i = 1; i < controls.Length; i++)
        {
            var next = Height(controls[i]) * sign;
            // Positive rational weights and monotone scalar controls preserve height order.
            if (!(next > height && double.IsFinite(next)))
                return false;
            height = next;
        }
        var low = sign > 0 ? heights.Min : -heights.Max;
        var high = sign > 0 ? heights.Max : -heights.Min;
        var start = curve.DomainStart;
        var end = curve.DomainEnd;
        var minimumHeight = Height(curve.Evaluate(start)) * sign;
        var maximumHeight = Height(curve.Evaluate(end)) * sign;
        if (maximumHeight <= low || minimumHeight >= high)
            return true;
        if (minimumHeight < low)
            start = AtHeight(low);
        if (maximumHeight > high)
            end = AtHeight(high);
        if (!(start < end))
            return false;
        interval = new(start, end);
        return true;

        double AtHeight(double target)
        {
            var a = curve.DomainStart;
            var b = curve.DomainEnd;
            for (var i = 0; i < 96; i++)
            {
                var middle = .5 * a + .5 * b;
                if (!(a < middle && middle < b))
                    return middle;
                if (Height(curve.Evaluate(middle)) * sign < target)
                    a = middle;
                else
                    b = middle;
            }
            return .5 * a + .5 * b;
        }
    }

    private double Height(Point3d point) => point.OffsetFrom(Definition.AxisOrigin).Dot(Definition.AxisDirection);

    private Vector3d Radial(Point3d point)
    {
        var offset = point.OffsetFrom(Definition.AxisOrigin);
        return offset.Subtract(Definition.AxisDirection.Scale(offset.Dot(Definition.AxisDirection)));
    }
}
