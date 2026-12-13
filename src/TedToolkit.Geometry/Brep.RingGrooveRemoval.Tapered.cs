// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared-generator cone in SolidCore's blend/feature_executive/annular.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private ConeSurface3d? ReadTaperedGrooveSupport(GrooveSupport lower, GrooveSupport upper, Vector3d axis, double proof)
    {
        var start = lower.Far.Circle;
        var length = Height(lower.Contact, lower.Far, axis);
        var change = lower.Contact.Circle.Radius - start.Radius;
        if (!(length > proof && Math.Abs(change) > proof) ||
            !Frame3d.TryCreateFromStep(start.Center, axis, start.Frame.XAxis, out var frame))
            return null;
        var angle = Math.Atan2(change, length);
        if (!(Math.Abs(angle) is >= 1e-12 and < Math.PI / 2))
            return null;
        var cone = new ConeSurface3d(frame, start.Radius, angle);

        // The cone implicit contains both nappes. The signed radius must match and stay
        // positive over both kept bands and the interval between them.
        return FitsSignedRadius(lower.Far.Circle) && FitsSignedRadius(lower.Contact.Circle) &&
            FitsSignedRadius(upper.Contact.Circle) && FitsSignedRadius(upper.Far.Circle) &&
            IsGrooveBand(lower.Band, lower.Far, lower.Contact, axis, proof, conical: true) &&
            IsGrooveBand(upper.Band, upper.Contact, upper.Far, axis, proof, conical: true) &&
            lower.Band.Surface.LiesOnAnalyticSupport(cone) && upper.Band.Surface.LiesOnAnalyticSupport(cone)
            ? cone
            : null;

        bool FitsSignedRadius(Circle3d rim)
        {
            var station = (new RoundedVector3d(rim.Center) - new RoundedVector3d(frame.Origin)).Dot(new RoundedVector3d(frame.ZAxis));
            var radius = ((RoundedInterval)cone.RadiusAtOrigin).TightAdd(station.TightMultiply(cone.Slope));
            return radius.IsFinite && radius.Low > proof && radius.TightSubtract(rim.Radius).Magnitude <= proof;
        }
    }

    private static bool ClearsTaperedGrooveRim(ConeSurface3d cone, Circle3d rim, double proof)
    {
        var axis = new RoundedVector3d(cone.Frame.ZAxis);
        var offset = new RoundedVector3d(rim.Center) - new RoundedVector3d(cone.Frame.Origin);
        var station = offset.Dot(axis);
        var radialOffset = (offset - axis * station).ScaledLength();
        var tilt = new RoundedVector3d(rim.Frame.ZAxis).Cross(axis).ScaledLength();
        var axialExcursion = ((RoundedInterval)rim.Radius).TightMultiply(tilt);
        var normalRadius = ((RoundedInterval)cone.RadiusAtOrigin).TightAdd(station.TightMultiply(cone.Slope));
        var minimumSupportRadius = normalRadius.TightSubtract(axialExcursion.TightMultiply(Math.Abs(cone.Slope)));
        var maximumFloorRadius = ((RoundedInterval)rim.Radius).TightAdd(radialOffset);

        // Radius available on the cone is affine in height and the projected radial norm is convex.
        // A positive clearance on both boundary circles therefore holds along every straight ruling.
        var clearance = minimumSupportRadius.TightSubtract(maximumFloorRadius);
        return clearance.IsFinite && clearance.Low > proof;
    }

    // A shared angular clock makes the two endpoint rows differ by axial translation and
    // one positive radial scale. This certifies the rulings of both the short and long patches.
    private static bool MatchTaperedGrooveRulings(ConeSurface3d cone, BSplineCurve bottom, BSplineCurve top, double proof)
    {
        var frame = cone.Frame;
        var axis = frame.ZAxis;
        var start = bottom.ControlPoints[0].OffsetFrom(frame.Origin).Dot(axis);
        var end = top.ControlPoints[0].OffsetFrom(frame.Origin).Dot(axis);
        var startRadius = Math.FusedMultiplyAdd(cone.Slope, start, cone.RadiusAtOrigin);
        var endRadius = Math.FusedMultiplyAdd(cone.Slope, end, cone.RadiusAtOrigin);
        if (!(Math.Min(startRadius, endRadius) > proof && double.IsFinite(Math.Max(startRadius, endRadius))))
            return false;
        var center = frame.Origin.Along(axis, start);
        var displacement = axis.Scale(end - start);
        var growth = (endRadius - startRadius) / startRadius;
        for (var i = 0; i < bottom.ControlPoints.Length; i++)
        {
            var point = bottom.ControlPoints[i];
            var offset = point.OffsetFrom(center);
            var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
            var expected = point.Along(displacement, 1).Along(radial, growth);
            if (!CurveGapQueries.TryBoundPointDistance(expected, top.ControlPoints[i], out var gap) || gap > proof)
                return false;
        }
        return true;
    }
}
