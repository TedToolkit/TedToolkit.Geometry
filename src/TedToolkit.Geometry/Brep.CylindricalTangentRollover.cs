// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cylinder_section, cylinder_rollover_supports, and offset_meet in blend/fillet_tangent_rollover.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TrySelectCylindricalRollover(BrepBlendEdgeOffsets offsets, BrepEdge guide, Point3d begin, Point3d end,
        Vector3d axis, Point3d midpoint, double tangencyToleranceRadians, CancellationToken cancellationToken,
        out WholeTangentRolloverSelection selection)
    {
        selection = default;
        if (!ReadSupport(offsets.FirstFace, out var first, out var firstInward) ||
            !ReadSupport(offsets.SecondFace, out var second, out var secondInward) ||
            first is RolloverLine && second is RolloverLine)
            return false;
        if (!TryMeetRolloverOffsets(first, offsets.FirstOffset, second, offsets.SecondOffset, axis, Tolerance,
                out var center, out var crossingSine))
            return true;

        // The section is constant along exactly parallel profiles. Allow for the angular error of the
        // recognized axes, amplified at the offset intersection by the inverse crossing sine.
        var drift = end.OffsetFrom(begin).Length * WholeRolloverDirectionTolerance * (3 + 2 / crossingSine);
        selection = new(FindSide(offsets.FirstFace, first, firstInward, offsets.FirstOffset),
            FindSide(offsets.SecondFace, second, secondInward, offsets.SecondOffset));
        return true;

        bool ReadSupport(BrepFaceId id, out RolloverProfile profile, out Vector3d inward)
        {
            profile = null!;
            inward = default;
            if (ReadRolloverOccurrence(id, offsets.Edge) is not { } use ||
                !TryGetEdgeUseBinormal(use, guide.Interval.Midpoint, new(id, false), out var frame,
                    projectWhenTrimMissing: true))
                return false;
            inward = frame.Binormal;
            var face = GetFace(id);
            if (ReadJoinPlane(face) is { } plane && ReadSectionNormal(plane, axis, out var normal))
            {
                var height = plane.Origin.OffsetFrom(midpoint).Dot(normal);
                profile = new RolloverLine(normal, height);
                return Math.Abs(height) <= Tolerance;
            }
            if (ReadRolloverCylinder(face, axis, midpoint, frame.FaceNormal) is not { } cylinder ||
                Math.Abs(cylinder.Center.Length - cylinder.Radius) > Tolerance)
                return false;
            profile = cylinder;
            return true;
        }

        WholeTangentRolloverSupport? FindSide(BrepFaceId face, RolloverProfile profile, Vector3d inward, double offset)
        {
            if (!profile.TryContact(center, offset, out var contact) ||
                !profile.TryTravelDirection(axis, contact, Tolerance, out var tangent) || tangent.Dot(inward) <= .5)
                return null;

            var reach = profile.Travel(axis, tangent, contact);
            var distance = double.PositiveInfinity;
            BrepEdgeId? closest = null;
            foreach (var edge in GetFaceEdgeIds(face))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (edge == offsets.Edge || !TryReadFullSpanRolloverEdge(edge, begin, end, axis, midpoint, out var position) ||
                    !profile.Contains(position, Tolerance))
                    continue;
                var along = profile.Travel(axis, tangent, position);
                if (along > Tolerance && along < distance)
                {
                    distance = along;
                    closest = edge;
                }
            }
            return closest is { } nearest && reach > distance + Tolerance + drift
                ? ReadPrismaticRolloverDestination(face, nearest, offset, axis, tangencyToleranceRadians)
                : null;
        }
    }

    private static RolloverCircle? ReadRolloverCylinder(BrepFace face, Vector3d axis, Point3d origin, Vector3d normal)
    {
        if (face.ProceduralBlend is not null)
            return null;
        var surface = face.Surface;
        Frame3d frame;
        double radius;
        if (face.SurfaceLabel is CylinderFaceLabel cylinder)
        {
            frame = cylinder.Frame;
            radius = cylinder.Radius;
        }
        else
        {
            // On a recognized circular extrusion the generator is straight. Equal endpoint radii
            // certify that this generator is parallel to the revolution axis.
            if (AnalyticRevolutionExtension.Recognize(surface) is not { Generator: null } revolution)
                return null;
            frame = revolution.Frame;
            var domain = surface.ActiveSurfaceBounds;
            var first = surface.Evaluate(domain.Min.X, domain.Min.Y);
            var last = revolution.AlongU
                ? surface.Evaluate(domain.Min.X, domain.Max.Y)
                : surface.Evaluate(domain.Max.X, domain.Min.Y);
            radius = first.OffsetFrom(frame.Origin).Dot(frame.XAxis);
            var otherRadius = last.OffsetFrom(frame.Origin).Dot(frame.XAxis);
            var allowance = 1e-10 * radius + 7.105427357601002e-15 * Math.Max(first.MaximumMagnitude, last.MaximumMagnitude);
            if (!(Math.Abs(radius - otherRadius) <= allowance))
                return null;
        }
        if (!(radius > 0 && double.IsFinite(radius) && axis.Cross(frame.ZAxis).Length <= WholeRolloverDirectionTolerance))
            return null;
        var relative = frame.Origin.OffsetFrom(origin);
        var center = relative.Subtract(axis.Scale(relative.Dot(axis)));
        var alignment = -center.Dot(normal);
        return alignment != 0 && double.IsFinite(alignment) ? new(center, radius, Math.Sign(alignment)) : null;
    }

    private static bool TryMeetRolloverOffsets(RolloverProfile first, double firstOffset, RolloverProfile second,
        double secondOffset, Vector3d axis, double tolerance, out Vector3d center, out double crossingSine)
    {
        center = default;
        crossingSine = default;
        if (first is RolloverLine)
            (first, firstOffset, second, secondOffset) = (second, secondOffset, first, firstOffset);
        if (first is not RolloverCircle a)
            return false;
        var radius = a.OffsetRadius(firstOffset);
        if (!(radius > tolerance))
            return false;

        Vector3d foot;
        Vector3d perpendicular;
        double square;
        if (second is RolloverLine line)
        {
            var along = line.Height + secondOffset - line.Normal.Dot(a.Center);
            var distance = Math.Abs(along);
            square = (radius - distance) * (radius + distance);
            foot = a.Center.Add(line.Normal.Scale(along));
            perpendicular = axis.Cross(line.Normal);
        }
        else
        {
            var b = (RolloverCircle)second;
            var other = b.OffsetRadius(secondOffset);
            if (!(other > tolerance &&
                  b.Center.Subtract(a.Center).TryGetLengthAndDirection(out var distance, out var direction) &&
                  distance > tolerance))
                return false;
            var along = (distance + (radius - other) * (radius + other) / distance) * .5;
            square = (radius - Math.Abs(along)) * (radius + Math.Abs(along));
            foot = a.Center.Add(direction.Scale(along));
            perpendicular = axis.Cross(direction);
        }
        if (!(square >= 0 && double.IsFinite(square)))
            return false;
        var shift = perpendicular.Scale(Math.Sqrt(square));
        var near = foot.Add(shift);
        var far = foot.Subtract(shift);
        var shorter = near.Length;
        var longer = far.Length;
        if (!(Math.Abs(shorter - longer) > tolerance))
            return false;
        center = shorter < longer ? near : far;
        if (!first.TryNormal(center, out var n0) || !second.TryNormal(center, out var n1))
            return false;
        crossingSine = Math.Abs(axis.Dot(n0.Cross(n1)));
        return crossingSine > 0;
    }

    // Profiles are expressed as vectors relative to the guide midpoint, in its normal plane.
    private abstract record RolloverProfile
    {
        internal abstract bool Contains(Vector3d point, double tolerance);
        internal abstract bool TryNormal(Vector3d point, out Vector3d normal);
        internal abstract bool TryContact(Vector3d center, double offset, out Vector3d contact);
        internal abstract bool TryTravelDirection(Vector3d axis, Vector3d towards, double tolerance, out Vector3d tangent);
        internal abstract double Travel(Vector3d axis, Vector3d tangent, Vector3d point);
    }

    private sealed record RolloverLine(Vector3d Normal, double Height) : RolloverProfile
    {
        internal override bool Contains(Vector3d point, double tolerance) => Math.Abs(point.Dot(Normal) - Height) <= tolerance;

        internal override bool TryNormal(Vector3d point, out Vector3d normal)
        {
            normal = Normal;
            return true;
        }

        internal override bool TryContact(Vector3d center, double offset, out Vector3d contact)
        {
            contact = center.Subtract(Normal.Scale(offset));
            return contact.IsFinite;
        }

        internal override bool TryTravelDirection(Vector3d axis, Vector3d towards, double tolerance, out Vector3d tangent)
        {
            tangent = axis.Cross(Normal);
            var sign = tangent.Dot(towards);
            tangent = tangent.Scale(Math.CopySign(1, sign));
            return Math.Abs(sign) > tolerance;
        }

        internal override double Travel(Vector3d axis, Vector3d tangent, Vector3d point) => point.Dot(tangent);
    }

    private sealed record RolloverCircle(Vector3d Center, double Radius, double Side) : RolloverProfile
    {
        internal double OffsetRadius(double offset) => Radius + Side * offset;

        internal override bool Contains(Vector3d point, double tolerance) =>
            Math.Abs(point.Subtract(Center).Length - Radius) <= tolerance;

        internal override bool TryNormal(Vector3d point, out Vector3d normal) =>
            point.Subtract(Center).TryNormalizeDirection(out normal);

        internal override bool TryContact(Vector3d center, double offset, out Vector3d contact)
        {
            contact = default;
            if (!TryNormal(center, out var normal))
                return false;
            contact = Center.Add(normal.Scale(Radius));
            return contact.IsFinite;
        }

        internal override bool TryTravelDirection(Vector3d axis, Vector3d towards, double tolerance, out Vector3d tangent)
        {
            tangent = default;
            if (!TryNormal(default, out var from) || !TryNormal(towards, out var to))
                return false;
            var ccw = axis.Cross(from);
            var sine = ccw.Dot(to);
            tangent = ccw.Scale(Math.CopySign(1, sine));
            return Math.Abs(sine) * Radius > tolerance;
        }

        internal override double Travel(Vector3d axis, Vector3d tangent, Vector3d point)
        {
            if (!TryNormal(default, out var from) || !TryNormal(point, out var to))
                return double.NaN;
            var angle = Math.Atan2(tangent.Dot(to), from.Dot(to));
            return Radius * (angle < 0 ? angle + Math.Tau : angle);
        }
    }
}
