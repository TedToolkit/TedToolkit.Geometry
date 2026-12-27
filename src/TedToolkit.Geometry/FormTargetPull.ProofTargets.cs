// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/round.rs::Round::{of,reach,nearest}
// and target.rs::{walked,separated,look} for complete round walls and their disks.

namespace TedToolkit.Geometry;

public static partial class FormTargetPull
{
    // Validate the entire authored wall. A round label alone does not say
    // where a patch starts or ends, or that trimming left the full turn.
    private static bool TryReadProofWall(BrepFace face, BrepFaceId id, Point3d origin, bool? reversed,
        ClearanceBudget budget, CancellationToken token, ref double size, out ClearancePiece result)
    {
        result = null!;
        var support = face.Surface;
        var box = support.ActiveSurfaceBounds;
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            support.DegreeU != 2 || support.DegreeV != 1 || support.ControlPointCountV != 2 ||
            support.ControlPointCountU != 9 || support.Weights.IsEmpty || box.Min != default)
            return false;
        var height = box.Max.Y;
        Frame3d frame;
        double bottom, top;
        if (face.SurfaceLabel is CylinderFaceLabel rod)
        {
            frame = rod.Frame;
            bottom = top = rod.Radius;
        }
        else if (face.SurfaceLabel is ConeFaceLabel cone)
        {
            frame = cone.Frame;
            bottom = cone.RadiusAtOrigin;
            top = support.ControlPoints[1].OffsetFrom(frame.Origin.Along(frame.ZAxis, height)).Dot(frame.XAxis);
            if (Math.Atan2(top - bottom, height) != cone.HalfAngleRadians)
                return false;
        }
        else
            return false;

        var axis = frame.ZAxis;
        var bound = CertifiedGeometry.Gamma(16);
        if (!(bottom > 1e-12 && top > 1e-12 && height > 1e-12 && double.IsFinite(height + bottom + top) &&
            Math.Abs(axis.LengthSquared - 1) <= bound && Math.Abs(frame.XAxis.LengthSquared - 1) <= bound &&
            Math.Abs(frame.YAxis.LengthSquared - 1) <= bound && Math.Abs(frame.XAxis.Dot(frame.YAxis)) <= bound &&
            Math.Abs(frame.XAxis.Dot(axis)) <= bound && Math.Abs(frame.YAxis.Dot(axis)) <= bound))
            return false;
        try
        {
            var chart = SurfaceOfRevolution3d.CreateCone(frame, bottom, top, height).ToBSplineSurface();
            if (!support.KnotsU.SequenceEqual(chart.KnotsU) || !support.KnotsV.SequenceEqual(chart.KnotsV) ||
                !support.ControlPoints.SequenceEqual(chart.ControlPoints) || !support.Weights.SequenceEqual(chart.Weights))
                return false;
        }
        catch (Exception failure) when (failure is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        var spans = ClearancePatch.ReadSpans(support, origin, budget, token, ref size);
        if (spans is null || !axis.TryGetLengthAndDirection(out _, out var unit))
            return false;
        var center = frame.Origin.OffsetFrom(origin);
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        var errorRadius = 0d;
        var far = 0d;
        foreach (var patch in spans)
            foreach (var p in patch.Hull)
            {
                var h = p.Subtract(center).Dot(unit);
                low = Math.Min(low, h);
                high = Math.Max(high, h);
                far = Math.Max(far, p.Length);
                errorRadius = Math.Max(errorRadius, patch.Widening);
            }
        // Round::of measures heights relative to the cone base. Include the
        // base in the roundoff even if the near face is close to the proof origin.
        var slope = (top - bottom) / height;
        var lost = CertifiedGeometry.Gamma(16) * (center.Length + far);
        var by = errorRadius + CertifiedGeometry.Gamma(8) * far;
        var first = End(low - 2 * by - lost);
        var last = End(high + 2 * by + lost);
        if (!first.At.IsFinite || !last.At.IsFinite || !double.IsFinite(first.Radius + last.Radius))
            return false;
        var wall = new ClearanceFrustum(frame, center, unit, height, bottom, top, first, last);
        result = new(id, [], 0, reversed, default, Spans: spans, Frustum: wall);
        return true;

        (Vector3d At, double Radius) End(double h)
        {
            var delta = h * slope;
            var radius = Math.Abs(bottom + delta) + bound * (bottom + Math.Abs(delta)) + lost;
            return (center.Add(unit.Scale(h)), radius);
        }
    }

    // The end of a primitive uses a complete rational circle in [-r,r]^2.
    // Its reversed bottom trim exchanges the two UV coordinates. Equality of
    // the homogeneous form and its interval prevents a partial arc, a changed
    // weight, or a general quadratic loop from receiving a disk bound.
    private static bool TryReadRoundCap(Brep target, BrepFace face, BrepLoop loop, BrepFaceId id, Point3d origin,
        bool? reversed, ref double size, out ClearancePiece result)
    {
        result = null!;
        var support = face.Surface;
        var box = support.ActiveSurfaceBounds;
        var radius = box.Max.X;
        if (face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            support.DegreeU != 1 || support.DegreeV != 1 || support.ControlPoints.Length != 4 || !support.Weights.IsEmpty ||
            !(radius > 1e-12 && double.IsFinite(radius)) || box.Min != new Point2d(-radius, -radius) ||
            box.Max.Y != radius || loop.TrimCount != 1 ||
            loop.GetTrim(0) is not { Edge: { } edge, ParameterCurve: BSplineCurve { Degree: 2 } curve } trim)
            return false;
        try
        {
            var circle = new Circle3d(Frame3d.Identity, radius).ToBSplineCurve().Reparameterize(target.GetEdge(edge).Interval);
            if (!curve.Knots.SequenceEqual(circle.Knots) || !curve.Weights.SequenceEqual(circle.Weights) ||
                curve.ControlPoints.Length != circle.ControlPoints.Length)
                return false;
            for (var i = 0; i < curve.ControlPoints.Length; i++)
            {
                var p = circle.ControlPoints[i];
                if (curve.ControlPoints[i] != (trim.IsReversed ? new Point3d(p.Y, p.X, 0) : p))
                    return false;
            }
        }
        catch (Exception failure) when (failure is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        var net = support.ControlPoints;
        var u = net[2].OffsetFrom(net[0]).Scale(.5);
        var v = net[1].OffsetFrom(net[0]).Scale(.5);
        var bound = CertifiedGeometry.Gamma(16);
        if (!u.Cross(v).TryGetLengthAndDirection(out _, out var normal) ||
            !(Math.Abs(u.Length / radius - 1) <= bound && Math.Abs(v.Length / radius - 1) <= bound &&
              Math.Abs(u.Dot(v)) <= bound * radius * radius))
            return false;

        var hull = Array.ConvertAll(net.ToArray(), point => point.OffsetFrom(origin));
        var local = hull.Max(p => p.MaximumMagnitude);
        var world = origin.MaximumMagnitude;
        foreach (var p in net)
            world = Math.Max(world, p.MaximumMagnitude);
        var twist = net[3].OffsetFrom(net[1]).Subtract(u.Scale(2)).MaximumMagnitude;
        var error = CertifiedGeometry.Gamma(64) * (world + 1);
        if (!(error < 1 && twist <= 4 * error))
            return false;
        var padding = (twist + error * (1 + local) / (1 - error) + CertifiedGeometry.Gamma(32) * local) *
            (1 + CertifiedGeometry.Gamma(8));
        if (!double.IsFinite(padding))
            return false;
        var middle = net[0].Along(u, 1).Along(v, 1);
        size = Math.Max(size, 3 * (local + padding));
        result = new(id, hull, padding, reversed, normal,
            Disk: new(hull[0].Add(u).Add(v), u, v), Cap: new(middle, normal, radius));
        return true;
    }

    private sealed record ClearanceCap(Point3d Center, Vector3d Axis, double Radius)
    {
        internal BrepClosestPoint? Foot(Point3d point, BrepFaceId id)
        {
            var v = point.OffsetFrom(Center);
            var radial = v.Subtract(Axis.Scale(v.Dot(Axis)));
            var length = radial.Length;
            if (!double.IsFinite(length))
                return null;
            var hit = Center.Along(radial, length > Radius ? Radius / length : 1);
            var gap = point.OffsetFrom(hit).Length;
            return hit.IsFinite && double.IsFinite(gap) ? new BrepClosestPoint(hit, gap, face: id) : null;
        }
    }

    private sealed record ClearanceFrustum(Frame3d Frame, Vector3d Center, Vector3d Axis, double Height, double BaseRadius,
        double TopRadius, (Vector3d At, double Radius) Low, (Vector3d At, double Radius) High)
    {
        // Round::reach is an upper bound on the entire side, including the
        // rounding of both end centers. It never certifies the material side.
        internal double Reach(Vector3d axis)
        {
            var up = 1 + CertifiedGeometry.Gamma(32);
            var length = Math.Sqrt(axis.LengthSquared);
            var across = Axis.Cross(axis).Length * up + CertifiedGeometry.Gamma(32) * length;
            var rounding = CertifiedGeometry.Gamma(16) * Math.Max(Low.At.Length, High.At.Length) * length;
            return rounding + Math.Max(Low.At.Dot(axis) + Low.Radius * across * up,
                High.At.Dot(axis) + High.Radius * across * up);
        }

        // In the axial half-plane the nearest point of the closed support
        // lies on the generator or either end segment. A cap station supplies
        // a direction only. The distance witness below always uses the side.
        internal Vector3d Propose(Vector3d[] points)
        {
            var x = default(Vector3d);
            foreach (var p in points)
                x = x.Add(p);
            x = x.Divide(points.Length);
            var height = High.At.Subtract(Low.At).Dot(Axis);
            var offset = x.Subtract(Low.At);
            var z = offset.Dot(Axis);
            var radial = offset.Subtract(Axis.Scale(z));
            var r = radial.Length;
            var delta = High.Radius - Low.Radius;
            if (z >= 0 && z <= height && height > 0 && r <= Low.Radius + delta * (z / height))
                return default;
            var t = Project(z, r, height, Low.Radius, delta);
            var side = new Point2d(t * height, Low.Radius + t * delta);
            var a = new Point2d(0, Math.Min(r, Low.Radius));
            var b = new Point2d(height, Math.Min(r, High.Radius));
            var end = Gap(a) <= Gap(b) ? a : b;
            var nearest = Gap(side) <= Gap(end) * (1 + 1e-9) ? side : end;
            var foot = Low.At.Add(Axis.Scale(nearest.X));
            if (r > 0)
                foot = foot.Add(radial.Scale(nearest.Y / r));
            return TryClearanceDirection(x.Subtract(foot), out var direction) ? direction : default;

            double Gap(Point2d station) =>
                (z - station.X) * (z - station.X) + (r - station.Y) * (r - station.Y);
        }

        internal BrepClosestPoint? Foot(Point3d point, BrepFaceId id)
        {
            var offset = point.OffsetFrom(Frame.Origin);
            var z = offset.Dot(Axis);
            var across = offset.Subtract(Axis.Scale(z));
            var r = across.Length;
            var step = TopRadius - BaseRadius;
            var t = Project(z, r, Height, BaseRadius, step);
            var radial = r > 0 ? across.Divide(r) : Frame.XAxis;
            var hit = Frame.Origin.Along(Axis, Height * t).Along(radial, BaseRadius + t * step);
            var gap = point.OffsetFrom(hit).Length;
            return hit.IsFinite && double.IsFinite(gap) ? new BrepClosestPoint(hit, gap, face: id) : null;
        }

        internal bool TryNormal(Point3d foot, out Vector3d normal)
        {
            normal = default;
            var v = foot.OffsetFrom(Frame.Origin);
            return v.Subtract(Axis.Scale(v.Dot(Axis))).TryGetLengthAndDirection(out _, out var radial) &&
                radial.Subtract(Axis.Scale((TopRadius - BaseRadius) / Height)).TryGetLengthAndDirection(out _, out normal);
        }

        private static double Project(double z, double r, double height, double radius, double delta)
        {
            var square = height * height + delta * delta;
            return square > 0 ? Math.Clamp((z * height + (r - radius) * delta) / square, 0, 1) : 0;
        }
    }
}
