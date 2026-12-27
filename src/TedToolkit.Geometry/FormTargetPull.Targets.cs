// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/{round,target}.rs and
// solidcore-kernel/src/surface/distance_bound.rs::BezierPatches::{of,piece}.

namespace TedToolkit.Geometry;

public static partial class FormTargetPull
{
    // The analytic support and each positive rational patch give independent
    // upper bounds. A ring's hole is inside the convex hull of the whole ring,
    // so a failed round bound still needs the separate patch hulls.
    private sealed record ClearanceRound(Point3d Origin, Vector3d Center, Vector3d Axis, double Major, double Radius,
        bool ReverseV, Vector3d[][] Patches)
    {
        internal static bool TryRead(BrepFace face, Point3d origin, ref double size,
            out ClearanceRound result, out double widening)
        {
            result = null!;
            widening = 0;
            var support = face.Surface;
            if (face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                support.DegreeU != 2 || support.DegreeV != 2 || support.Weights.IsEmpty ||
                !QuadraticSpans(support.KnotsU, support.ControlPointCountU) ||
                !QuadraticSpans(support.KnotsV, support.ControlPointCountV))
                return false;

            // A label alone cannot certify the reach of an edited chart. Require
            // the complete authored support, including its seam and orientation.
            Frame3d frame;
            double major, radius;
            BSplineSurface canonical;
            switch (face.SurfaceLabel)
            {
                case SphereFaceLabel ball when ball.Radius > 1e-12 && double.IsFinite(ball.Radius):
                    frame = ball.Frame;
                    major = 0;
                    radius = ball.Radius;
                    canonical = SurfaceOfRevolution3d.CreateSphere(frame, radius).ToBSplineSurface();
                    break;
                case TorusFaceLabel ring when ring.MajorRadius > ring.MinorRadius && ring.MinorRadius > 1e-12 &&
                    double.IsFinite(ring.MajorRadius) && ring.TubeStartRadians == 0:
                    frame = ring.Frame;
                    major = ring.MajorRadius;
                    radius = ring.MinorRadius;
                    canonical = SurfaceOfRevolution3d.CreateTorus(frame, major, radius).ToBSplineSurface();
                    break;
                default:
                    return false;
            }
            // A saved frame may have survived a much looser import check.
            // Round::reach assumes an orthonormal support to rounding accuracy.
            var x = frame.XAxis;
            var y = frame.YAxis;
            var z = frame.ZAxis;
            var bound = CertifiedGeometry.Gamma(16);
            if (!(Math.Abs(x.LengthSquared - 1) <= bound && Math.Abs(y.LengthSquared - 1) <= bound &&
                Math.Abs(z.LengthSquared - 1) <= bound && Math.Abs(x.Dot(y)) <= bound &&
                Math.Abs(x.Dot(z)) <= bound && Math.Abs(y.Dot(z)) <= bound))
                return false;
            var reverse = !SameNet(canonical);
            if (reverse && (major > 0 || !SameNet(canonical.ReverseV())))
                return false;
            var center = frame.Origin.OffsetFrom(origin);
            if (!center.IsFinite || !frame.ZAxis.TryGetLengthAndDirection(out _, out var axis))
                return false;

            // Each internal station already has degree multiplicity. No knot
            // insertion or restriction contributes to the coefficient error.
            var points = new Vector3d[support.ControlPoints.Length];
            var net = 0d;
            var error = 0d;
            var least = double.PositiveInfinity;
            var largest = 0d;
            for (var i = 0; i < points.Length; i++)
            {
                var weight = support.Weights[i];
                var value = support.ControlPoints[i].OffsetFrom(default).Scale(weight);
                var translation = origin.OffsetFrom(default).Scale(weight);
                if (!(weight > 0 && double.IsFinite(weight)))
                    return false;
                var point = value.Subtract(translation).Divide(weight);
                if (!point.IsFinite)
                    return false;
                net = Math.Max(net, Math.Max(value.MaximumMagnitude, weight));
                error = Math.Max(error, CertifiedGeometry.Gamma(2) * (value.MaximumMagnitude + translation.MaximumMagnitude));
                least = Math.Min(least, weight);
                largest = Math.Max(largest, point.MaximumMagnitude);
                points[i] = point;
            }
            var form = CertifiedGeometry.Gamma(32) * (2 * net + frame.Origin.MaximumMagnitude);
            error += form * (1 + origin.MaximumMagnitude) * (1 + CertifiedGeometry.Gamma(2));
            if (!(least > error))
                return false;
            widening = (error * (1 + largest) / (least - error) + CertifiedGeometry.Gamma(2) * largest) *
                (1 + CertifiedGeometry.Gamma(8));
            if (!double.IsFinite(widening))
                return false;
            foreach (var p in points)
                size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z) + 3 * widening);

            var patches = new List<Vector3d[]>();
            var countV = support.ControlPointCountV;
            for (var u = 0; u + 2 < support.ControlPointCountU; u += 2)
                for (var v = 0; v + 2 < countV; v += 2)
                {
                    var hull = new Vector3d[9];
                    for (var i = 0; i < 3; i++)
                        Array.Copy(points, (u + i) * countV + v, hull, 3 * i, 3);
                    patches.Add(hull);
                }
            result = new(frame.Origin, center, axis, major, radius, reverse, [.. patches]);
            return true;

            bool SameNet(BSplineSurface other) =>
                support.KnotsU.SequenceEqual(other.KnotsU) && support.KnotsV.SequenceEqual(other.KnotsV) &&
                support.ControlPoints.SequenceEqual(other.ControlPoints) && support.Weights.SequenceEqual(other.Weights);

            static bool QuadraticSpans(ReadOnlySpan<double> knots, int count)
            {
                if (count < 3 || count > 9 || count % 2 == 0 || knots.Length != count + 3 ||
                    knots[0] != knots[1] || knots[^1] != knots[^2])
                    return false;
                for (var i = 1; i < count; i += 2)
                    if (knots[i] != knots[i + 1] || !(knots[i + 1] < knots[i + 2]))
                        return false;
                return true;
            }
        }

        // Round::reach, with the translation allowance even when a tiny target
        // is far from the local origin used by the proof.
        internal double Reach(Vector3d direction)
        {
            var length = Math.Sqrt(direction.LengthSquared);
            var up = 1 + CertifiedGeometry.Gamma(32);
            var rounding = CertifiedGeometry.Gamma(16) * Center.Length * length;
            var reach = Radius * length;
            if (Major > 0)
            {
                var across = Axis.Cross(direction).Length * up + CertifiedGeometry.Gamma(32) * length;
                reach += Major * across;
            }
            return rounding + (Center.Dot(direction) + reach * up);
        }

        // Round::nearest proposes a direction from outside the convex hull.
        // The flat disk over a torus hole gives a plane but never a witness.
        internal bool TryDirection(Vector3d middle, out Vector3d direction)
        {
            direction = default;
            var foot = Center;
            if (Major > 0)
            {
                var off = middle.Subtract(Center);
                var up = off.Dot(Axis);
                var radial = off.Subtract(Axis.Scale(up));
                var across = radial.Length;
                if (across <= Major)
                {
                    if (!(Math.Abs(up) > Radius))
                        return false;
                    foot = middle.Subtract(Axis.Scale(up - Math.CopySign(Radius, up)));
                    return TryClearanceDirection(middle.Subtract(foot), out direction);
                }
                foot = Center.Add(radial.Scale(Major / across));
            }
            var by = middle.Subtract(foot);
            var distance = by.Length;
            if (!(distance > Radius))
                return false;
            foot = foot.Add(by.Scale(Radius / distance));
            return TryClearanceDirection(middle.Subtract(foot), out direction);
        }

        internal bool TryNormal(Point3d foot, out Vector3d normal)
        {
            var off = foot.OffsetFrom(Origin);
            if (Major > 0)
            {
                var across = off.Subtract(Axis.Scale(off.Dot(Axis)));
                if (!across.TryGetLengthAndDirection(out _, out var radial))
                {
                    normal = default;
                    return false;
                }
                off = off.Subtract(radial.Scale(Major));
            }
            if (!off.TryGetLengthAndDirection(out _, out normal))
                return false;
            if (ReverseV)
                normal = normal.Scale(-1);
            return true;
        }
    }
}
