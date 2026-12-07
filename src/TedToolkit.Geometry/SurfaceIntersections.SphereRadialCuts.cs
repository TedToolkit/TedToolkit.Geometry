namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class OffAxisSphereRadialTrace
    {
        private void AddSphereCuts()
        {
            var angles = sphere.Angles;
            AddMeridian(0, _sphereBoundaries, true);
            if (angles.Width < Math.Tau)
                AddMeridian(angles.Width, _sphereBoundaries, false);
            AddLatitude(angles.V.Min, _sphereBoundaries);
            AddLatitude(angles.V.Max, _sphereBoundaries);
            for (var u = ConicSplineForm.QuarterTurn; u < angles.Width; u += ConicSplineForm.QuarterTurn)
                AddMeridian(u, _sphereKnots, false);
            if (angles.V.Min < 0 && angles.V.Max > 0)
                AddLatitude(0, _sphereKnots);
        }

        private void AddMeridian(double angle, List<SphereBoundaryCut> cuts, bool seam)
        {
            var (s, c) = Math.SinCos(angle);
            var outward = sphere.Frame.XAxis.Scale(c).Add(sphere.Frame.YAxis.Scale(s));
            AddSphereRing(center, radial.Frame.ToLocal(outward.Scale(sphereRadius)),
                radial.Frame.ToLocal(sphere.Frame.ZAxis.Scale(sphereRadius)), cuts, seam, true);
        }

        private void AddLatitude(double angle, List<SphereBoundaryCut> cuts)
        {
            var (s, c) = Math.SinCos(angle);
            var z = radial.Frame.ToLocal(sphere.Frame.ZAxis);
            var ring = center.Along(z, sphereRadius * s);
            if (Math.Abs(angle) >= Math.PI / 2 - AngularRoundoff)
            {
                var sign = angle < 0 ? -1 : 1;
                AddSphereEvent(ring, cuts, true, sign);
            }
            else
            {
                var radius = sphereRadius * c;
                AddSphereRing(ring, radial.Frame.ToLocal(sphere.Frame.XAxis.Scale(radius)),
                    radial.Frame.ToLocal(sphere.Frame.YAxis.Scale(radius)), cuts, false, false);
            }
        }

        private void AddSphereRing(Point3d ring, Vector3d x, Vector3d y,
            List<SphereBoundaryCut> cuts, bool seam, bool half)
        {
            var baseRadius = radial.Radius(ring.Z);
            var origin = new Vector3d(ring.X, ring.Y, baseRadius);
            var u = new Vector3d(x.X, x.Y, radial.Slope * x.Z);
            var v = new Vector3d(y.X, y.Y, radial.Slope * y.Z);
            foreach (var angle in CircleQuadricAngles(origin, u, v))
            {
                var (s, c) = Math.SinCos(angle);
                if (half && c <= AngularRoundoff)
                    continue;
                AddSphereEvent(ring.Along(x, c).Along(y, s), cuts, seam, 0);
            }
        }

        private void AddSphereEvent(Point3d hit, List<SphereBoundaryCut> cuts, bool seam, int pole)
        {
            var distance = double.Hypot(hit.X, hit.Y);
            if (!(distance > RadialRoundoff) || !SectionContains(radial.Heights, hit.Z))
                return;
            if (pole != 0 && Math.Abs(distance - radial.Radius(hit.Z)) > 4 * RadialRoundoff)
                return;
            var angle = NormalizeSectionAngle(Math.Atan2(hit.Y, hit.X));
            var (sine, cosine) = Math.SinCos(angle);
            var projected = Math.FusedMultiplyAdd(center.X, cosine, center.Y * sine);
            var difference = hit.Z - StationAt(projected);
            var branch = Math.Abs(difference) <= 4 * RadialRoundoff ? 0 : Math.Sign(difference);
            cuts.Add(new(new(angle, seam), branch, pole));
        }
    }
}
