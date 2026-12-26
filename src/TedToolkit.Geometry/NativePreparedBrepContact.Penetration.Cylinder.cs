// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/contact.rs::candidate_separating_cylinders,
// body_inside_cylinder, planar_trim_certifies and cylindrical_depth.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    private sealed record DepthCylinder(Point3d Origin, Vector3d Axis, double Radius, bool ParallelWall,
        DepthAxialCore? Core);

    // A label supplies the candidate. Check the wall and both trimmed caps, since
    // the rectangular control hulls of all three overshoot the circular section.
    private static DepthCylinder? ReadDepthCylinder(Brep target, double band, PenetrationWork work)
    {
        work.Poll();
        if (target.Faces.Length != 3 || target.Faces[0].Surface.DomainV is not (0, var height) ||
            !(height > 1e-12 && double.IsFinite(height)))
            return null;

        Frame3d frame;
        double bottom, top;
        switch (target.Faces[0].SurfaceLabel)
        {
            case CylinderFaceLabel cylinder:
                frame = cylinder.Frame;
                bottom = top = cylinder.Radius;
                break;
            case ConeFaceLabel cone when cone.Frame == Frame3d.Identity &&
                target.Faces[0].Surface.ControlPoints.Length >= 2:
                frame = cone.Frame;
                bottom = cone.RadiusAtOrigin;
                top = target.Faces[0].Surface.ControlPoints[1].X;
                break;
            default:
                return null;
        }
        if (!frame.Origin.IsFinite || frame.CheckAxes() != FrameAxisIssues.None ||
            !(bottom > 1e-12 && double.IsFinite(bottom) && top > 1e-12 && double.IsFinite(top)) ||
            !HasCylinderNet(target, frame, bottom, top, height, work))
            return null;

        var axis = frame.ZAxis;
        if (!WallRadii(target.Faces[0].Surface, frame.Origin, axis, work, out var wall))
            return null;
        var radius = wall.High;
        for (var i = 1; i <= 2; i++)
        {
            work.Poll();
            var cap = target.Faces[i];
            var chart = cap.Surface;
            var trim = target.GetLoop(cap.Loops[0]).GetTrim(0).ParameterCurve;
            if (cap.Plane is not null || chart.DegreeU != 1 || chart.DegreeV != 1 ||
                chart.ControlPoints.Length != 4 || !chart.Weights.IsEmpty ||
                !CertifiedCurveSegments.TryReadProfile(trim, new(trim.DomainStart, trim.DomainEnd), out var spans))
                return null;

            // In homogeneous UV, lift the rim by the affine part of the bilinear cap.
            // The omitted mixed term is bounded by its corner coefficient everywhere
            // on [0,1]². The affine image of the disk lies in the convex hull of its rim.
            if (spans.Count == 0)
                return null;
            var p = chart.ControlPoints;
            var corner = new RoundedVector3d(p[0]);
            var du = new RoundedVector3d(p[2]) - corner;
            var dv = new RoundedVector3d(p[1]) - corner;
            var mixed = (new RoundedVector3d(p[3]) - new RoundedVector3d(p[1]) - du).Length();
            var (u0, u1) = chart.DomainU;
            var (v0, v1) = chart.DomainV;
            foreach (var span in spans)
            {
                work.Poll();
                for (var j = 0; j < span.Length; j++)
                {
                    var (x, y, _, w) = span[j];
                    var u = (x - w * u0) / ((Interval)u1 - u0);
                    var v = (y - w * v0) / ((Interval)v1 - v0);
                    var lifted = corner * w + du * u + dv * v;
                    span[j] = new(lifted.X, lifted.Y, lifted.Z, w);
                }
                if (!SpanRadii(span, frame.Origin, axis, out var rim))
                    return null;
                radius = Math.Max(radius, (rim + mixed).High);
            }
        }
        var core = ReadAxialCore(target, frame, wall.Low, height, band, work);
        return double.IsFinite(radius) ? new(frame.Origin, axis, radius, bottom == top, core) : null;
    }

    // A retained label on an edited body may no longer describe a constructible solid.
    private static bool HasCylinderNet(Brep target, Frame3d frame, double bottom, double top, double height,
        PenetrationWork work)
    {
        Brep reference;
        try
        {
            reference = BrepPrimitives.CreateCone(frame, bottom, top, height);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
        return MatchesSolid(target, reference, work);
    }

    // A ball inside the target also lies in its enclosing infinite cylinder.
    // The two parallel axes differ by a constant perpendicular displacement.
    // Never snap a small cone angle to zero or rely on a label for a lower radius.
    private static double CylindricalDepth(Face source, DepthCylinder? target, PenetrationWork work)
    {
        if (target is not { ParallelWall: true } || source.Body.GetFace(source.Id).SurfaceLabel is not CylinderFaceLabel label)
            return double.PositiveInfinity;
        var axis = label.Frame.ZAxis;
        if ((axis != target.Axis && axis != target.Axis.Scale(-1)) ||
            !WallRadii(source.NaturalSurface, label.Frame.Origin, axis, work, out var wall))
            return double.PositiveInfinity;

        var offset = new RoundedVector3d(label.Frame.Origin) - new RoundedVector3d(target.Origin);
        var normal = new RoundedVector3d(axis);
        var shift = offset.Cross(normal).Length() / normal.Length();
        var upper = (target.Radius + shift - wall.Low).High;
        return double.IsFinite(upper) ? Math.Max(0, upper) : double.PositiveInfinity;
    }

    // In a ruled chart with identical weights at both stations, the change in
    // radial vector is a convex combination of the projected control differences.
    private static bool WallRadii(BSplineSurface wall, Point3d origin, Vector3d axis, PenetrationWork work,
        out Interval radii)
    {
        radii = default;
        if (wall.DegreeU != 2 || wall.DegreeV != 1 || wall.ControlPointCountV != 2 ||
            wall.ControlPointCountU > 32 || wall.HasInteriorBreaks || wall.Weights.IsEmpty ||
            wall.KnotsU[0] != wall.DomainU.Start || wall.KnotsU[^1] != wall.DomainU.End ||
            wall.KnotsU[1] != wall.DomainU.Start || wall.KnotsU[^2] != wall.DomainU.End)
            return false;

        var direction = new RoundedVector3d(axis);
        var points = new Point3d[wall.ControlPointCountU];
        var weights = new double[points.Length];
        var drift = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            work.Poll();
            points[i] = wall.ControlPoints[2 * i];
            weights[i] = wall.Weights[2 * i];
            if (weights[i] != wall.Weights[2 * i + 1])
                return false;
            var step = new RoundedVector3d(wall.ControlPoints[2 * i + 1]) - new RoundedVector3d(points[i]);
            drift = Math.Max(drift, (step.Cross(direction).Length() / direction.Length()).High);
        }

        var rim = new BSplineCurve(2, points, wall.KnotsU, weights);
        if (!CertifiedCurveSegments.TryReadProfile(rim, new(rim.DomainStart, rim.DomainEnd), out var spans))
            return false;
        var range = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        foreach (var span in spans)
        {
            work.Poll();
            if (!SpanRadii(span, origin, axis, out var bounds))
                return false;
            range = range.Hull(bounds);
        }
        radii = range + new Interval(-drift, drift);
        return spans.Count > 0 && radii.IsFinite;
    }

    // Squared radius is |(H - O W) × A|² / (W² |A|²). Positive denominator
    // coefficients enclose the ratio in the hull of coefficient ratios. The
    // binomial divisor of each product row cancels between numerator and weight.
    private static bool SpanRadii(RoundedSplineControl[] controls, Point3d origin, Vector3d axis, out Interval result)
    {
        result = default;
        var degree = controls.Length - 1;
        if (degree is < 0 or > 2)
            return false;
        var direction = new RoundedVector3d(axis);
        var centre = new RoundedVector3d(origin);
        Span<RoundedVector3d> radial = stackalloc RoundedVector3d[3];
        for (var i = 0; i <= degree; i++)
        {
            var (x, y, z, weight) = controls[i];
            radial[i] = (new RoundedVector3d(x, y, z) - centre * weight).Cross(direction);
        }

        var square = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        for (var k = 0; k <= 2 * degree; k++)
        {
            Interval numerator = 0, denominator = 0;
            for (var i = Math.Max(0, k - degree); i <= Math.Min(k, degree); i++)
            {
                var j = k - i;
                var coefficient = (double)RoundedBernstein.Binomial(degree, i) * RoundedBernstein.Binomial(degree, j);
                numerator += radial[i].Dot(radial[j]) * coefficient;
                denominator += controls[i].Weight * controls[j].Weight * coefficient;
            }
            if (!(denominator.Low > 0))
                return false;
            square = square.Hull(numerator / denominator);
        }
        var ratio = square / direction.LengthSquared();
        if (!ratio.IsFinite || ratio.High < 0)
            return false;
        result = Root(ratio);
        return result.IsFinite;
    }
}
