// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic support witnesses in SolidCore's offset/curve_on_surfaces/analytic.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static SupportProof? CreatePlaneSupport(PlanarSurface3d plane, Bounds2d? domain)
    {
        var u = Vector.From(plane.AxisU);
        var v = Vector.From(plane.AxisV);
        var cross = u.Cross(v);
        var determinant = cross.SquaredLength;
        if (!(determinant.Low > 0 && double.IsFinite(determinant.High)))
            return null;
        var normal = cross / Vector.SquareRoot(determinant);
        // Dual axes give the orthogonal foot's parameters even for a skew chart.
        var dualU = v.Cross(cross) / determinant;
        var dualV = cross.Cross(u) / determinant;
        var normU = SupportNorm(u);
        var normV = SupportNorm(v);

        return new(plane.Origin, (span, a, b, tol, _) =>
        {
            if (!span.TryRead(a, b, out var curve) ||
                !span.TryReadPoint(a, a, out var start) || !span.TryReadPoint(b, b, out var end))
                return default;

            var endpoint = Math.Max(start.Dot(normal).Magnitude, end.Dot(normal).Magnitude);
            var residual = curve.Dot(normal);
            var error = Math.Min(residual[0].Magnitude,
                ((Interval)endpoint + SupportChordError(a, b, residual[2].Magnitude)).High);
            if (domain is { } bounds)
            {
                var slackU = SupportOutside(curve.Read(0).Dot(dualU), bounds.U) * normU;
                var slackV = SupportOutside(curve.Read(0).Dot(dualV), bounds.V) * normV;
                error = ((Interval)error + slackU + slackV).High;
            }
            return new(error <= tol, endpoint > tol);
        });
    }

    private static SupportProof? CreateRadialSupport(Frame3d frame, double radius, double slope, Bounds2d? domain)
    {
        var authoredX = Vector.From(frame.XAxis);
        var authoredY = Vector.From(frame.YAxis);
        var authoredZ = Vector.From(frame.ZAxis);
        var zLength = Vector.SquareRoot(authoredZ.SquaredLength);
        if (!(zLength.Low > 0))
            return null;
        var z = authoredZ / zLength;
        var flatX = authoredX - z * authoredX.Dot(z);
        var xLength = Vector.SquareRoot(flatX.SquaredLength);
        if (!(xLength.Low > 0))
            return null;
        var x = flatX / xLength;
        var y = z.Cross(x);
        // Bound the distance from a witness on the orthonormal surrogate to the same parameters on the authored chart.
        var axisError = SupportNorm(authoredZ - z);
        var radialError = (Interval)SupportNorm(authoredX - x) + SupportNorm(authoredY - y);
        var clampSpeed = (Interval)SupportNorm(authoredZ) +
            ((Interval)SupportNorm(authoredX) + SupportNorm(authoredY)) * Math.Abs(slope);

        return new(frame.Origin, (span, a, b, tol, _) =>
        {
            if (!span.TryRead(a, b, out var curve) ||
                !span.TryReadPoint(a, a, out var start) || !span.TryReadPoint(b, b, out var end))
                return default;

            var height = curve.Dot(z);
            var expected = (IntervalTaylor)(Interval)radius + height * slope;
            // Either sign selects a real generator. A fixed sign on the piece keeps its residual differentiable.
            var sign = expected[0].High < 0 ? -1.0 : 1.0;
            var radial = curve - (IntervalTaylorVector)z * height;
            var squared = radial.SquaredLength();
            var signed = expected * sign;
            var residual = (Vector.SquareRoot(squared[0]) - signed[0]).Magnitude;
            var endA = RadialDistance(start, z, radius, slope, sign);
            var endB = RadialDistance(end, z, radius, slope, sign);
            var endpoint = Math.Max(endA.Magnitude, endB.Magnitude);
            if (squared[0].Low > 0)
            {
                var phi = squared.Sqrt() - signed;
                residual = Math.Min(residual, ((Interval)endpoint + SupportChordError(a, b, phi[2].Magnitude)).High);
            }

            var slack = radialError * expected[0].Magnitude + (Interval)axisError * height[0].Magnitude;
            if (domain is { } bounds)
                slack += SupportOutside(height[0], bounds.V) * clampSpeed;
            return new(((Interval)residual + slack).High <= tol);
        });
    }

    // Adapts the straight ruling case of cone_curve_gap_bound in query/curve_surface_gap/cone_residual.rs.
    private static bool TryCertifyConeRuling(ICurve3d curve, ConeSurface3d cone, Bounds2d domain,
        ParameterInterval range, double tolerance)
    {
        if (curve is not LineSegment3d)
        {
            if (curve is not BSplineCurve { Degree: 1, IsClamped: true } spline || spline.ControlPoints.Length != 2)
                return false;
            var weights = spline.Weights;
            // Evaluation scales both weights by their maximum before using the basis.
            if (!weights.IsEmpty && Math.Min(weights[0], weights[1]) / Math.Max(weights[0], weights[1]) == 0)
                return false;

            var knotWidth = spline.DomainEnd - spline.DomainStart;
            if (!(knotWidth > 0 && double.IsFinite(knotWidth)))
                return false;
            var controls = spline.ControlPoints;
            var magnitude = Math.Max(controls[0].MaximumMagnitude, controls[1].MaximumMagnitude);
            // The positive linear basis sums to one before rounding. Allow for its knot arithmetic,
            // rational denominator and divisions, and the world-coordinate products and sum before clamping.
            var roundedSum = (Interval)1 + CertifiedGeometry.Gamma(8) + 4 * double.Epsilon;
            var worldAccumulation = roundedSum * magnitude + 4 * double.Epsilon;
            if (!double.IsFinite(worldAccumulation.High))
                return false;
        }

        var width = ((Interval)domain.U.Max - domain.U.Min).High;
        if (!(width < Math.PI) || !CertifiedCurveSegments.TrySinCos(domain.U.Min, out var lower) ||
            !CertifiedCurveSegments.TrySinCos(domain.U.Max, out var upper))
            return false;

        var frame = cone.Frame;
        var spans = CurveTaylorSpan.ReadLiftCurve(curve, range, frame.Origin);
        if (spans.Length != 1 || !spans[0].TryReadPoint(range.Min, range.Min, out var start) ||
            !spans[0].TryReadPoint(range.Max, range.Max, out var end))
            return false;

        var x = Vector.From(frame.XAxis);
        var y = Vector.From(frame.YAxis);
        // The cone evaluator uses the authored cross product as its axial basis.
        var z = Vector.From(frame.XAxis.Cross(frame.YAxis));
        var cross = x.Cross(y);
        var determinant = z.Dot(cross);
        if (!(determinant.Low > 0 && double.IsFinite(determinant.High)))
            return false;
        var dualX = y.Cross(z) / determinant;
        var dualY = z.Cross(x) / determinant;
        var dualZ = cross / determinant;

        var sx = start.Dot(dualX);
        var sy = start.Dot(dualY);
        var ex = end.Dot(dualX);
        var ey = end.Dot(dualY);
        if (!InsideSector(sx, sy) || !InsideSector(ex, ey))
            return false;

        var startHeight = start.Dot(dualZ);
        var endHeight = end.Dot(dualZ);
        var height = startHeight.Hull(endHeight);
        var radii = (Interval)cone.RadiusAtOrigin + height * cone.Slope;
        if (!(height.Low >= domain.V.Min && height.High <= domain.V.Max &&
              radii.Low > 0 && double.IsFinite(radii.High)))
            return false;
        var firstV = Vector.Middle(startHeight);
        var lastV = Vector.Middle(endHeight);
        if (!(firstV >= startHeight.Low && firstV <= startHeight.High &&
              lastV >= endHeight.Low && lastV <= endHeight.High))
            return false;

        // Atan2 only selects a witness. Its actual angle and the point on that ruling are enclosed below.
        var angle = Math.Atan2(Vector.Middle(sy.Hull(ey)), Vector.Middle(sx.Hull(ex)));
        angle += Math.Round((domain.U.Midpoint - angle) / Math.Tau) * Math.Tau;
        if (!(angle > domain.U.Min && angle < domain.U.Max) || !CertifiedCurveSegments.TrySinCos(angle, out var trig))
            return false;

        var radial = x * trig.Cos + y * trig.Sin;
        // The exact curve and ruling interpolate their endpoints. Account for rounding of the evaluated ruling.
        var distance = Math.Max(SupportNorm(start - RulingPoint(firstV)), SupportNorm(end - RulingPoint(lastV)));
        var rounding = BoundConeRulingEvaluation(cone, x, y, z, radial, height, radii, angle);
        return ((Interval)distance + rounding).High <= tolerance;

        bool InsideSector(Interval cx, Interval cy) =>
            (lower.Cos * cy - lower.Sin * cx).Low > 0 && (upper.Sin * cx - upper.Cos * cy).Low > 0;

        Vector RulingPoint(double v) => z * v + radial * ((Interval)cone.RadiusAtOrigin + (Interval)cone.Slope * v);
    }

    private static double BoundConeRulingEvaluation(ConeSurface3d cone, Vector x, Vector y, Vector z,
        Vector radial, Interval height, Interval radii, double angle)
    {
        // Angle stays fixed. Enclose the evaluator's rotation using its actual trigonometric values.
        var (sin, cos) = Math.SinCos(angle);
        var evaluatedRadial = x * cos + y * sin;
        var tangent = y * cos - x * sin;
        var radialRise = height * cone.Slope;
        var evaluatedRadii = (Interval)cone.RadiusAtOrigin + radialRise;
        var axialStep = z * height;
        var firstSum = Vector.From(cone.Frame.Origin) + axialStep;
        var radialStep = evaluatedRadial * evaluatedRadii;
        var secondSum = firstSum + radialStep;
        if (!(double.IsFinite(radialRise.Magnitude) && double.IsFinite(evaluatedRadii.Magnitude) &&
              evaluatedRadial.IsFinite && tangent.IsFinite && axialStep.IsFinite && firstSum.IsFinite &&
              radialStep.IsFinite && secondSum.IsFinite && (tangent * evaluatedRadii).IsFinite &&
              (z + evaluatedRadial * cone.Slope).IsFinite))
            return double.PositiveInfinity;

        var radiusError = Roundoff(radialRise) + Roundoff(evaluatedRadii);
        // Both world additions use the magnitude of their own result, including the potentially far origin.
        return (ComponentError(axialStep.X, firstSum.X, radialStep.X, secondSum.X, evaluatedRadial.X, radial.X) +
                ComponentError(axialStep.Y, firstSum.Y, radialStep.Y, secondSum.Y, evaluatedRadial.Y, radial.Y) +
                ComponentError(axialStep.Z, firstSum.Z, radialStep.Z, secondSum.Z, evaluatedRadial.Z, radial.Z)).High;

        Interval ComponentError(Interval axial, Interval translated, Interval offset, Interval position,
            Interval evaluatedDirection, Interval exactDirection) =>
            Roundoff(axial) + Roundoff(translated) + Roundoff(offset) + Roundoff(position) +
            radiusError * evaluatedDirection.Magnitude + (Interval)(evaluatedDirection - exactDirection).Magnitude * radii.Magnitude;

        static Interval Roundoff(Interval value) =>
            (Interval)value.Magnitude * CertifiedGeometry.Gamma(1) + double.Epsilon;
    }

    private static Interval RadialDistance(Vector point, Vector axis, double radius, double slope, double sign)
    {
        var height = point.Dot(axis);
        var radial = point - axis * height;
        return Vector.SquareRoot(radial.SquaredLength) - ((Interval)radius + height * slope) * sign;
    }

    private static Interval SupportOutside(Interval range, ParameterInterval domain) =>
        Math.Max(0, Math.Max(((Interval)domain.Min - range.Low).High, ((Interval)range.High - domain.Max).High));
}
