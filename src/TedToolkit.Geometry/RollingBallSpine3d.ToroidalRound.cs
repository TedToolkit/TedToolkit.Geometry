// Follows the exact circular-spine fillet in SolidCore's blend/fillet_exact.rs and fillet_solver/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class RollingBallSpine3d
{
    internal bool TryCreateToroidalRoundSheet(ParameterInterval range, double maximumDeviation, [NotNullWhen(true)] out Brep? sheet)
    {
        sheet = null;
        if (maximumDeviation < 8 * _tolerance || !TryReadToroidalGuide(range, out var orbit, out var projectionDebit) ||
            !orbit.TryReadOffsetCircle(_tolerance, out var circle, out _) ||
            !HomogeneousBSplineCurve.MatchesConic(_guide.Curve, circle.Frame, circle.Radius, circle.Radius) ||
            !HasCommonRoundAxis(_first, circle) || !HasCommonRoundAxis(_second, circle) ||
            !TryEvaluate(range.Min, out var section))
            return false;

        // Use the authored spatial guide's rational basis for the rotation.
        // Scaling its two radial coordinates preserves its exact parameter law.
        var guide = orbit.Extract(range);
        var origin = circle.Center;
        var axis = circle.Frame.ZAxis;
        if (!guide.Evaluate(range.Min).OffsetFrom(origin).TryNormalizeDirection(out var outward))
            return false;
        var center = section.Center.OffsetFrom(origin);
        var along = center.Dot(axis);
        var major = center.Dot(outward);
        if (!Frame3d.TryCreateFromStep(origin.Along(axis, along), axis, outward, out var torusFrame))
            return false;
        var first = section.FirstContact.OffsetFrom(section.Center);
        var second = section.SecondContact.OffsetFrom(section.Center);
        var radius = Math.Abs(_first.Support.SignedOffset);
        var closed = IsClosed && range.Min == DomainStart && range.Max == DomainEnd;
        if (!(major > radius || closed && major > _tolerance) ||
            !first.TryNormalizeDirection(out var a) || !second.TryNormalizeDirection(out var b))
            return false;
        var weight = Math.Sqrt(.5 * (1 + a.Dot(b)));
        if (!(weight is > 1e-6 and < 1 - 1e-12) ||
            Math.Abs(first.Length - radius) > _tolerance || Math.Abs(second.Length - radius) > _tolerance)
            return false;

        var transverse = axis.Cross(outward);
        var middle = (a.Add(b)).Scale(radius / (2 * weight * weight));
        Span<Vector3d> sectionControls = [center.Add(a.Scale(radius)), center.Add(middle), center.Add(b.Scale(radius))];
        Span<double> sectionWeights = [1, weight, 1];
        // Positive rational weights keep the entire meridian in the outward half-plane.
        // A closed ring can therefore use the regular part of a spindle torus without reaching its fold.
        foreach (var point in sectionControls)
            if (Math.Abs(point.Dot(transverse)) > _tolerance || point.Dot(outward) <= _tolerance)
                return false;

        if (projectionDebit > 0)
        {
            // The transverse projection has operator norm one when the squared axis length
            // is within [0, 2]. Each profile then scales the projected guide by its radial
            // control coordinate divided by the guide radius.
            var radialScale = 0d;
            var direction = new RoundedVector3d(outward);
            foreach (var point in sectionControls)
                radialScale = Math.Max(radialScale, new RoundedVector3d(point).Dot(direction).Magnitude);
            var factor = ((RoundedInterval)radialScale).TightDivide(circle.Radius);
            if (!(new RoundedVector3d(axis).LengthSquared().High <= 2 &&
                  factor.TightMultiply(projectionDebit).High <= _tolerance / 8))
                return false;
        }

        var points = new Point3d[checked(guide.ControlPoints.Length * 3)];
        var weights = new double[points.Length];
        for (var i = 0; i < guide.ControlPoints.Length; i++)
        {
            var value = guide.ControlPoints[i].OffsetFrom(origin);
            var radial = value.Subtract(axis.Scale(value.Dot(axis))).Divide(circle.Radius);
            var guideWeight = guide.Weights.IsEmpty ? 1 : guide.Weights[i];
            for (var j = 0; j < sectionControls.Length; j++)
            {
                var profile = sectionControls[j];
                points[3 * i + j] = origin.Along(axis, profile.Dot(axis)).Along(radial, profile.Dot(outward));
                weights[3 * i + j] = guideWeight * sectionWeights[j];
            }
        }
        var form = new BSplineSurface(guide.Degree, 2, points, guide.Knots, [0, 0, 0, 1, 1, 1], weights);
        if (!form.LiesOnAnalyticSupport(new ToroidalSurface3d(torusFrame, major, radius)))
            return false;
        foreach (var station in _anchors)
        {
            if (!range.Contains(station.Parameter))
                continue;
            if (form.Evaluate(station.Parameter, 0).OffsetFrom(station.Sample.FirstContact).Length > maximumDeviation / 2 ||
                form.Evaluate(station.Parameter, 1).OffsetFrom(station.Sample.SecondContact).Length > maximumDeviation / 2)
                return false;
        }
        var phase = Math.Atan2(a.Dot(axis), a.Dot(outward));
        var label = new TorusFaceLabel(torusFrame, major, radius, phase);
        if (closed && !SplineClosure.GetClosedAxes(form).U)
            return false;
        sheet = closed ? BrepPrimitives.CreateCircularRoundSheet(form, label) :
            BrepPrimitives.CreateRectangularSplineSheet(form, label);
        return true;
    }

    private bool TryReadToroidalGuide(ParameterInterval range, [NotNullWhen(true)] out BSplineCurve? orbit,
        out double projectionDebit)
    {
        projectionDebit = 0;
        orbit = _guide.Curve as BSplineCurve;
        if (orbit is not null)
            return true;
        if (_guide.Curve is not HomogeneousBSplineCurve source || !range.HasSameBounds(source.DomainStart, source.DomainEnd) ||
            !source.TryToBSplineCurve(out var projected) || !projected.IsClamped)
            return false;

        // The original guide still drives the contact solve. Its local Cartesian projection
        // has the same knots and the same positive rational basis, up to a common weight sign.
        // Convexity bounds the full-curve rounding difference by the largest control difference.
        for (var index = 0; index < source.ControlPoints.Length; index++)
        {
            var control = source.ControlPoints[index];
            var point = new RoundedVector3d(control.Numerator) / (RoundedInterval)control.Weight;
            projectionDebit = Math.Max(projectionDebit,
                (point - new RoundedVector3d(projected.ControlPoints[index])).ScaledLength().High);
        }

        if (!double.IsFinite(projectionDebit))
            return false;
        orbit = projected;
        return true;
    }

    private bool HasCommonRoundAxis(RoundStationSupport support, Circle3d guide)
    {
        var axis = guide.Frame.ZAxis;
        if (support.AnalyticExtension?.Analytic is { } revolution)
        {
            var offset = revolution.Frame.Origin.OffsetFrom(guide.Center);
            return offset.Subtract(axis.Scale(offset.Dot(axis))).Length <= _tolerance &&
                revolution.Frame.ZAxis.Cross(axis).Length * Math.Max(guide.Radius, offset.Length) <= _tolerance;
        }
        return support.Support.Surface switch
        {
            PlanarSurface3d plane => plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) &&
                normal.Cross(axis).Length * guide.Radius <= _tolerance,
            BSplineSurface spline => spline.IsPlanar(out var plane, out _, _tolerance) &&
                plane.Normal.Cross(axis).Length * guide.Radius <= _tolerance,
            _ => false,
        };
    }
}
