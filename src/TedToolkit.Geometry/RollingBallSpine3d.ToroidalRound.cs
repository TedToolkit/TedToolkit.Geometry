// Follows the exact circular-spine fillet in SolidCore's blend/fillet_exact.rs and fillet_solver/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class RollingBallSpine3d
{
    internal bool TryCreateToroidalRoundSheet(ParameterInterval range, double maximumDeviation, [NotNullWhen(true)] out Brep? sheet)
    {
        sheet = null;
        if (_guide.Curve is not BSplineCurve orbit || maximumDeviation < 8 * _tolerance ||
            !orbit.TryReadOffsetCircle(_tolerance, out var circle, out _) ||
            !HomogeneousBSplineCurve.MatchesConic(orbit, circle.Frame, circle.Radius, circle.Radius) ||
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
        if (!(major > radius) || !first.TryNormalizeDirection(out var a) || !second.TryNormalizeDirection(out var b))
            return false;
        var weight = Math.Sqrt(.5 * (1 + a.Dot(b)));
        if (!(weight is > 1e-6 and < 1 - 1e-12) ||
            Math.Abs(first.Length - radius) > _tolerance || Math.Abs(second.Length - radius) > _tolerance)
            return false;

        var transverse = axis.Cross(outward);
        var middle = (a.Add(b)).Scale(radius / (2 * weight * weight));
        Span<Vector3d> sectionControls = [center.Add(a.Scale(radius)), center.Add(middle), center.Add(b.Scale(radius))];
        Span<double> sectionWeights = [1, weight, 1];
        foreach (var point in sectionControls)
            if (Math.Abs(point.Dot(transverse)) > _tolerance || point.Dot(outward) <= _tolerance)
                return false;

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
        var closed = IsClosed && range.Min == DomainStart && range.Max == DomainEnd;
        if (closed && !SplineClosure.GetClosedAxes(form).U)
            return false;
        sheet = closed ? BrepPrimitives.CreateCircularRoundSheet(form, label) :
            BrepPrimitives.CreateRectangularSplineSheet(form, label);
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
