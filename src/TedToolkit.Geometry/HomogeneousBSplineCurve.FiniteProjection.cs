using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    internal BSplineCurve ToFiniteCartesianSpline()
    {
        if (TryToBSplineCurve(out var curve))
            return curve;

        var points = new List<Point3d>();
        var weights = new List<double>();
        var knots = new List<double>();
        VisitBezierSpans(new(DomainStart, DomainEnd), reversed: false, (controls, range) =>
            VisitProjectedBezierPieces(controls, Append, bounds: range));
        for (var i = 0; i <= Degree; i++)
            knots.Add(DomainEnd);
        return BSplineCurve.FromControlNet(Degree, CollectionsMarshal.AsSpan(points), CollectionsMarshal.AsSpan(knots),
            CollectionsMarshal.AsSpan(weights));

        void Append(ProjectiveControl[] controls, ParameterInterval? range)
        {
            // Individual Bézier spans can be normalized independently because the intervening knots are full.
            var exponent = controls.Max(control => control.Weight.Exponent);
            foreach (var control in controls)
            {
                var weight = Math.Abs(new ScaledNumber(control.Weight.Significand, control.Weight.Exponent - exponent).ToDouble());
                var point = new Point3d(control.X.Divide(control.Weight).ToDouble(),
                    control.Y.Divide(control.Weight).ToDouble(), control.Z.Divide(control.Weight).ToDouble());
                if (!(weight > 0) || !point.IsFinite)
                    throw new ArithmeticException("A homogeneous span has no representable positive-weight control net.");
                knots.Add(range!.Value.Min);
                weights.Add(weight);
                points.Add(point);
            }
        }
    }
}
