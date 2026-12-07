namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private readonly record struct BoundContactCurve(Func<double[], CurveDerivatives3d?> Evaluate, BoundPoint[] ExtentPoints);

    private readonly record struct BoundContactSpline(Func<double[], Point2d, BSplineCurve?> Build, BoundPoint[] Points);

    private interface ICurveContactEquation
    {
        double Evaluate(double[] values, ComponentJacobian? jacobian, int row, int residualIndex);
    }

    private sealed class CurveContinuityEquation(BoundContactCurve first, BoundContactCurve second, BoundPoint contact,
        SolveCoordinate[] columns, bool smooth, CancellationToken cancellationToken) : ICurveContactEquation
    {
        private readonly BoundPoint[] _extent = [.. first.ExtentPoints, .. second.ExtentPoints];

        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, int residualIndex)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var residual = Residual(values, residualIndex);
            if (jacobian is null || !double.IsFinite(residual))
                return residual;

            var origin = contact.At(values);
            var scale = 1e-6;
            foreach (var point in _extent)
                scale = Math.Max(scale, point.At(values).DistanceTo(origin));

            foreach (var coordinate in columns)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var center = coordinate.At(values);
                var step = Math.Max(6e-6 * scale, 8 * (Math.BitIncrement(center) - center));
                var plus = Sample(step, out var high);
                var minus = Sample(-step, out var low);
                if (!double.IsFinite(plus))
                {
                    plus = residual;
                    high = center;
                }
                if (!double.IsFinite(minus))
                {
                    minus = residual;
                    low = center;
                }

                if (high > low)
                    coordinate.AddDerivative(jacobian, row, (plus - minus) / (high - low));

                double Sample(double increment, out double position)
                {
                    var saved = values[coordinate.Column];
                    try
                    {
                        coordinate.Offset(values, increment);
                        position = coordinate.At(values);
                        return Residual(values, residualIndex);
                    }
                    finally
                    {
                        values[coordinate.Column] = saved;
                    }
                }
            }

            return residual;
        }

        private double Residual(double[] values, int index)
        {
            try
            {
                if (first.Evaluate(values) is not { } a || second.Evaluate(values) is not { } b ||
                    !Planar(a.FirstDerivative).TryUnitize(out var firstTangent) ||
                    !Planar(b.FirstDerivative).TryUnitize(out var secondTangent))
                    return double.PositiveInfinity;

                if (!smooth || index == 0)
                    return firstTangent.Cross(secondTangent) * 10;

                if (!a.TryGetFrenetFrame(out var firstFrame) || !b.TryGetFrenetFrame(out var secondFrame))
                    return double.PositiveInfinity;

                // The curvature vector is invariant under reversal of either operand.
                return index == 1 ? (firstFrame.CurvatureVector.X - secondFrame.CurvatureVector.X) * 100 :
                    (firstFrame.CurvatureVector.Y - secondFrame.CurvatureVector.Y) * 100;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                return double.PositiveInfinity;
            }
        }
    }

    private static CurveDerivatives3d? SplineContactJet(BSplineCurve spline, Vector2d contact, bool? atEnd)
    {
        if (atEnd is { } end)
            return end ? spline.EvaluateJet(spline.DomainEnd, SplineKnotSide.Left) : spline.EvaluateJet(spline.DomainStart);
        if (spline.DropPoint(new(contact.X, contact.Y, 0)).Solution is not { } witness)
            return null;
        return spline.EvaluateJet(witness.Parameters.Min, witness.Side);
    }

    private static CurveDerivatives3d? RoundContactJet(BoundRound round, BoundPoint contact, double[] values)
    {
        var radial = contact.At(values).OffsetFrom(round.Center.At(values));
        var radius = round.GetRadius(values);
        if (!(radius > ResidualTolerance) || !radial.TryUnitize(out var unit))
            return null;
        return new(default, Spatial(SketchEllipseGeometry.Perpendicular(unit) * radius), Spatial(-radial));
    }

    private static CurveDerivatives3d? EllipseContactJet(BoundEllipse binding, BoundPoint contact, double[] values)
    {
        var axis = binding.Axis(values);
        var major = axis.Length;
        var minor = binding.MinorRadius.At(values);
        if (!(minor > ResidualTolerance) || !axis.TryUnitize(out var direction))
            return null;
        var normal = SketchEllipseGeometry.Perpendicular(direction);
        if (!Frame3d.TryCreateOrthonormal(default, Spatial(direction), Spatial(normal), out var frame))
            return null;

        var delta = contact.At(values).OffsetFrom(binding.Center.At(values));
        var x = delta.Dot(direction) / major;
        var y = delta.Dot(normal) / minor;
        return x == 0 && y == 0 ? null : new Ellipse3d(frame, major, minor).EvaluateJet(Math.Atan2(y, x));
    }

    private static BSplineCurve? BuildContactEllipse(BoundEllipse binding, double[] values, Point2d origin)
    {
        var axis = binding.Axis(values);
        var radius = binding.MinorRadius.At(values);
        if (!(radius > 0) || !axis.TryUnitize(out var direction) ||
            !Frame3d.TryCreateOrthonormal(SpatialPoint(binding.Center.At(values).OffsetFrom(origin)), Spatial(direction),
                Spatial(SketchEllipseGeometry.Perpendicular(direction)), out var frame))
            return null;
        return new Ellipse3d(frame, axis.Length, radius).ToBSplineCurve();
    }

    private static Vector2d Planar(Vector3d vector) => new(vector.X, vector.Y);

    private static Vector3d Spatial(Vector2d vector) => new(vector.X, vector.Y, 0);

    private static Point3d SpatialPoint(Vector2d vector) => new(vector.X, vector.Y, 0);
}
