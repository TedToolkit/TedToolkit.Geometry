namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private readonly record struct ControlNetScale(int X, int Y, int Z, int Weight)
    {
        public static ControlNetScale Create(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights)
        {
            var x = 0d;
            var y = 0d;
            var z = 0d;
            var weight = 0d;
            foreach (var point in points)
            {
                x = Math.Max(x, Math.Abs(point.X));
                y = Math.Max(y, Math.Abs(point.Y));
                z = Math.Max(z, Math.Abs(point.Z));
            }
            foreach (var value in weights)
                weight = Math.Max(weight, value);

            return new(ScalePower(x), ScalePower(y), ScalePower(z), ScalePower(weight));
        }

        public HomogeneousControl Normalize(Point3d point, double weight)
        {
            var scaledWeight = Math.ScaleB(weight, -Weight);
            var x = Math.ScaleB(point.X, -X) * scaledWeight;
            var y = Math.ScaleB(point.Y, -Y) * scaledWeight;
            var z = Math.ScaleB(point.Z, -Z) * scaledWeight;
            if (scaledWeight == 0 || (point.X != 0 && x == 0) || (point.Y != 0 && y == 0) || (point.Z != 0 && z == 0))
                throw new ArithmeticException("Scaling the control net exceeded the available precision.");

            return new(new Vector3d(x, y, z), scaledWeight);
        }

        public (Point3d Point, double Weight) Restore(HomogeneousControl control)
        {
            var weight = Math.ScaleB(control.Weight, Weight);
            if (!(weight > 0 && double.IsFinite(weight)) || !control.Numerator.IsFinite)
                throw new ArithmeticException("The operation produced a nonfinite control or a nonpositive weight.");

            var point = new Point3d(
                RestoreCoordinate(control.Numerator.X, control.Weight, X),
                RestoreCoordinate(control.Numerator.Y, control.Weight, Y),
                RestoreCoordinate(control.Numerator.Z, control.Weight, Z));
            if (!point.IsFinite)
                throw new ArithmeticException("The operation produced a nonfinite Cartesian control.");

            return (point, weight);
        }

        private static int ScalePower(double magnitude) => magnitude > 0 ? Math.ILogB(magnitude) + 1 : 0;

        private static double RestoreCoordinate(double numerator, double weight, int coordinatePower)
        {
            if (numerator == 0)
                return numerator;

            var numeratorPower = Math.ILogB(numerator);
            var weightPower = Math.ILogB(weight);
            var quotient = Math.ScaleB(numerator, -numeratorPower) / Math.ScaleB(weight, -weightPower);
            return Math.ScaleB(quotient, coordinatePower + numeratorPower - weightPower);
        }
    }

    private readonly record struct HomogeneousControl(Vector3d Numerator, double Weight) : ISplineElevationControl<HomogeneousControl>
    {
        public static HomogeneousControl ElevationLerp(HomogeneousControl left, HomogeneousControl right, double fraction) =>
            new(left.Numerator.Scale(1 - fraction).Add(right.Numerator.Scale(fraction)),
                (1 - fraction) * left.Weight + fraction * right.Weight);

        public static HomogeneousControl ElevationAddScaled(HomogeneousControl sum, HomogeneousControl value, double weight) =>
            new(sum.Numerator.Add(value.Numerator.Scale(weight)), sum.Weight + weight * value.Weight);

        public static HomogeneousControl Blend(HomogeneousControl left, HomogeneousControl right, double parameter, double low, double high)
        {
            var fromLow = parameter - low;
            var fromHigh = parameter - high;
            var fromRight = fromLow > -fromHigh;
            var fraction = (fromRight ? fromHigh : fromLow) / (high - low);
            return Blend(left, right, fromRight ? right : left, fraction);
        }

        public static HomogeneousControl Blend(HomogeneousControl left, HomogeneousControl right, double fraction)
        {
            return fraction <= 0.5
                ? Blend(left, right, left, fraction)
                : Blend(left, right, right, fraction - 1);
        }

        private static HomogeneousControl Blend(
            HomogeneousControl left, HomogeneousControl right, HomogeneousControl anchor, double fraction)
        {
            return new(new Vector3d(
                BlendValue(left.Numerator.X, right.Numerator.X, anchor.Numerator.X, fraction),
                BlendValue(left.Numerator.Y, right.Numerator.Y, anchor.Numerator.Y, fraction),
                BlendValue(left.Numerator.Z, right.Numerator.Z, anchor.Numerator.Z, fraction)),
                BlendValue(left.Weight, right.Weight, anchor.Weight, fraction));
        }

        private static double BlendValue(double left, double right, double anchor, double fraction) =>
            left == right ? left : Math.FusedMultiplyAdd(fraction, right - left, anchor);
    }
}
