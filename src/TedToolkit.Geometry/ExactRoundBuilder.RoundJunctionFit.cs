namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // Both input supports are degree (1, 2). Trims store the quadratic coordinate first,
    // matching the transposed charts used by the assembled faces.
    private sealed class RoundJunctionFit(BSplineSurface firstSurface, BSplineSurface secondSurface, Point3d origin,
        double tolerance, Func<double, JunctionSample> evaluate)
    {
        private readonly List<Point3d> _points = [];
        private readonly List<Point3d> _first = [];
        private readonly List<Point3d> _second = [];
        private readonly List<double> _breaks = [0];

        public bool TryBuild(out RoundJunction junction)
        {
            junction = default;
            if (!Append(0, 1, evaluate(0), evaluate(1), 0))
                return false;

            var knots = new double[_points.Count + 4];
            var offset = 0;
            for (var i = 0; i < _breaks.Count; i++)
            {
                var count = i == 0 || i == _breaks.Count - 1 ? 4 : 3;
                knots.AsSpan(offset, count).Fill(_breaks[i]);
                offset += count;
            }
            var points = _points.ConvertAll(p => origin.Along(p.OffsetFrom(default), 1)).ToArray();
            junction = new(new BSplineCurve(3, points, knots), new BSplineCurve(3, _first.ToArray(), knots),
                new BSplineCurve(3, _second.ToArray(), knots));
            return true;
        }

        private bool Append(double a, double b, JunctionSample start, JunctionSample end, int depth)
        {
            var step = (b - a) / 3;
            Point3d[] points = [start.Point, start.Point.Along(start.Tangent, step),
                end.Point.Along(end.Tangent, -step), end.Point];
            var first = TrimControls(start.First, start.FirstTangent, end.First, end.FirstTangent, step);
            var second = TrimControls(start.Second, start.SecondTangent, end.Second, end.SecondTangent, step);
            if (BoundGap(points, first, firstSurface) <= tolerance &&
                BoundGap(points, second, secondSurface) <= tolerance)
            {
                var skip = _points.Count == 0 ? 0 : 1;
                _points.AddRange(points.AsSpan(skip));
                _first.AddRange(first.AsSpan(skip));
                _second.AddRange(second.AsSpan(skip));
                _breaks.Add(b);
                return true;
            }
            var middle = a + (b - a) / 2;
            if (depth == 12 || !(a < middle && middle < b))
                return false;
            var sample = evaluate(middle);
            return Append(a, middle, start, sample, depth + 1) && Append(middle, b, sample, end, depth + 1);
        }

        private static Point3d[] TrimControls(Point3d start, Vector3d startRate, Point3d end, Vector3d endRate, double step) =>
            [start, Clamp(start.Along(startRate, step)), Clamp(end.Along(endRate, -step)), end];

        private static Point3d Clamp(Point3d point) => new(Math.Clamp(point.X, 0, 1), Math.Clamp(point.Y, 0, 1), 0);

        private double BoundGap(Point3d[] points, Point3d[] trim, BSplineSurface surface)
        {
            var u = new RoundedInterval[4];
            var a = new RoundedInterval[4];
            var v = new RoundedInterval[4];
            var c = new RoundedInterval[4];
            var x = new RoundedInterval[4];
            var y = new RoundedInterval[4];
            var z = new RoundedInterval[4];
            for (var i = 0; i < 4; i++)
            {
                var p = trim[i];
                if (!(p.X >= 0 && p.X <= 1 && p.Y >= 0 && p.Y <= 1 && points[i].IsFinite))
                    return double.PositiveInfinity;
                u[i] = p.Y;
                a[i] = 1 - u[i];
                v[i] = p.X;
                c[i] = 1 - v[i];
                x[i] = points[i].X;
                y[i] = points[i].Y;
                z[i] = points[i].Z;
            }
            var left = Product(c, c);
            var right = Product(v, v);
            var middle = Product(v, c);
            RoundedInterval[][] columns = [left, middle, right];
            var weight = new RoundedInterval[10];
            var nx = new RoundedInterval[10];
            var ny = new RoundedInterval[10];
            var nz = new RoundedInterval[10];
            for (var row = 0; row < 2; row++)
            for (var col = 0; col < columns.Length; col++)
            {
                var index = 3 * row + col;
                var model = surface.ControlPoints[index];
                var w = (RoundedInterval)surface.Weights[index] * (col == 1 ? 2 : 1);
                var basis = Product(row == 0 ? a : u, columns[col]);
                for (var i = 0; i < basis.Length; i++)
                {
                    var coefficient = basis[i] * w;
                    weight[i] += coefficient;
                    nx[i] += coefficient * ((RoundedInterval)model.X - origin.X);
                    ny[i] += coefficient * ((RoundedInterval)model.Y - origin.Y);
                    nz[i] += coefficient * ((RoundedInterval)model.Z - origin.Z);
                }
            }
            var floor = weight.Min(coefficient => coefficient.Low);
            if (!(floor > 0))
                return double.PositiveInfinity;
            ReadOnlySpan<RoundedInterval> ones = [1, 1, 1, 1];
            var dx = MaxDifference(Product(nx, ones), Product(weight, x)) / floor;
            var dy = MaxDifference(Product(ny, ones), Product(weight, y)) / floor;
            var dz = MaxDifference(Product(nz, ones), Product(weight, z)) / floor;
            return Math.BitIncrement(Math.Sqrt((dx.Square() + dy.Square() + dz.Square()).High));

            static RoundedInterval[] Product(ReadOnlySpan<RoundedInterval> a, ReadOnlySpan<RoundedInterval> b) =>
                CubicEnvelopeFit.EncloseProduct(a, b);

            static RoundedInterval MaxDifference(RoundedInterval[] a, RoundedInterval[] b)
            {
                var maximum = 0d;
                for (var i = 0; i < a.Length; i++)
                    maximum = Math.Max(maximum, (a[i] - b[i]).Magnitude);
                return maximum;
            }
        }
    }

    private readonly record struct JunctionSample(Point3d Point, Vector3d Tangent, Point3d First, Vector3d FirstTangent,
        Point3d Second, Vector3d SecondTangent);
}

internal readonly record struct RoundJunction(BSplineCurve Edge, BSplineCurve FirstTrim, BSplineCurve SecondTrim);
