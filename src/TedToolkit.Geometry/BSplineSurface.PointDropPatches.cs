namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private readonly record struct DropControl(Vector3d Numerator, double Weight) : ISplineControl<DropControl>
    {
        public Vector3d Point => Numerator.Divide(Weight);

        public static DropControl Blend(DropControl left, DropControl right, double fraction) =>
            new(left.Numerator.Scale(1 - fraction).Add(right.Numerator.Scale(fraction)),
                (1 - fraction) * left.Weight + fraction * right.Weight);

        public static DropControl Blend(DropControl left, DropControl right, double parameter, double lower, double upper) =>
            parameter == lower ? left : parameter == upper ? right : Blend(left, right, (parameter - lower) / (upper - lower));
    }

    private DropPatch CreateDropPatch(Bounds2d domain, int spanU, int spanV, Point3d target, double scale,
        double[]? directionalCoordinates)
    {
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var controls = new DropControl[countU * countV];
        var weightScale = 1d;
        if (_weights.Length != 0)
        {
            weightScale = 0;
            for (var i = 0; i < countU; i++)
                for (var j = 0; j < countV; j++)
                    weightScale = Math.Max(weightScale, _weights[(firstU + i) * _countV + firstV + j]);
        }
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                var index = (firstU + i) * _countV + firstV + j;
                var weight = _weights.Length == 0 ? 1 : _weights[index] / weightScale;
                if (weight == 0)
                    throw new ArithmeticException("A surface span's weight ratio exceeds double precision.");
                var point = directionalCoordinates is null
                    ? _controlPoints[index].OffsetFrom(target).Divide(scale)
                    : new Vector3d(directionalCoordinates[index], 0, 0);
                controls[i * countV + j] = new(point.Scale(weight), weight);
            }
        controls = ExtractAxis(controls, countU, countV, firstU, _knotsU, domain.Min.X, domain.Max.X, alongU: true);
        controls = ExtractAxis(controls, countU, countV, firstV, _knotsV, domain.Min.Y, domain.Max.Y, alongU: false);
        return new(controls, DegreeU, DegreeV);
    }

    internal static T[] ExtractAxis<T>(T[] source, int countU, int countV, int first,
        ReadOnlySpan<double> knots, double lower, double upper, bool alongU)
        where T : struct, ISplineControl<T>
    {
        var degree = (alongU ? countU : countV) - 1;
        var lines = alongU ? countV : countU;
        var stride = alongU ? countV : 1;
        var result = new T[source.Length];
        var controls = new T[degree + 1];
        var blossom = new double[degree];
        for (var i = 0; i < lines; i++)
        {
            var start = alongU ? i : i * countV;
            for (var j = 0; j <= degree; j++)
            {
                for (var k = 0; k <= degree; k++)
                    controls[k] = source[start + k * stride];
                blossom.AsSpan(..(degree - j)).Fill(lower);
                blossom.AsSpan((degree - j)..).Fill(upper);
                result[start + j * stride] = SplineControlNet.Blossom<T>(knots, first, blossom, controls);
            }
        }
        return result;
    }

    internal static (T[] First, T[] Second) BisectControlGrid<T>(T[] source, int degreeU, int degreeV, bool alongU)
        where T : struct, ISplineControl<T>
    {
        var countV = degreeV + 1;
        var degree = alongU ? degreeU : degreeV;
        var lines = alongU ? countV : degreeU + 1;
        var stride = alongU ? countV : 1;
        var first = new T[source.Length];
        var second = new T[source.Length];
        var work = new T[degree + 1];
        for (var i = 0; i < lines; i++)
        {
            var start = alongU ? i : i * countV;
            for (var j = 0; j <= degree; j++)
                work[j] = source[start + j * stride];
            first[start] = work[0];
            second[start + degree * stride] = work[degree];
            for (var row = 1; row <= degree; row++)
            {
                var last = degree - row;
                for (var j = 0; j <= last; j++)
                    work[j] = T.Blend(work[j], work[j + 1], .5);
                first[start + row * stride] = work[0];
                second[start + last * stride] = work[last];
            }
        }
        return (first, second);
    }

    private sealed partial class DropPatch(DropControl[] controls, int degreeU, int degreeV)
    {
        private int CountV => degreeV + 1;

        public ReadOnlySpan<DropControl> Controls => controls;

        private bool IsConstantAlong(bool alongU)
        {
            var lines = alongU ? CountV : degreeU + 1;
            var degree = alongU ? degreeU : degreeV;
            var stride = alongU ? CountV : 1;
            for (var i = 0; i < lines; i++)
            {
                var start = alongU ? i : i * CountV;
                for (var j = 1; j <= degree; j++)
                    if (controls[start] != controls[start + j * stride])
                        return false;
            }
            return true;
        }

        public BSplineCurve Edge(bool alongU, bool upper)
        {
            var degree = alongU ? degreeU : degreeV;
            var stride = alongU ? CountV : 1;
            var start = upper ? alongU ? degreeV : degreeU * CountV : 0;
            var points = new Point3d[degree + 1];
            var weights = new double[degree + 1];
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(degree + 1).Fill(1);
            for (var i = 0; i < points.Length; i++)
            {
                var control = controls[start + i * stride];
                points[i] = control.Point.AsPoint();
                weights[i] = control.Weight;
            }
            return new(degree, points, knots, weights);
        }

        public (DropPatch First, DropPatch Second) Bisect(bool alongU)
        {
            var (first, second) = BisectControlGrid(controls, degreeU, degreeV, alongU);
            return (new(first, degreeU, degreeV), new(second, degreeU, degreeV));
        }

        public double LowerDistance(Vector3d direction)
        {
            var bounds = Bounds3d.Empty;
            var support = double.PositiveInfinity;
            foreach (var control in controls)
            {
                var point = control.Point;
                bounds = bounds.Include(point.AsPoint());
                support = Math.Min(support, point.Dot(direction));
            }
            var closest = new Vector3d(Math.Clamp(0, bounds.Min.X, bounds.Max.X), Math.Clamp(0, bounds.Min.Y, bounds.Max.Y),
                Math.Clamp(0, bounds.Min.Z, bounds.Max.Z));
            return Math.Max(closest.Length, support);
        }

        public double UpperDistance()
        {
            var maximum = 0d;
            foreach (var control in controls)
                maximum = Math.Max(maximum, control.Point.Length);
            return maximum;
        }

        public bool MayHaveStationaryPoint(bool directional)
        {
            var position = DropIntervals.Empty;
            foreach (var control in controls)
                position = position.Include(new(control.Point, control.Weight));
            var du = DerivativeBounds(alongU: true);
            var dv = DerivativeBounds(alongU: false);
            return directional ? MayHaveZeroSlope(du, position) && MayHaveZeroSlope(dv, position) :
                MayBeStationary(du, position) && MayBeStationary(dv, position);
        }

        private static bool MayHaveZeroSlope(DropIntervals derivative, DropIntervals position)
        {
            // A positive weight keeps the sign of (Q' - (Q/W) W').
            var product = DropRange.Product(position.X, derivative.W);
            var roundoff = 128 * DropRoundoff * Math.Max(product.Magnitude, derivative.X.Magnitude);
            return derivative.X.Min - product.Max <= roundoff && derivative.X.Max - product.Min >= -roundoff;
        }

        private DropIntervals DerivativeBounds(bool alongU)
        {
            var bounds = DropIntervals.Empty;
            var lines = alongU ? CountV : degreeU + 1;
            var degree = alongU ? degreeU : degreeV;
            var stride = alongU ? CountV : 1;
            for (var i = 0; i < lines; i++)
            {
                var start = alongU ? i : i * CountV;
                for (var j = 0; j < degree; j++)
                {
                    var a = controls[start + j * stride];
                    var b = controls[start + (j + 1) * stride];
                    bounds = bounds.Include(new(b.Numerator.Subtract(a.Numerator), b.Weight - a.Weight));
                }
            }
            return bounds;
        }

        private static bool MayBeStationary(DropIntervals derivative, DropIntervals position)
        {
            // The positive scale of P' can be omitted from the sign of P·P'.
            var first = DropRange.Product(position.X, derivative.X).Add(DropRange.Product(position.Y, derivative.Y))
                .Add(DropRange.Product(position.Z, derivative.Z));
            var squared = position.X.Squared().Add(position.Y.Squared()).Add(position.Z.Squared());
            var second = DropRange.Product(squared, derivative.W);
            var margin = 128 * DropRoundoff * Math.Max(first.Magnitude, second.Magnitude);
            return first.Min - second.Max <= margin && first.Max - second.Min >= -margin;
        }

        public DropJet Evaluate(double u, double v)
        {
            var sizeU = degreeU + 1;
            var sizeV = CountV;
            var size = 3 * (sizeU + sizeV);
            Span<double> basis = size <= 192 ? stackalloc double[size] : new double[size];
            var rowsU = basis[..(3 * sizeU)];
            var rowsV = basis[(3 * sizeU)..];
            FillBernstein(u, degreeU, rowsU);
            FillBernstein(v, degreeV, rowsV);

            Span<DropControl> derivatives = stackalloc DropControl[6];
            derivatives.Clear();
            for (var i = 0; i <= degreeU; i++)
                for (var j = 0; j <= degreeV; j++)
                {
                    var control = controls[i * sizeV + j];
                    Accumulate(ref derivatives[0], control, rowsU[i] * rowsV[j]);
                    Accumulate(ref derivatives[1], control, rowsU[sizeU + i] * rowsV[j]);
                    Accumulate(ref derivatives[2], control, rowsU[i] * rowsV[sizeV + j]);
                    Accumulate(ref derivatives[3], control, rowsU[2 * sizeU + i] * rowsV[j]);
                    Accumulate(ref derivatives[4], control, rowsU[sizeU + i] * rowsV[sizeV + j]);
                    Accumulate(ref derivatives[5], control, rowsU[i] * rowsV[2 * sizeV + j]);
                }
            var w = derivatives[0].Weight;
            var point = derivatives[0].Point;
            var du = derivatives[1].Numerator.Subtract(point.Scale(derivatives[1].Weight)).Divide(w);
            var dv = derivatives[2].Numerator.Subtract(point.Scale(derivatives[2].Weight)).Divide(w);
            return new(point, du, dv,
                derivatives[3].Numerator.Subtract(point.Scale(derivatives[3].Weight)).Subtract(du.Scale(2 * derivatives[1].Weight)).Divide(w),
                derivatives[4].Numerator.Subtract(point.Scale(derivatives[4].Weight)).Subtract(du.Scale(derivatives[2].Weight))
                    .Subtract(dv.Scale(derivatives[1].Weight)).Divide(w),
                derivatives[5].Numerator.Subtract(point.Scale(derivatives[5].Weight)).Subtract(dv.Scale(2 * derivatives[2].Weight)).Divide(w));

            static void Accumulate(ref DropControl destination, DropControl source, double weight) =>
                destination = new(destination.Numerator.Add(source.Numerator.Scale(weight)), destination.Weight + source.Weight * weight);
        }

        private static void FillBernstein(double parameter, int degree, Span<double> rows)
        {
            var count = degree + 1;
            rows.Clear();
            rows[0] = 1;
            for (var order = 1; order <= degree; order++)
            {
                if (order == degree - 1)
                    rows[..count].CopyTo(rows[(2 * count)..]);
                if (order == degree)
                    rows[..count].CopyTo(rows[count..]);
                for (var i = order; i >= 0; i--)
                    rows[i] = (1 - parameter) * rows[i] + (i == 0 ? 0 : parameter * rows[i - 1]);
            }
            for (var i = degree; i >= 0; i--)
            {
                var second = rows[2 * count + i];
                var previous = i == 0 ? 0 : rows[2 * count + i - 1];
                var earlier = i < 2 ? 0 : rows[2 * count + i - 2];
                rows[2 * count + i] = (double)degree * (degree - 1) * (second - 2 * previous + earlier);
                rows[count + i] = degree * ((i == 0 ? 0 : rows[count + i - 1]) - rows[count + i]);
            }
        }
    }

    private readonly record struct DropJet(Vector3d Point, Vector3d U, Vector3d V, Vector3d UU, Vector3d UV, Vector3d VV);

    private readonly record struct DropIntervals(DropRange X, DropRange Y, DropRange Z, DropRange W)
    {
        public static DropIntervals Empty => new(DropRange.Empty, DropRange.Empty, DropRange.Empty, DropRange.Empty);
        public DropIntervals Include(DropControl a) =>
            new(X.Include(a.Numerator.X), Y.Include(a.Numerator.Y), Z.Include(a.Numerator.Z), W.Include(a.Weight));
    }

    private readonly record struct DropRange(double Min, double Max)
    {
        public static DropRange Empty => new(double.PositiveInfinity, double.NegativeInfinity);
        public double Magnitude => Math.Max(Math.Abs(Min), Math.Abs(Max));
        public DropRange Include(double value) => new(Math.Min(Min, value), Math.Max(Max, value));
        public DropRange Add(DropRange other) => new(Min + other.Min, Max + other.Max);
        public DropRange Squared() =>
            new(Min <= 0 && Max >= 0 ? 0 : Math.Min(Min * Min, Max * Max), Magnitude * Magnitude);

        public static DropRange Product(DropRange a, DropRange b) =>
            new(Math.Min(Math.Min(a.Min * b.Min, a.Min * b.Max), Math.Min(a.Max * b.Min, a.Max * b.Max)),
                Math.Max(Math.Max(a.Min * b.Min, a.Min * b.Max), Math.Max(a.Max * b.Min, a.Max * b.Max)));
    }
}
