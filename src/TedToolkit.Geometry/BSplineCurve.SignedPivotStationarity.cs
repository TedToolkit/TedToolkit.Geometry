namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private sealed partial class SignedPivotSearch
    {
        private const double ParameterResolution = 1d / (1 << 23);
        private int _remaining = 200_000;

        private readonly record struct RadiusSample(double Radius, double U, double V);
        private sealed record PolarDerivatives(double[] Radial, double[] Angular);

        private void SearchAngularExtrema(RadialBranch a, RadialBranch b, double low, double high)
        {
            var coefficientsA = BuildPolarDerivatives(a.Curve);
            var coefficientsB = BuildPolarDerivatives(b.Curve);
            var begin = Sample(low);
            var end = Sample(high);
            AddBoundary(begin, end);
            AddBoundary(end, begin);
            var pending = new Stack<(RadiusSample Start, RadiusSample End)>();
            pending.Push((begin, end));
            while (pending.TryPop(out var cell))
            {
                if (--_remaining < 0)
                    throw new ArithmeticException("Signed pivot minimization exceeded the subdivision budget.");
                var (left, right) = cell;
                if (!CanHaveStationaryAngle(coefficientsA, coefficientsB, left, right))
                    continue;
                var middle = left.Radius + (right.Radius - left.Radius) / 2;
                if (!(left.Radius < middle && middle < right.Radius) ||
                    Math.Max(Math.Abs(left.U - right.U), Math.Abs(left.V - right.V)) <= ParameterResolution)
                {
                    RefineMinimum(a, b, left, right);
                    continue;
                }
                var split = Sample(middle);
                pending.Push((split, right));
                pending.Push((left, split));
            }

            RadiusSample Sample(double radius) => new(radius, a.AtRadius(radius), b.AtRadius(radius));

            void AddBoundary(RadiusSample boundary, RadiusSample opposite)
            {
                var at = Angle(a.Curve.Evaluate(boundary.U), b.Curve.Evaluate(boundary.V));
                var toward = Sample(boundary.Radius + (opposite.Radius - boundary.Radius) / 1024);
                if (at <= Angle(a.Curve.Evaluate(toward.U), b.Curve.Evaluate(toward.V)) + Roundoff)
                    Add(a, b, boundary.U, boundary.V, boundary.U, boundary.V);
            }
        }

        private void RefineMinimum(RadialBranch a, RadialBranch b, RadiusSample left, RadiusSample right)
        {
            var lowerSlope = AngularDerivativeSign(a, b, left);
            var upperSlope = AngularDerivativeSign(a, b, right);
            if (lowerSlope > 0 || upperSlope < 0 || lowerSlope == 0 && upperSlope == 0)
                return;
            RadiusSample root;
            while (true)
            {
                var radius = left.Radius + (right.Radius - left.Radius) / 2;
                if (!(left.Radius < radius && radius < right.Radius))
                {
                    root = Math.Abs(lowerSlope) <= Math.Abs(upperSlope) ? left : right;
                    break;
                }
                root = new(radius, a.AtRadius(radius), b.AtRadius(radius));
                var slope = AngularDerivativeSign(a, b, root);
                if (slope == 0)
                    break;
                if (slope < 0)
                    (left, lowerSlope) = (root, slope);
                else
                    (right, upperSlope) = (root, slope);
            }
            Add(a, b, root.U, root.V, root.U, root.V);
        }

        private static double AngularDerivativeSign(RadialBranch a, RadialBranch b, RadiusSample pair)
        {
            var (p, du) = a.Curve.EvaluateWithDerivative(pair.U);
            var (q, dv) = b.Curve.EvaluateWithDerivative(pair.V);
            var leftRadial = p.X * du.X + p.Y * du.Y;
            var rightRadial = q.X * dv.X + q.Y * dv.Y;
            var leftAngular = p.X * du.Y - p.Y * du.X;
            var rightAngular = q.X * dv.Y - q.Y * dv.X;
            var difference = rightAngular * leftRadial - leftAngular * rightRadial;
            return a.Increasing == b.Increasing ? difference : -difference;
        }

        private static PolarDerivatives BuildPolarDerivatives(BSplineCurve curve)
        {
            var count = curve.ControlPoints.Length;
            var weights = new double[count];
            var controls = new Vector3d[count];
            var edges = new Vector3d[count - 1];
            var blend = new double[checked(3 * count)];
            var scale = MaximumControlMagnitude(curve.Weights);
            for (var i = 0; i < count; i++)
            {
                weights[i] = curve.Weights.IsEmpty ? 1 : curve.Weights[i] / scale;
                controls[i] = curve.ControlPoints[i].OffsetFrom(default).Scale(weights[i]);
            }
            for (var i = 0; i < edges.Length; i++)
                edges[i] = controls[i + 1].Subtract(controls[i]);
            var velocity = curve.Weights.IsEmpty ? edges : RationalVelocity(controls, weights, edges, blend);
            var radial = new double[controls.Length + velocity.Length - 1];
            var angular = new double[radial.Length];
            for (var i = 0; i < radial.Length; i++)
            {
                var first = FillProductWeights(controls.Length - 1, velocity.Length - 1, i, blend, out var terms);
                for (var j = 0; j < terms; j++)
                {
                    var p = controls[first + j];
                    var v = velocity[i - first - j];
                    radial[i] += p.Dot(v) * blend[j];
                    angular[i] += (p.X * v.Y - p.Y * v.X) * blend[j];
                }
            }
            return new(radial, angular);
        }

        private static bool CanHaveStationaryAngle(PolarDerivatives a, PolarDerivatives b, RadiusSample left, RadiusSample right)
        {
            var u0 = Math.Min(left.U, right.U);
            var u1 = Math.Max(left.U, right.U);
            var v0 = Math.Min(left.V, right.V);
            var v1 = Math.Max(left.V, right.V);
            var x = Multiply(Enclose(a.Radial, u0, u1), Enclose(b.Angular, v0, v1));
            var y = Multiply(Enclose(a.Angular, u0, u1), Enclose(b.Radial, v0, v1));
            var error = Roundoff * Math.Max(Math.Abs(x.Min) + Math.Abs(y.Min), Math.Abs(x.Max) + Math.Abs(y.Max));
            return x.Min <= y.Max + error && y.Min <= x.Max + error;
        }

        private static ParameterInterval Multiply(ParameterInterval a, ParameterInterval b)
        {
            var x0 = a.Min * b.Min;
            var x1 = a.Min * b.Max;
            var y0 = a.Max * b.Min;
            var y1 = a.Max * b.Max;
            return new(Math.Min(Math.Min(x0, x1), Math.Min(y0, y1)), Math.Max(Math.Max(x0, x1), Math.Max(y0, y1)));
        }

        private static ParameterInterval Enclose(ReadOnlySpan<double> coefficients, double start, double end)
        {
            Span<double> work = coefficients.Length <= 128 ? stackalloc double[coefficients.Length] : new double[coefficients.Length];
            coefficients.CopyTo(work);
            if (start > 0)
            {
                Span<double> right = coefficients.Length <= 128 ? stackalloc double[coefficients.Length] : new double[coefficients.Length];
                right[^1] = work[^1];
                for (var level = work.Length - 1; level > 0; level--)
                {
                    InterpolateLevel(work, level, start);
                    right[level - 1] = work[level - 1];
                }
                right.CopyTo(work);
            }
            var min = work[0];
            var max = min;
            var fraction = start == 1 ? 0 : (end - start) / (1 - start);
            for (var level = work.Length - 1; level > 0; level--)
            {
                InterpolateLevel(work, level, fraction);
                min = Math.Min(min, work[0]);
                max = Math.Max(max, work[0]);
            }
            return new(min, max);

            static void InterpolateLevel(Span<double> work, int level, double t)
            {
                for (var i = 0; i < level; i++)
                    work[i] = (1 - t) * work[i] + t * work[i + 1];
            }
        }
    }
}
