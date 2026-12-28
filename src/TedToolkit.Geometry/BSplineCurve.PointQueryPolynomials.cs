using System.Runtime.Intrinsics;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private static PointQuerySpan AnalyzePointQuerySpan(double min, double max, ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights, PointQueryMetric metric)
    {
        var polynomial = BuildPointQueryPolynomial(points, weights, metric);
        if (polynomial.IsFlat)
            return new(min, max, [], [], true, true);

        var (coefficients, zero, _, _) = polynomial;
        var fractions = IsolateBernsteinRoots(coefficients, zero);
        var parameters = new List<double>(fractions.Count);
        var slopes = new List<int>(fractions.Count + 1);
        var work = new double[coefficients.Length];
        var left = 0d;
        var previousParameter = min;
        foreach (var fraction in fractions)
        {
            var parameter = min + fraction * (max - min);
            if (previousParameter < parameter && parameter < max)
            {
                parameters.Add(parameter);
                slopes.Add(Math.Sign(EvaluateBernstein(coefficients, (left + fraction) * .5, work)));
                previousParameter = parameter;
                left = fraction;
            }
        }
        slopes.Add(Math.Sign(EvaluateBernstein(coefficients, (left + 1) * .5, work)));
        return new(min, max, [.. parameters], [.. slopes],
            Math.Abs(coefficients[0]) <= zero, Math.Abs(coefficients[^1]) <= zero);
    }

    private readonly record struct PointQueryPolynomial(double[] Coefficients, double Zero, bool IsFlat, bool HasDirection);

    private static PointQueryPolynomial BuildPointQueryPolynomial(ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights, PointQueryMetric metric, bool projectedTangent = false)
    {
        var degree = points.Length - 1;
        var offsets = new Vector3d[points.Length];
        var controls = new Vector3d[points.Length];
        var scaledWeights = new double[points.Length];
        var positionScale = 0d;
        var directionScale = 0d;
        var weightScale = weights.IsEmpty ? 1d : 0d;
        for (var i = 0; i < points.Length; i++)
        {
            offsets[i] = metric.Offset(points[i]);
            controls[i] = metric.Between(points[i], points[0]);
            if (!offsets[i].IsFinite || !controls[i].IsFinite)
                throw new ArithmeticException("The point-query control displacements must be finite.");
            positionScale = Math.Max(positionScale, offsets[i].MaximumMagnitude);
            directionScale = Math.Max(directionScale, controls[i].MaximumMagnitude);
            if (!weights.IsEmpty)
                weightScale = Math.Max(weightScale, weights[i]);
        }
        if (directionScale == 0 || positionScale == 0)
            return new([], 0, true, directionScale != 0);
        for (var i = 0; i < points.Length; i++)
        {
            var weight = weights.IsEmpty ? 1 : weights[i] / weightScale;
            if (weight == 0)
                throw new ArithmeticException("The point-query weights cannot share a finite scale.");
            scaledWeights[i] = weight;
            offsets[i] = offsets[i].Divide(positionScale).Scale(weight);
            controls[i] = controls[i].Divide(directionScale).Scale(weight);
        }

        var velocity = new Vector3d[degree];
        for (var i = 0; i < velocity.Length; i++)
            velocity[i] = controls[i + 1].Subtract(controls[i]);
        var blend = new double[points.Length];
        if (!weights.IsEmpty)
            velocity = RationalVelocity(controls, scaledWeights, velocity, blend);

        var coefficients = new double[checked(degree + velocity.Length)];
        var magnitude = 0d;
        var cancellationScale = 0d;
        // The homogeneous numerator preserves the zeros of the dot product or signed projected cross product.
        for (var i = 0; i < coefficients.Length; i++)
        {
            var first = FillProductWeights(degree, velocity.Length - 1, i, blend, out var count);
            var value = 0d;
            var absoluteTerms = 0d;
            for (var k = 0; k < count; k++)
            {
                var offset = offsets[first + k];
                var tangent = velocity[i - first - k];
                var (term, scale) = projectedTangent ? ProjectedTangentTerm(offset, tangent, metric.Normal)
                    : DistanceSlopeTerm(offset, tangent);
                value = Math.FusedMultiplyAdd(blend[k], term, value);
                absoluteTerms += blend[k] * scale;
            }
            coefficients[i] = value;
            magnitude = Math.Max(magnitude, Math.Abs(value));
            cancellationScale = Math.Max(cancellationScale, absoluteTerms);
        }

        var zero = 16 * PointQueryRoundoff * cancellationScale;
        return new(coefficients, zero, magnitude <= zero, true);
    }

    private static (double Value, double Scale) DistanceSlopeTerm(Vector3d offset, Vector3d tangent)
    {
        var x = offset.X * tangent.X;
        var y = offset.Y * tangent.Y;
        var z = offset.Z * tangent.Z;
        return (x + y + z, Math.Abs(x) + Math.Abs(y) + Math.Abs(z));
    }

    private static (double Value, double Scale) ProjectedTangentTerm(Vector3d offset, Vector3d tangent, Vector3d normal)
    {
        var x1 = offset.Y * tangent.Z;
        var x2 = offset.Z * tangent.Y;
        var y1 = offset.Z * tangent.X;
        var y2 = offset.X * tangent.Z;
        var z1 = offset.X * tangent.Y;
        var z2 = offset.Y * tangent.X;
        return ((x1 - x2) * normal.X + (y1 - y2) * normal.Y + (z1 - z2) * normal.Z,
            (Math.Abs(x1) + Math.Abs(x2)) * Math.Abs(normal.X) +
            (Math.Abs(y1) + Math.Abs(y2)) * Math.Abs(normal.Y) +
            (Math.Abs(z1) + Math.Abs(z2)) * Math.Abs(normal.Z));
    }

    private static Vector3d[] RationalVelocity(ReadOnlySpan<Vector3d> controls, ReadOnlySpan<double> weights,
        ReadOnlySpan<Vector3d> differences, Span<double> blend)
    {
        var degree = controls.Length - 1;
        var velocity = new Vector3d[checked(2 * degree)];
        for (var i = 0; i < velocity.Length; i++)
        {
            var first = FillProductWeights(degree - 1, degree, i, blend, out var count);
            for (var k = 0; k < count; k++)
            {
                var a = first + k;
                var b = i - a;
                var term = differences[a].Scale(weights[b]).Subtract(controls[b].Scale(weights[a + 1] - weights[a]));
                velocity[i] = velocity[i].Add(term.Scale(blend[k]));
            }
        }
        return velocity;
    }

    private static int FillProductWeights(int m, int n, int index, Span<double> blend, out int count) =>
        SplineControlNet.FillProductWeights(m, n, index, blend, out count);

    internal static List<double> IsolateBernsteinRoots(double[] coefficients, double zero, bool exactBoundaryZeros = false)
    {
        // Work up from the linear derivative so critical points also bound even-multiplicity roots.
        var derivatives = new double[coefficients.Length][];
        derivatives[^1] = coefficients;
        var lowest = coefficients.Length - 1;
        while (lowest > 1)
        {
            var source = derivatives[lowest];
            var derivative = new double[lowest];
            var magnitude = 0d;
            for (var i = 0; i < derivative.Length; i++)
            {
                derivative[i] = source[i + 1] - source[i];
                magnitude = Math.Max(magnitude, Math.Abs(derivative[i]));
            }
            if (magnitude == 0)
                break;
            for (var i = 0; i < derivative.Length; i++)
                derivative[i] /= magnitude;
            derivatives[--lowest] = derivative;
        }

        var work = new double[coefficients.Length];
        var critical = new List<double>();
        var roots = new List<double>();
        for (var degree = lowest; degree < derivatives.Length; degree++)
        {
            var polynomial = derivatives[degree];
            var tolerance = degree == derivatives.Length - 1 ? zero : 12 * PointQueryRoundoff;
            var exactBoundary = exactBoundaryZeros && degree == derivatives.Length - 1;
            roots.Clear();
            var left = 0d;
            var value = polynomial[0];
            foreach (var right in critical)
            {
                var next = EvaluateBernstein(polynomial, right, work);
                AppendBernsteinRoot(polynomial, left, right, value, next, tolerance, work, roots, exactBoundary);
                (left, value) = (right, next);
            }
            AppendBernsteinRoot(polynomial, left, 1, value, polynomial[^1], tolerance, work, roots, exactBoundary);
            (critical, roots) = (roots, critical);
        }
        return critical;
    }

    private static void AppendBernsteinRoot(ReadOnlySpan<double> coefficients, double left, double right,
        double leftValue, double rightValue, double zero, Span<double> work, List<double> roots, bool exactBoundary)
    {
        if (Math.Abs(rightValue) <= (exactBoundary && right == 1 ? 0 : zero))
        {
            if (right < 1)
                roots.Add(right);
            return;
        }
        if (Math.Abs(leftValue) <= (exactBoundary && left == 0 ? 0 : zero) || Math.Sign(leftValue) == Math.Sign(rightValue))
            return;
        while (true)
        {
            var parameter = left + (right - left) * .5;
            if (parameter <= left || parameter >= right)
            {
                var root = Math.Abs(leftValue) <= Math.Abs(rightValue) ? left : right;
                if (root > 0 && root < 1)
                    roots.Add(root);
                return;
            }
            var value = EvaluateBernstein(coefficients, parameter, work);
            if (value == 0)
            {
                roots.Add(parameter);
                return;
            }
            if (Math.Sign(value) == Math.Sign(leftValue))
                (left, leftValue) = (parameter, value);
            else
                (right, rightValue) = (parameter, value);
        }
    }

    internal static double EvaluateBernstein(ReadOnlySpan<double> coefficients, double parameter, Span<double> work)
    {
        coefficients.CopyTo(work);
        var complement = 1 - parameter;
        var t = Vector256.Create(parameter);
        var u = Vector256.Create(complement);
        for (var order = coefficients.Length - 1; order > 0; order--)
        {
            var i = 0;
            if (Vector256.IsHardwareAccelerated)
            {
                // Read both adjacent blocks before overwriting the lower one. Each lane
                // retains the scalar multiply followed by the same fused multiply-add.
                for (; i <= order - Vector256<double>.Count; i += Vector256<double>.Count)
                {
                    var left = Vector256.LoadUnsafe(ref work[i]);
                    var right = Vector256.LoadUnsafe(ref work[i + 1]);
                    Vector256.FusedMultiplyAdd(t, right, u * left).StoreUnsafe(ref work[i]);
                }
            }
            for (; i < order; i++)
                work[i] = Math.FusedMultiplyAdd(parameter, work[i + 1], complement * work[i]);
        }
        return work[0];
    }
}
