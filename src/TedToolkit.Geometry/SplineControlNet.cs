using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

internal interface ISplineControl<T> where T : struct, ISplineControl<T>
{
    static abstract T Blend(T left, T right, double fraction);

    static abstract T Blend(T left, T right, double parameter, double lower, double upper);
}

internal static class SplineControlNet
{
    internal static (T[] Left, T[] Right) SplitBezier<T>(ReadOnlySpan<T> source, double fraction)
        where T : struct, ISplineControl<T> => SplitBezier<T, double>(source, fraction, static (a, b, t) => T.Blend(a, b, t));

    internal static (T[] Left, T[] Right) SplitBezier<T, TFraction>(ReadOnlySpan<T> source, TFraction fraction,
        Func<T, T, TFraction, T> blend)
    {
        var work = source.ToArray();
        var left = new T[source.Length];
        var right = new T[source.Length];
        left[0] = work[0];
        right[^1] = work[^1];
        for (var row = 1; row < source.Length; row++)
        {
            var last = source.Length - row - 1;
            for (var i = 0; i <= last; i++)
                work[i] = blend(work[i], work[i + 1], fraction);
            left[row] = work[0];
            right[last] = work[last];
        }
        return (left, right);
    }

    internal static (Point3d Point, double Weight) BlendCartesian(
        Point3d a, Point3d b, double firstWeight, double secondWeight, double left, double right, double width)
    {
        if (left == 0)
            return (b, secondWeight);
        if (right == 0)
            return (a, firstWeight);

        var leftFraction = left / width;
        var rightFraction = right / width;
        var weight = firstWeight;
        if (firstWeight != secondWeight)
        {
            // Factor the weighted knot distances before combining, without forming weighted Cartesian coordinates.
            var first = ScaledProduct(left, firstWeight, out var firstPower);
            var second = ScaledProduct(right, secondWeight, out var secondPower);
            var power = Math.Max(firstPower, secondPower);
            first = Math.ScaleB(first, firstPower - power);
            second = Math.ScaleB(second, secondPower - power);
            var sum = first + second;
            leftFraction = first / sum;
            rightFraction = second / sum;
            var widthPower = Math.ILogB(width);
            var combinedWeight = Math.ScaleB(sum / Math.ScaleB(width, -widthPower), power - widthPower);
            weight = Math.Clamp(combinedWeight, Math.Min(firstWeight, secondWeight), Math.Max(firstWeight, secondWeight));
        }

        return (new Point3d(Blend(a.X, b.X), Blend(a.Y, b.Y), Blend(a.Z, b.Z)), weight);

        double Blend(double first, double second) =>
            Math.Clamp(first * leftFraction + second * rightFraction, Math.Min(first, second), Math.Max(first, second));
    }

    internal static double ScaledProduct(double first, double second, out int power)
    {
        var firstPower = Math.ILogB(first);
        var secondPower = Math.ILogB(second);
        power = firstPower + secondPower;
        return Math.ScaleB(first, -firstPower) * Math.ScaleB(second, -secondPower);
    }

    internal static T Blossom<T>(ReadOnlySpan<double> knots, int first, ReadOnlySpan<double> parameters, Span<T> controls)
        where T : struct, ISplineControl<T>
    {
        var degree = parameters.Length;
        for (var order = 1; order <= degree; order++)
        {
            var parameter = parameters[order - 1];
            for (var i = degree; i >= order; i--)
            {
                var index = first + i;
                controls[i] = T.Blend(controls[i - 1], controls[i], parameter,
                    knots[index], knots[index + degree - order + 1]);
            }
        }
        return controls[degree];
    }

    internal static void ReduceBezier<T>(ReadOnlySpan<T> source, Span<T> destination)
        where T : struct, ISplineControl<T>
    {
        var degree = destination.Length;
        var middle = (degree - 1) / 2;
        var odd = degree % 2 != 0;
        destination[0] = source[0];
        destination[^1] = source[^1];

        // Invert the one-degree elevation blends from both endpoints.
        for (var i = 1; i <= middle - (odd ? 1 : 0); i++)
            destination[i] = T.Blend(destination[i - 1], source[i], (double)degree / (degree - i));
        for (var i = degree - 2; i > middle; i--)
            destination[i] = T.Blend(destination[i + 1], source[i + 1], (double)degree / (i + 1));
        if (odd)
        {
            var fromLeft = T.Blend(destination[middle - 1], source[middle], (double)degree / (degree - middle));
            var fromRight = T.Blend(destination[middle + 1], source[middle + 1], (double)degree / (middle + 1));
            destination[middle] = T.Blend(fromLeft, fromRight, .5);
        }
    }

    internal static (int Left, int Right, double LeftFactor, double RightFactor) RecoverKnotRemovalSides<T>(
        ReadOnlySpan<double> knots, int degree, ReadOnlySpan<T> controls, Span<T> scratch, int first, int last,
        int removed, double parameter, Func<T, T, double, double, T> recover)
    {
        var offset = first - 1;
        scratch[0] = controls[0];
        scratch[last + 1 - offset] = controls[last + 1 - offset];
        var left = first;
        var right = last;
        var leftFactor = 0.5;
        var rightFactor = 0.5;
        for (; right - left > removed; left++, right--)
        {
            var leftWidth = knots[left + degree + 1] - knots[left];
            var leftDistance = parameter - knots[left];
            var rightWidth = knots[right + degree - removed + 1] - knots[right - removed];
            var rightDistance = knots[right + degree - removed + 1] - parameter;
            leftFactor = leftWidth / leftDistance;
            rightFactor = rightWidth / rightDistance;
            scratch[left - offset] = recover(controls[left - offset], scratch[left - offset - 1], leftWidth, leftDistance);
            scratch[right - offset] = recover(controls[right - offset], scratch[right - offset + 1], rightWidth, rightDistance);
        }
        return (left, right, leftFactor, rightFactor);
    }

    internal static double EstimateKnotRemovalResidual(ReadOnlySpan<double> knots, int degree,
        double parameter, int first, int last, ReadOnlySpan<ProjectiveControl> controls, Span<ProjectiveControl> work)
    {
        var offset = first - 1;
        var (left, right, _, _) = RecoverKnotRemovalSides(knots, degree, controls, work,
            first, last, removed: 0, parameter, ProjectiveControl.Recover);
        var a = work[left - offset - 1];
        var b = work[right - offset + 1];
        var error = right < left ? a.Subtract(b) : controls[left - offset].Subtract(
            ProjectiveControl.Blend(a, b, parameter, knots[left], knots[left + degree + 1]));
        var residual = error.SquaredNorm().SquareRoot().ToDouble();
        if (!double.IsFinite(residual))
            throw new ArithmeticException("The knot-removal residual exceeds the finite double range.");
        return residual;
    }

    internal static double BatchRemovalBlend(ReadOnlySpan<double> knots, int degree, int left, double parameter)
    {
        var first = parameter - knots[left - 1];
        var second = parameter - knots[left];
        var firstWidth = knots[left + degree] - knots[left - 1];
        var secondWidth = knots[left + degree + 1] - knots[left];
        var a = first / firstWidth;
        var b = second / secondWidth;
        var scale = Math.Max(first, second);
        if (!double.IsNormal(a) && !double.IsNormal(b) && scale > 0 && firstWidth > 0 && secondWidth > 0)
        {
            // A common rescaling keeps the quotient of the forward ratios defined when both underflow.
            a = (first / scale) / firstWidth;
            b = (second / scale) / secondWidth;
        }
        return a / (a + b);
    }

    internal static int FillProductWeights(int m, int n, int index, Span<double> blend, out int count)
    {
        // Start at the mode of the binomial weights and avoid forming the coefficients.
        var first = Math.Max(0, index - n);
        var last = Math.Min(m, index);
        var pivot = Math.Clamp((int)((index + 1d) * (m + 1d) / (m + n + 2d)), first, last);
        count = last - first + 1;
        blend[pivot - first] = 1;
        var mass = 1d;
        for (var j = pivot; j < last; j++)
        {
            var weight = blend[j - first] * ((m - j) / (j + 1d)) * ((index - j) / (n - index + j + 1d));
            blend[j + 1 - first] = weight;
            mass += weight;
        }
        for (var j = pivot; j > first; j--)
        {
            var weight = blend[j - first] * (j / (m - j + 1d)) * ((n - index + j) / (index - j + 1d));
            blend[j - 1 - first] = weight;
            mass += weight;
        }
        for (var j = 0; j < count; j++)
            blend[j] /= mass;
        return first;
    }
}
