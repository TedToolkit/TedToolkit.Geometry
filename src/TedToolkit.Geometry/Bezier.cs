// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the homogeneous Bézier operations in SolidCore's nurbs/bezier.rs.

using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

/// <summary>Algorithms on Bernstein basis functions and homogeneous Bézier control polygons.</summary>
public static partial class Bezier
{
    /// <summary>Evaluates one Bernstein basis function on the unit interval.</summary>
    /// <param name="degree">The degree, from zero through 32767.</param>
    /// <param name="index">The basis index, from zero through the degree.</param>
    /// <param name="parameter">A finite parameter between zero and one.</param>
    /// <exception cref="ArgumentOutOfRangeException">An argument is outside its range.</exception>
    public static double EvaluateBasis(int degree, int index, double parameter)
    {
        if (degree is < 0 or > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (index < 0 || index > degree)
            throw new ArgumentOutOfRangeException(nameof(index));
        if (!(parameter >= 0 && parameter <= 1))
            throw new ArgumentOutOfRangeException(nameof(parameter));

        var coefficient = ScaledNumber.From(1);
        var count = Math.Min(index, degree - index);
        for (var i = 1; i <= count; i++)
            coefficient = coefficient.Multiply(ScaledNumber.From(degree - i + 1)).Divide(ScaledNumber.From(i));
        return coefficient.Multiply(Power(parameter, index)).Multiply(Power(1 - parameter, degree - index)).ToDouble();

        static ScaledNumber Power(double value, int exponent)
        {
            var result = ScaledNumber.From(1);
            var power = ScaledNumber.From(value);
            for (var n = exponent; n > 0; n >>= 1)
            {
                if ((n & 1) != 0)
                    result = result.Multiply(power);
                power = power.Multiply(power);
            }
            return result;
        }
    }

    /// <summary>Writes the nonzero band of a Bernstein product or degree elevation row.</summary>
    /// <param name="firstDegree">The degree of the first factor.</param>
    /// <param name="secondDegree">The second factor's degree, or the degree increment for elevation.</param>
    /// <param name="index">The coefficient index in the combined degree.</param>
    /// <param name="weights">Space for the returned row band, starting at index zero in this span.</param>
    /// <returns>The first contributing index in the first factor and the number of weights written.</returns>
    /// <exception cref="ArgumentException">A degree or index is invalid, the sum exceeds 32767, or the buffer is too short.</exception>
    public static (int FirstIndex, int Count) WriteProductWeights(int firstDegree, int secondDegree, int index, Span<double> weights)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(firstDegree);
        ArgumentOutOfRangeException.ThrowIfNegative(secondDegree);
        var degree = (long)firstDegree + secondDegree;
        if (degree > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(secondDegree), "The sum exceeds the supported Bernstein degree.");
        if (index < 0 || index > degree)
            throw new ArgumentOutOfRangeException(nameof(index));
        var size = Math.Min(firstDegree, index) - Math.Max(0, index - secondDegree) + 1;
        if (weights.Length < size)
            throw new ArgumentException("Provide a destination for the full product row band.", nameof(weights));
        var first = SplineControlNet.FillProductWeights(firstDegree, secondDegree, index, weights, out var count);
        return (first, count);
    }

    /// <summary>Raises a homogeneous Bézier polygon to the target degree.</summary>
    /// <param name="controls">At least one finite control, in parameter order.</param>
    /// <param name="targetDegree">The target degree, at least the original degree.</param>
    /// <exception cref="ArgumentException">A control or degree is invalid.</exception>
    /// <exception cref="ArithmeticException">A result exceeds the finite double range.</exception>
    public static HomogeneousPoint3d[] ElevateDegree(ReadOnlySpan<HomogeneousPoint3d> controls, int targetDegree)
    {
        var source = ReadControls(controls);
        if (targetDegree < source.Length - 1 || targetDegree >= Array.MaxLength)
            throw new ArgumentOutOfRangeException(nameof(targetDegree));
        var result = new HomogeneousPoint3d[targetDegree + 1];
        for (var i = 0; i < result.Length; i++)
            result[i] = SplineDegreeElevation.ElevateBernsteinControl<ProjectiveControl>(source, targetDegree, i).ToPoint();
        return result;
    }

    /// <summary>Splits a homogeneous Bézier polygon at a unit-interval parameter.</summary>
    /// <param name="controls">At least one finite control, in parameter order.</param>
    /// <param name="parameter">The split parameter, including either endpoint.</param>
    /// <returns>The lower and upper portions, each parameterized on its own unit interval.</returns>
    /// <exception cref="ArgumentException">The parameter or a control is invalid.</exception>
    /// <exception cref="ArithmeticException">A result exceeds the finite double range.</exception>
    public static (HomogeneousPoint3d[] Left, HomogeneousPoint3d[] Right) Split(ReadOnlySpan<HomogeneousPoint3d> controls, double parameter)
    {
        if (!(parameter >= 0 && parameter <= 1))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var (left, right) = SplineControlNet.SplitBezier<ProjectiveControl>(ReadControls(controls), parameter);
        return (WriteControls(left), WriteControls(right));
    }

    /// <summary>Reduces a homogeneous Bézier polygon by one degree and estimates the maximum four-dimensional error.</summary>
    /// <param name="controls">At least three finite controls, in parameter order.</param>
    /// <returns>The reduced control polygon and the rounded analytic maximum of the homogeneous error.</returns>
    /// <exception cref="ArgumentException">A control is invalid or the degree is outside 2 through 32767.</exception>
    /// <exception cref="ArithmeticException">A result exceeds the finite double range.</exception>
    public static (HomogeneousPoint3d[] Controls, double HomogeneousError) ReduceDegree(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        var degree = controls.Length - 1;
        if (degree is < 2 or > short.MaxValue)
            throw new ArgumentException("A Bézier reduction requires a degree from 2 through 32767.", nameof(controls));
        var source = ReadControls(controls);
        var reduced = new ProjectiveControl[degree];
        SplineControlNet.ReduceBezier<ProjectiveControl>(source, reduced);
        var middle = (degree - 1) / 2;
        double scale;
        ProjectiveControl difference;
        if ((degree & 1) == 0)
        {
            scale = EvaluateBasis(degree, middle + 1, .5);
            difference = source[middle + 1].Subtract(ProjectiveControl.Blend(reduced[middle], reduced[middle + 1], .5));
        }
        else
        {
            var u = .5 * (1 - Math.Sqrt(1d / degree));
            scale = .5 * (degree - middle) / degree * Math.Abs(EvaluateBasis(degree, middle, u) - EvaluateBasis(degree, middle + 1, u));
            var left = ProjectiveControl.Blend(reduced[middle - 1], source[middle], (double)degree / (degree - middle));
            var right = ProjectiveControl.Blend(reduced[middle + 1], source[middle + 1], (double)degree / (middle + 1));
            difference = left.Subtract(right);
        }
        var error = difference.SquaredNorm().SquareRoot().Multiply(ScaledNumber.From(scale)).ToDouble();
        if (!double.IsFinite(error))
            throw new ArithmeticException("The homogeneous reduction error exceeds the finite double range.");
        return (WriteControls(reduced), error);
    }

    /// <summary>Constructs the adjacent homogeneous Bézier portion by continuing the polynomial for one interval width.</summary>
    /// <param name="controls">At least one finite control, in parameter order.</param>
    /// <param name="end">The endpoint to continue beyond.</param>
    /// <returns>The continued controls in increasing parameter order.</returns>
    /// <exception cref="ArgumentException">The end or a control is invalid.</exception>
    /// <exception cref="ArithmeticException">A result exceeds the finite double range.</exception>
    public static HomogeneousPoint3d[] Continue(ReadOnlySpan<HomogeneousPoint3d> controls, CurveEnd end)
    {
        ValidateEnd(end);
        var (left, right) = SplineControlNet.SplitBezier<ProjectiveControl>(ReadControls(controls), end == CurveEnd.Start ? -1 : 2);
        var result = end == CurveEnd.Start ? left : right;
        Array.Reverse(result);
        return WriteControls(result);
    }

    /// <summary>Reflects every homogeneous control through the chosen endpoint control in four dimensions.</summary>
    /// <param name="controls">At least one finite control, in parameter order.</param>
    /// <param name="end">The endpoint control used as the center of reflection.</param>
    /// <exception cref="ArgumentException">The end or a control is invalid.</exception>
    /// <exception cref="ArithmeticException">A result exceeds the finite double range.</exception>
    public static HomogeneousPoint3d[] ReflectInEndpoint(ReadOnlySpan<HomogeneousPoint3d> controls, CurveEnd end)
    {
        ValidateEnd(end);
        var source = ReadControls(controls);
        var origin = end == CurveEnd.Start ? source[0] : source[^1];
        for (var i = 0; i < source.Length; i++)
            source[i] = origin.Add(origin.Subtract(source[i]));
        return WriteControls(source);
    }

    private static void ValidateEnd(CurveEnd end)
    {
        if (end is not CurveEnd.Start and not CurveEnd.End)
            throw new ArgumentOutOfRangeException(nameof(end));
    }

    private static ProjectiveControl[] ReadControls(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        if (controls.IsEmpty)
            throw new ArgumentException("Provide at least one homogeneous control.", nameof(controls));
        var result = new ProjectiveControl[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            if (!controls[i].Numerator.IsFinite || !double.IsFinite(controls[i].Weight))
                throw new ArgumentException("Every homogeneous control must be finite.", nameof(controls));
            result[i] = ProjectiveControl.From(controls[i]);
        }
        return result;
    }

    private static HomogeneousPoint3d[] WriteControls(ReadOnlySpan<ProjectiveControl> controls)
    {
        var result = new HomogeneousPoint3d[controls.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = controls[i].ToPoint();
        return result;
    }
}
