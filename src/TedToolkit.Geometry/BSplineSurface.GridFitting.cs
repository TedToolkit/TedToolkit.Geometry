// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitCalcSrfParamValues, N_FitSrfToPts, N_FitSrfToPtsKnots, and N_FitSrfLstSqApprox in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates a rectangular point grid with a polynomial tensor-product B-spline.</summary>
    /// <param name="points">Finite samples stored with V varying fastest.</param>
    /// <param name="countU">The number of sample sites in U.</param>
    /// <param name="countV">The number of sample sites in V.</param>
    /// <param name="degreeU">The positive U degree, less than <paramref name="countU"/>.</param>
    /// <param name="degreeV">The positive V degree, less than <paramref name="countV"/>.</param>
    /// <param name="parameterization">The rule for assigning common U and V sample sites on the unit square.</param>
    /// <returns>A clamped surface through the samples at the assigned sites.</returns>
    /// <remarks>Distance-based parameterization averages normalized sites of noncollapsed sample lines independently in each direction.</remarks>
    /// <exception cref="ArgumentException">The grid, degrees, or parameterization are invalid.</exception>
    /// <exception cref="ArithmeticException">The assigned sites or interpolating controls cannot be represented.</exception>
    public static BSplineSurface InterpolateGrid(ReadOnlySpan<Point3d> points, int countU, int countV,
        int degreeU, int degreeV, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateSampleGrid(points, countU, countV, countU, countV, degreeU, degreeV);
        var (u, v) = GetGridParameters(points, countU, countV, parameterization);
        return FitGrid(points, u, v, countU, countV, degreeU, degreeV, leastSquares: false);
    }

    /// <summary>Interpolates a rectangular point grid at its supplied UV sample sites.</summary>
    /// <param name="points">Finite samples stored with V varying fastest.</param>
    /// <param name="parametersU">Strictly increasing finite U sites with finite total width.</param>
    /// <param name="parametersV">Strictly increasing finite V sites with finite total width.</param>
    /// <param name="degreeU">The positive U degree, less than the U site count.</param>
    /// <param name="degreeV">The positive V degree, less than the V site count.</param>
    /// <returns>A clamped surface whose domain is bounded by the supplied sites.</returns>
    /// <exception cref="ArgumentException">The grid, degrees, or parameters are invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolating controls cannot be represented.</exception>
    public static BSplineSurface InterpolateGrid(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parametersU,
        ReadOnlySpan<double> parametersV, int degreeU, int degreeV)
    {
        var countU = parametersU.Length;
        var countV = parametersV.Length;
        ValidateSampleGrid(points, countU, countV, countU, countV, degreeU, degreeV);
        ValidateGridParameters(parametersU, nameof(parametersU));
        ValidateGridParameters(parametersV, nameof(parametersV));
        return FitGrid(points, parametersU, parametersV, countU, countV, degreeU, degreeV, leastSquares: false);
    }

    /// <summary>Fits a polynomial spline to a rectangular point grid by sequential least squares.</summary>
    /// <param name="points">Finite samples stored with V varying fastest.</param>
    /// <param name="countU">The number of sample sites in U.</param>
    /// <param name="countV">The number of sample sites in V.</param>
    /// <param name="controlCountU">The desired number of U controls, at most <paramref name="countU"/>.</param>
    /// <param name="controlCountV">The desired number of V controls, at most <paramref name="countV"/>.</param>
    /// <param name="degreeU">The positive U degree, less than <paramref name="controlCountU"/>.</param>
    /// <param name="degreeV">The positive V degree, less than <paramref name="controlCountV"/>.</param>
    /// <param name="parameterization">The rule for assigning common U and V sample sites on the unit square.</param>
    /// <returns>A clamped fit that interpolates the four corner samples.</returns>
    /// <remarks>Each directional fit holds both endpoints fixed. Two controls use the end samples of that direction.
    /// When either direction uses more than two controls, the basis workspace may hold at most 1 GiB of doubles.
    /// Its row count is the larger sample count minus two and its column count is the larger degree plus one.</remarks>
    /// <exception cref="ArgumentException">The grid, counts, degrees, or parameterization are invalid, or the basis workspace exceeds its limit.</exception>
    /// <exception cref="ArithmeticException">The fit is singular or the controls cannot be represented.</exception>
    public static BSplineSurface ApproximateGrid(ReadOnlySpan<Point3d> points, int countU, int countV,
        int controlCountU, int controlCountV, int degreeU, int degreeV,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateSampleGrid(points, countU, countV, controlCountU, controlCountV, degreeU, degreeV);
        // SolidCore's lst_sq_approx reserves one shared basis block for both directions.
        const int maximumBasisEntries = (1 << 30) / sizeof(double);
        var rows = Math.Max(countU, countV) - 2L;
        var columns = Math.Max(degreeU, degreeV) + 1L;
        if ((controlCountU > 2 || controlCountV > 2) && checked(rows * columns) > maximumBasisEntries)
        {
            ValidateGridParameterization(parameterization);
            throw new ArgumentException("The least-squares basis workspace exceeds 1 GiB.", nameof(points));
        }

        var (u, v) = GetGridParameters(points, countU, countV, parameterization);
        return FitGrid(points, u, v, controlCountU, controlCountV, degreeU, degreeV, leastSquares: true);
    }

    /// <summary>Fits an ordered rectangular grid using one control per sample and chord-length spacing.</summary>
    /// <param name="points">Exactly the finite points of the grid, with V varying fastest.</param>
    /// <param name="countU">The number of samples in U.</param>
    /// <param name="countV">The number of samples in V.</param>
    /// <param name="degreeU">The positive U degree, less than the U count.</param>
    /// <param name="degreeV">The positive V degree, less than the V count.</param>
    /// <returns>A clamped polynomial surface on the unit square.</returns>
    /// <remarks>The basis workspace follows the size limit of <see cref="ApproximateGrid"/>.</remarks>
    /// <exception cref="ArgumentException">The input dimensions, points, or degrees are invalid, or the basis workspace exceeds its limit.</exception>
    /// <exception cref="ArithmeticException">The parameters or control net cannot be computed.</exception>
    public static BSplineSurface ApproximateOrderedPoints(ReadOnlySpan<Point3d> points, int countU, int countV,
        int degreeU = 3, int degreeV = 3) => ApproximateGrid(points, countU, countV, countU, countV, degreeU, degreeV);

    private static void ValidateSampleGrid(ReadOnlySpan<Point3d> points, int countU, int countV,
        int controlCountU, int controlCountV, int degreeU, int degreeV)
    {
        ValidateGridSamples(points, countU, countV);
        if (controlCountU < 2 || controlCountU > countU)
            throw new ArgumentOutOfRangeException(nameof(controlCountU));
        if (controlCountV < 2 || controlCountV > countV)
            throw new ArgumentOutOfRangeException(nameof(controlCountV));
        if (degreeU < 1 || degreeU >= controlCountU)
            throw new ArgumentOutOfRangeException(nameof(degreeU));
        if (degreeV < 1 || degreeV >= controlCountV)
            throw new ArgumentOutOfRangeException(nameof(degreeV));
    }

    private static void ValidateGridSamples(ReadOnlySpan<Point3d> points, int countU, int countV, int minimumCount = 2)
    {
        if (countU < minimumCount || countV < minimumCount || (long)countU * countV != points.Length)
            throw new ArgumentException("The samples must form the specified rectangular grid with sufficient sites on each axis.", nameof(points));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("The samples must be finite.", nameof(points));
    }

    private static void ValidateGridParameters(ReadOnlySpan<double> parameters, string name)
    {
        if (!double.IsFinite(parameters[^1] - parameters[0]))
            throw new ArgumentException("The sample parameter interval must have finite width.", name);
        for (var i = 1; i < parameters.Length; i++)
            if (!(parameters[i] > parameters[i - 1]))
                throw new ArgumentException("The sample parameters must increase strictly.", name);
    }

    private static (double[] U, double[] V) GetGridParameters(ReadOnlySpan<Point3d> points, int countU, int countV,
        SplineInterpolationParameterization parameterization, bool requireDistinct = true) =>
        GetGridParameters(points, countU, countV, parameterization, static (a, b) => PositionOffset(a, b).Length, requireDistinct);

    private static (double[] U, double[] V) GetGridParameters<T>(ReadOnlySpan<T> points, int countU, int countV,
        SplineInterpolationParameterization parameterization, Func<T, T, ScaledNumber> measure, bool requireDistinct)
    {
        ValidateGridParameterization(parameterization);
        var u = new double[countU];
        var v = new double[countV];
        if (!FillGridParameters(points, u, countV, countV, 1, parameterization, measure) ||
            !FillGridParameters(points, v, countU, 1, countV, parameterization, measure))
            throw new ArithmeticException("Distance-based parameterization needs a noncollapsed sample line on each axis.");
        if (requireDistinct)
        {
            RequireDistinctGridSites(u);
            RequireDistinctGridSites(v);
        }
        return (u, v);
    }

    private static void ValidateGridParameterization(SplineInterpolationParameterization parameterization)
    {
        if (parameterization is not (SplineInterpolationParameterization.Uniform or
            SplineInterpolationParameterization.ChordLength or SplineInterpolationParameterization.Centripetal))
            throw new ArgumentOutOfRangeException(nameof(parameterization));
    }

    private static bool FillGridParameters(ReadOnlySpan<Point3d> points, Span<double> parameters,
        int lineCount, int step, int lineStride, SplineInterpolationParameterization parameterization) =>
        FillGridParameters(points, parameters, lineCount, step, lineStride, parameterization,
            static (a, b) => PositionOffset(a, b).Length);

    private static bool FillGridParameters<T>(ReadOnlySpan<T> points, Span<double> parameters,
        int lineCount, int step, int lineStride, SplineInterpolationParameterization parameterization,
        Func<T, T, ScaledNumber> measure)
    {
        parameters[^1] = 1;
        if (parameterization == SplineInterpolationParameterization.Uniform)
        {
            if (parameters.Length == 1)
                return true;
            var increment = 1d / (parameters.Length - 1);
            for (var i = 1; i < parameters.Length - 1; i++)
                parameters[i] = i * increment;
            return true;
        }

        var lengths = new ScaledNumber[parameters.Length];
        var limit = ScaledNumber.From(1e-7);
        var contributingLines = 0;
        for (var line = 0; line < lineCount; line++)
        {
            var previous = points[line * lineStride];
            var total = default(ScaledNumber);
            for (var i = 1; i < parameters.Length; i++)
            {
                var point = points[line * lineStride + i * step];
                var distance = measure(point, previous);
                if (parameterization == SplineInterpolationParameterization.Centripetal)
                    distance = distance.SquareRoot();
                total = total.Add(distance);
                lengths[i] = total;
                previous = point;
            }
            if (total.MagnitudeWithin(limit))
                continue;
            contributingLines++;
            for (var i = 1; i < parameters.Length - 1; i++)
                parameters[i] += lengths[i].Divide(total).ToDouble();
        }
        if (contributingLines == 0)
            return false;
        for (var i = 1; i < parameters.Length - 1; i++)
            parameters[i] /= contributingLines;
        return true;
    }

    private static void RequireDistinctGridSites(ReadOnlySpan<double> parameters)
    {
        for (var i = 1; i < parameters.Length; i++)
            if (!(parameters[i - 1] < parameters[i]))
                throw new ArithmeticException("The sample grid does not produce distinct parameter sites.");
    }

    private static BSplineSurface FitGrid(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> u, ReadOnlySpan<double> v,
        int countU, int countV, int degreeU, int degreeV, bool leastSquares, double[]? knotsU = null, double[]? knotsV = null)
    {
        var fitU = new GridAxisFit(u, countU, degreeU, leastSquares, knotsU);
        var fitV = new GridAxisFit(v, countV, degreeV, leastSquares, knotsV);
        var controls = FitTensorGrid(points, u.Length, v.Length, countU, countV, fitU, fitV,
            static (axis, samples, fitted) => axis.Solve(samples, fitted));
        return new BSplineSurface(degreeU, degreeV, controls, fitU.Knots, fitV.Knots);
    }

    private delegate void SolveGridLine<T>(GridAxisFit axis, ReadOnlySpan<T> samples, Span<T> fitted);

    private static T[] FitTensorGrid<T>(ReadOnlySpan<T> samples, int sitesU, int sitesV, int countU, int countV,
        GridAxisFit fitU, GridAxisFit fitV, SolveGridLine<T> solve)
    {
        var line = new T[sitesU];
        var fittedLine = new T[countU];
        var intermediate = new T[countU * sitesV];
        for (var j = 0; j < sitesV; j++)
        {
            for (var i = 0; i < sitesU; i++)
                line[i] = samples[i * sitesV + j];
            solve(fitU, line, fittedLine);
            for (var i = 0; i < countU; i++)
                intermediate[i * sitesV + j] = fittedLine[i];
        }
        var controls = new T[countU * countV];
        for (var i = 0; i < countU; i++)
            solve(fitV, intermediate.AsSpan(i * sitesV, sitesV), controls.AsSpan(i * countV, countV));
        return controls;
    }

    private sealed class GridAxisFit
    {
        private readonly int _degree;
        private readonly SplineCollocation? _interpolation;
        private readonly BSplineCurve.RefitNormalEquations? _approximation;
        private readonly int[] _firstControls = [];
        private readonly double[] _basisRows = [];
        private readonly double[] _rhsY = [];
        private readonly double[] _rhsZ = [];
        private readonly bool _leastSquares;
        private readonly int _firstFree;
        private readonly int _endFree;
        private readonly int _sampleRowOffset;
        private readonly double _startDerivativeStep;
        private readonly double _endDerivativeStep;

        public GridAxisFit(ReadOnlySpan<double> sites, int count, int degree, bool leastSquares,
            double[]? prescribedKnots = null, bool constrainStart = false, bool constrainEnd = false, bool homogeneous = false)
        {
            _degree = degree;
            Knots = prescribedKnots ?? (leastSquares
                ? BSplineCurve.ApproximationKnots(sites, count, degree)
                : BSplineCurve.AverageInterpolationKnots(sites, degree, 0, 0));
            if (count == 2 || !leastSquares && degree == 1 &&
                (prescribedKnots is null || sites.SequenceEqual(Knots.AsSpan(1, count))))
                return;
            if (leastSquares)
            {
                _leastSquares = true;
                _firstFree = constrainStart ? 2 : 1;
                _endFree = count - (constrainEnd ? 2 : 1);
                var freeCount = _endFree - _firstFree;
                if (freeCount < 0)
                    throw new ArgumentException("The fixed endpoints and derivative constraints overlap.");
                if (constrainStart)
                    _startDerivativeStep = (Knots[degree + 1] - Knots[1]) / degree;
                if (constrainEnd)
                    _endDerivativeStep = (Knots[count] - Knots[count - 1]) / degree;
                if (freeCount == 0)
                    return;
                _approximation = new(freeCount, Math.Min(degree, freeCount - 1));
                _firstControls = new int[sites.Length - 2];
                _basisRows = new double[checked(_firstControls.Length * (degree + 1))];
                _rhsY = new double[freeCount];
                _rhsZ = new double[freeCount];
                for (var i = 1; i < sites.Length - 1; i++)
                {
                    var basis = _basisRows.AsSpan((i - 1) * (degree + 1), degree + 1);
                    var first = SplineBasis.Evaluate(Knots, sites[i], basis, [], SplineKnotSide.Left);
                    _firstControls[i - 1] = first;
                    var lower = Math.Max(first, _firstFree);
                    var upper = Math.Min(first + degree, _endFree - 1);
                    for (var j = lower; j <= upper; j++)
                        for (var k = lower; k <= j; k++)
                            _approximation.Add(j - _firstFree, k - _firstFree, basis[j - first] * basis[k - first]);
                }
                if (!_approximation.TryFactor(stabilize: false))
                    throw new ArithmeticException("The surface least-squares system is numerically singular.");
                return;
            }

            _sampleRowOffset = constrainStart ? 1 : 0;
            _interpolation = new(count, prescribedKnots is null ? degree - 1 : degree, rational: homogeneous);
            _interpolation.Set(0, 0, 1);
            _interpolation.Set(count - 1, count - 1, 1);
            if (constrainStart)
            {
                _interpolation.Set(1, 0, -1);
                _interpolation.Set(1, 1, 1);
                _startDerivativeStep = (Knots[degree + 1] - Knots[1]) / degree;
            }
            if (constrainEnd)
            {
                _interpolation.Set(count - 2, count - 2, -1);
                _interpolation.Set(count - 2, count - 1, 1);
                _endDerivativeStep = (Knots[count] - Knots[count - 1]) / degree;
            }
            Span<double> coefficients = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
            for (var i = 1; i < sites.Length - 1; i++)
            {
                var first = SplineBasis.Evaluate(Knots, sites[i], coefficients, [], SplineKnotSide.Left);
                for (var j = 0; j < coefficients.Length; j++)
                    _interpolation.Set(i + _sampleRowOffset, first + j, coefficients[j]);
            }
        }

        public double[] Knots { get; }

        public void SolveScalars(ReadOnlySpan<double> samples, Span<double> controls)
        {
            if (_interpolation is null)
            {
                samples.CopyTo(controls);
                return;
            }

            var maximum = 0d;
            foreach (var sample in samples)
                maximum = Math.Max(maximum, Math.Abs(sample));
            var power = maximum == 0 ? 0 : Math.ILogB(maximum);
            for (var i = 0; i < samples.Length; i++)
                _interpolation.SetValue(i, new(Math.ScaleB(samples[i], -power), 0, 0));
            _interpolation.SolveScalars(controls);
            controls[0] = samples[0];
            controls[^1] = samples[^1];
            for (var i = 1; i < controls.Length - 1; i++)
            {
                controls[i] = Math.ScaleB(controls[i], power);
                if (!double.IsFinite(controls[i]))
                    throw new ArithmeticException("The fitted scalar coefficients exceed the finite range.");
            }
        }

        public void SolveHomogeneous(ReadOnlySpan<HomogeneousPoint3d> samples, Span<HomogeneousPoint3d> controls)
        {
            if (_interpolation is null)
            {
                samples.CopyTo(controls);
                return;
            }

            var x = 0d;
            var y = 0d;
            var z = 0d;
            var w = 0d;
            foreach (var sample in samples)
            {
                x = Math.Max(x, Math.Abs(sample.Numerator.X));
                y = Math.Max(y, Math.Abs(sample.Numerator.Y));
                z = Math.Max(z, Math.Abs(sample.Numerator.Z));
                w = Math.Max(w, Math.Abs(sample.Weight));
            }
            var powerX = x == 0 ? 0 : Math.ILogB(x);
            var powerY = y == 0 ? 0 : Math.ILogB(y);
            var powerZ = z == 0 ? 0 : Math.ILogB(z);
            var powerW = w == 0 ? 0 : Math.ILogB(w);
            for (var i = 0; i < samples.Length; i++)
            {
                var sample = samples[i];
                _interpolation.SetValue(i, Scale(sample.Numerator, -powerX, -powerY, -powerZ), Math.ScaleB(sample.Weight, -powerW));
            }
            _interpolation.SolveHomogeneous(controls);
            controls[0] = samples[0];
            controls[^1] = samples[^1];
            for (var i = 1; i < controls.Length - 1; i++)
            {
                var value = controls[i];
                var numerator = Scale(value.Numerator, powerX, powerY, powerZ);
                var weight = Math.ScaleB(value.Weight, powerW);
                if (!numerator.IsFinite || !double.IsFinite(weight))
                    throw new ArithmeticException("The fitted homogeneous controls exceed the finite range.");
                controls[i] = new(numerator, weight);
            }

            static Vector3d Scale(Vector3d value, int x, int y, int z) =>
                new(Math.ScaleB(value.X, x), Math.ScaleB(value.Y, y), Math.ScaleB(value.Z, z));
        }

        public void Solve(ReadOnlySpan<Point3d> samples, Span<Point3d> controls,
            Vector3d? startDerivative = null, Vector3d? endDerivative = null)
        {
            if (_interpolation is null && !_leastSquares)
            {
                if (samples.Length == controls.Length)
                    samples.CopyTo(controls);
                else
                {
                    controls[0] = samples[0];
                    controls[^1] = samples[^1];
                }
                return;
            }

            var startDifference = startDerivative.GetValueOrDefault().Scale(_startDerivativeStep);
            var endDifference = endDerivative.GetValueOrDefault().Scale(_endDerivativeStep);
            if (!startDifference.IsFinite || !endDifference.IsFinite)
                throw new ArithmeticException("An endpoint control difference exceeds the finite coordinate range.");
            var x = Math.Max(Math.Abs(startDifference.X), Math.Abs(endDifference.X));
            var y = Math.Max(Math.Abs(startDifference.Y), Math.Abs(endDifference.Y));
            var z = Math.Max(Math.Abs(startDifference.Z), Math.Abs(endDifference.Z));
            foreach (var point in samples)
            {
                x = Math.Max(x, Math.Abs(point.X));
                y = Math.Max(y, Math.Abs(point.Y));
                z = Math.Max(z, Math.Abs(point.Z));
            }
            var powerX = x == 0 ? 0 : Math.ILogB(x);
            var powerY = y == 0 ? 0 : Math.ILogB(y);
            var powerZ = z == 0 ? 0 : Math.ILogB(z);
            if (_interpolation is not null)
            {
                _interpolation.SetValue(0, Scale(samples[0]));
                _interpolation.SetValue(controls.Length - 1, Scale(samples[^1]));
                for (var i = 1; i < samples.Length - 1; i++)
                    _interpolation.SetValue(i + _sampleRowOffset, Scale(samples[i]));
                if (startDerivative.HasValue)
                    _interpolation.SetValue(1, Scale(startDifference.AsPoint()));
                if (endDerivative.HasValue)
                    _interpolation.SetValue(controls.Length - 2, Scale(endDifference.AsPoint()));
                _interpolation.Solve(controls);
            }
            else
            {
                controls[0] = Scale(samples[0]).AsPoint();
                controls[^1] = Scale(samples[^1]).AsPoint();
                if (_firstFree == 2)
                    controls[1] = controls[0].Along(Scale(startDifference.AsPoint()), 1);
                if (_endFree == controls.Length - 2)
                    controls[^2] = controls[^1].Along(Scale(endDifference.AsPoint()), -1);
                SolveFreeControls(samples, controls, powerX, powerY, powerZ);
            }

            controls[0] = samples[0];
            controls[^1] = samples[^1];
            for (var i = 1; i < controls.Length - 1; i++)
            {
                var point = controls[i];
                controls[i] = new(Math.ScaleB(point.X, powerX), Math.ScaleB(point.Y, powerY), Math.ScaleB(point.Z, powerZ));
                if (!controls[i].IsFinite)
                    throw new ArithmeticException("The fitted surface controls exceed the finite coordinate range.");
            }

            Vector3d Scale(Point3d point) =>
                new(Math.ScaleB(point.X, -powerX), Math.ScaleB(point.Y, -powerY), Math.ScaleB(point.Z, -powerZ));
        }

        private void SolveFreeControls(ReadOnlySpan<Point3d> samples, Span<Point3d> controls, int x, int y, int z)
        {
            if (_approximation is not { } matrix)
                return;
            var rhsX = matrix.RightHandSide;
            Array.Clear(rhsX);
            Array.Clear(_rhsY);
            Array.Clear(_rhsZ);
            for (var i = 0; i < _firstControls.Length; i++)
            {
                var basis = _basisRows.AsSpan(i * (_degree + 1), _degree + 1);
                var first = _firstControls[i];
                var sample = samples[i + 1];
                var residual = new Vector3d(Math.ScaleB(sample.X, -x), Math.ScaleB(sample.Y, -y), Math.ScaleB(sample.Z, -z));
                for (var j = 0; j < basis.Length; j++)
                {
                    var index = first + j;
                    if (index < _firstFree || index >= _endFree)
                        residual = residual.Subtract(controls[index].OffsetFrom(default).Scale(basis[j]));
                }
                for (var j = Math.Max(first, _firstFree); j < Math.Min(_endFree, first + basis.Length); j++)
                {
                    var coefficient = basis[j - first];
                    var index = j - _firstFree;
                    rhsX[index] += coefficient * residual.X;
                    _rhsY[index] += coefficient * residual.Y;
                    _rhsZ[index] += coefficient * residual.Z;
                }
            }
            if (!matrix.SolveFactored(rhsX) || !matrix.SolveFactored(_rhsY) || !matrix.SolveFactored(_rhsZ))
                throw new ArithmeticException("The surface least-squares controls cannot be solved.");
            for (var i = 0; i < rhsX.Length; i++)
                controls[_firstFree + i] = new(rhsX[i], _rhsY[i], _rhsZ[i]);
        }
    }
}
