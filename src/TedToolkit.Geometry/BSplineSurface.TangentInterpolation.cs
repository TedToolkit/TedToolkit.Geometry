// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfInterpTangents and its directional fits, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Defines sample sites, knots, and boundary constraints along one direction of a surface fit.</summary>
/// <param name="sampleCount">The number of samples along the axis, at least two.</param>
/// <param name="degree">The degree along the axis, below the sample count and at least two if constrained.</param>
/// <param name="parameters">The increasing sample parameters, or empty to use chord-length spacing.</param>
/// <param name="startConstraints">Vectors on the minimum boundary in transverse sample order. Null entries omit individual constraints.</param>
/// <param name="endConstraints">Vectors on the maximum boundary in transverse sample order. Null entries omit individual constraints.</param>
/// <param name="knots">The expanded clamped knot vector on the supplied parameter domain, or empty to average the sites.</param>
/// <remarks>
/// When both boundary lists are empty, a closed axis gets matching derivatives at opposing boundary sample sites.
/// A list containing only nulls lets the caller omit constraints and suppress that automatic detection.
/// </remarks>
public readonly ref struct SurfaceInterpolationAxis(int sampleCount, int degree,
    ReadOnlySpan<double> parameters = default, ReadOnlySpan<Vector3d?> startConstraints = default,
    ReadOnlySpan<Vector3d?> endConstraints = default, ReadOnlySpan<double> knots = default)
{
    /// <summary>The number of sample sites along the axis.</summary>
    public int SampleCount { get; } = sampleCount;

    /// <summary>The spline degree along the axis.</summary>
    public int Degree { get; } = degree;

    /// <summary>The caller-supplied sample parameters, if any.</summary>
    public ReadOnlySpan<double> Parameters { get; } = parameters;

    /// <summary>The constraints at the minimum parameter, in transverse sample order.</summary>
    public ReadOnlySpan<Vector3d?> StartConstraints { get; } = startConstraints;

    /// <summary>The constraints at the maximum parameter, in transverse sample order.</summary>
    public ReadOnlySpan<Vector3d?> EndConstraints { get; } = endConstraints;

    /// <summary>The caller-supplied expanded knot vector, if any.</summary>
    public ReadOnlySpan<double> Knots { get; } = knots;
}

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates a point grid with optional first partials at the boundary sample sites.</summary>
    /// <param name="points">The finite grid samples with V varying fastest.</param>
    /// <param name="u">The U sites, degree, and constraints at the minimum and maximum U boundaries.</param>
    /// <param name="v">The V sites, degree, and constraints at the minimum and maximum V boundaries.</param>
    /// <param name="constraintKind">Whether each vector supplies a direction or a full first derivative.</param>
    /// <returns>The clamped polynomial tensor-product spline interpolating the samples.</returns>
    /// <remarks>
    /// Directions are normalized and scaled by the sample polyline length divided by the parameter interval width.
    /// Fixed derivatives require explicit parameters for both axes. The interpolant allocates one extra control
    /// and knot along an axis for each of its constrained boundary sides.
    /// </remarks>
    /// <exception cref="ArgumentException">The grid, parameters, vector constraints, or knots are invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolation system is singular or its controls cannot be represented.</exception>
    public static BSplineSurface InterpolateGridWithTangents(ReadOnlySpan<Point3d> points,
        SurfaceInterpolationAxis u, SurfaceInterpolationAxis v,
        SplineEndpointConstraintKind constraintKind = SplineEndpointConstraintKind.TangentDirection)
    {
        ValidateSampleGrid(points, u.SampleCount, v.SampleCount, u.SampleCount, v.SampleCount, u.Degree, v.Degree);
        if (constraintKind is not (SplineEndpointConstraintKind.Derivative or SplineEndpointConstraintKind.TangentDirection))
            throw new ArgumentOutOfRangeException(nameof(constraintKind));
        if (constraintKind == SplineEndpointConstraintKind.Derivative && (u.Parameters.IsEmpty || v.Parameters.IsEmpty))
            throw new ArgumentException("Supply parameters for both axes with fixed derivatives.", nameof(constraintKind));

        var axisU = new TangentGridAxis(points, u, v.SampleCount, v.SampleCount, 1, constraintKind, nameof(u));
        var axisV = new TangentGridAxis(points, v, u.SampleCount, 1, v.SampleCount, constraintKind, nameof(v));
        if ((long)axisU.ControlCount * axisV.ControlCount > Array.MaxLength)
            throw new ArgumentException("The interpolating grid would exceed the supported array size.", nameof(points));

        var controls = axisV.HasConstraints
            ? FitTangentGrid(points, axisV, axisU, firstIsU: false, constrainFirst: true)
            : FitTangentGrid(points, axisU, axisV, firstIsU: true, constrainFirst: axisU.HasConstraints);
        if (axisU.HasConstraints && axisV.HasConstraints)
        {
            // The tensor-product data fit is common to the two directional fits.
            // Subtract it once to retain the boundary constraints from both directions.
            var fittedU = FitTangentGrid(points, axisU, axisV, firstIsU: true, constrainFirst: true);
            var dataFit = FitTangentGrid(points, axisU, axisV, firstIsU: true, constrainFirst: false);
            for (var i = 0; i < controls.Length; i++)
            {
                controls[i] = fittedU[i].Along(controls[i].OffsetFrom(dataFit[i]), 1);
                if (!controls[i].IsFinite)
                    throw new ArithmeticException("The corrected interpolation controls exceed the finite coordinate range.");
            }
        }
        return new BSplineSurface(u.Degree, v.Degree, controls, axisU.Knots, axisV.Knots);
    }

    private static Point3d[] FitTangentGrid(ReadOnlySpan<Point3d> points, TangentGridAxis first, TangentGridAxis second,
        bool firstIsU, bool constrainFirst)
    {
        var intermediate = new Point3d[first.ControlCount * second.SampleCount];
        var samples = new Point3d[first.SampleCount];
        var line = new Point3d[Math.Max(first.ControlCount, second.ControlCount)];
        var firstStride = firstIsU ? second.SampleCount : 1;
        var secondStride = firstIsU ? 1 : first.SampleCount;
        for (var j = 0; j < second.SampleCount; j++)
        {
            for (var i = 0; i < first.SampleCount; i++)
                samples[i] = points[i * firstStride + j * secondStride];
            first.Fit(samples, line.AsSpan(0, first.ControlCount), constrainFirst ? j : -1);
            for (var i = 0; i < first.ControlCount; i++)
                intermediate[i * second.SampleCount + j] = line[i];
        }

        var controls = new Point3d[first.ControlCount * second.ControlCount];
        for (var i = 0; i < first.ControlCount; i++)
        {
            second.Fit(intermediate.AsSpan(i * second.SampleCount, second.SampleCount), line.AsSpan(0, second.ControlCount));
            if (firstIsU)
                line.AsSpan(0, second.ControlCount).CopyTo(controls.AsSpan(i * second.ControlCount));
            else
                for (var j = 0; j < second.ControlCount; j++)
                    controls[j * first.ControlCount + i] = line[j];
        }
        return controls;
    }

    private sealed class TangentGridAxis
    {
        private readonly int _degree;
        private readonly Vector3d?[] _start;
        private readonly Vector3d?[] _end;
        private readonly bool _hasStart;
        private readonly bool _hasEnd;
        private readonly bool _directions;
        private readonly double[] _sites;
        private readonly GridAxisFit?[] _fits = new GridAxisFit?[4];

        internal TangentGridAxis(ReadOnlySpan<Point3d> points, SurfaceInterpolationAxis axis, int lineCount,
            int stride, int lineStride, SplineEndpointConstraintKind constraintKind, string name)
        {
            _degree = axis.Degree;
            _directions = constraintKind == SplineEndpointConstraintKind.TangentDirection;
            _sites = axis.Parameters.IsEmpty ? new double[axis.SampleCount] : axis.Parameters.ToArray();
            if (axis.Parameters.IsEmpty)
            {
                if (!axis.Knots.IsEmpty)
                    throw new ArgumentException("Supply sample parameters when specifying knots.", name);
                if (!FillGridParameters(points, _sites, lineCount, stride, lineStride, SplineInterpolationParameterization.ChordLength))
                    throw new ArithmeticException("Distance-based parameterization needs a noncollapsed sample line on each axis.");
                RequireDistinctGridSites(_sites);
            }
            else
            {
                if (_sites.Length != axis.SampleCount)
                    throw new ArgumentException("Supply one parameter per sample site.", name);
                ValidateGridParameters(_sites, name);
            }
            _start = CopyConstraints(axis.StartConstraints, lineCount, _directions, name);
            _end = CopyConstraints(axis.EndConstraints, lineCount, _directions, name);
            if (axis.StartConstraints.IsEmpty && axis.EndConstraints.IsEmpty)
            {
                var last = (SampleCount - 1) * stride;
                var closed = true;
                for (var line = 0; line < lineCount && closed; line++)
                {
                    var index = line * lineStride;
                    closed = points[index + last].OffsetFrom(points[index]).Length <= 1e-7;
                }
                if (closed)
                    for (var line = 0; line < lineCount; line++)
                    {
                        var index = line * lineStride;
                        _start[line] = _end[line] = points[index + stride].OffsetFrom(points[index + last - stride]);
                    }
            }
            _hasStart = Array.Exists(_start, constraint => constraint.HasValue);
            _hasEnd = Array.Exists(_end, constraint => constraint.HasValue);
            if (_degree == 1 && HasConstraints)
                throw new ArgumentException("A constrained axis needs a degree of at least two.", name);
            if ((long)ControlCount + _degree + 1 > Array.MaxLength)
                throw new ArgumentException("The knot vector would exceed the supported array size.", name);
            Knots = axis.Knots.IsEmpty
                ? BSplineCurve.AverageInterpolationKnots(_sites, _degree, _hasStart ? 1 : 0, _hasEnd ? 1 : 0)
                : axis.Knots.ToArray();
            if (Knots.Length != ControlCount + _degree + 1 || Knots[0] != _sites[0] || Knots[^1] != _sites[^1])
                throw new ArgumentException("The knot vector must span the sample domain and match the number of constraints.", name);
            SplineBasis.ValidateKnots(Knots, _degree, ControlCount, name);
        }

        internal int SampleCount => _sites.Length;
        internal int ControlCount => SampleCount + (_hasStart ? 1 : 0) + (_hasEnd ? 1 : 0);
        internal bool HasConstraints => _hasStart || _hasEnd;
        internal double[] Knots { get; }

        internal void Fit(ReadOnlySpan<Point3d> samples, Span<Point3d> controls, int line = -1)
        {
            var start = line < 0 ? null : _start[line];
            var end = line < 0 ? null : _end[line];
            if (_directions && (start.HasValue || end.HasValue))
            {
                var speed = BSplineCurve.GetSamplePolygonLength(samples) / (_sites[^1] - _sites[0]);
                start = ScaleDirection(start, speed);
                end = ScaleDirection(end, speed);
            }
            var fitIndex = (start.HasValue ? 1 : 0) + (end.HasValue ? 2 : 0);
            Span<double> insertions = stackalloc double[2];
            var removeStart = _hasStart && !start.HasValue;
            var removeEnd = _hasEnd && !end.HasValue;
            var missing = 0;
            if (removeStart)
                insertions[missing++] = Knots[_degree + 1];
            if (removeEnd)
                insertions[missing++] = Knots[ControlCount - 1];

            var fit = _fits[fitIndex] ??= CreateFit(start.HasValue, end.HasValue, removeStart, removeEnd);
            var fitted = controls[..(ControlCount - missing)];
            fit.Solve(samples, fitted, start, end);
            if (missing > 0)
            {
                var curve = new BSplineCurve(_degree, fitted, fit.Knots);
                curve.InsertKnots(insertions[..missing]).ControlPoints.CopyTo(controls);
            }
        }

        private GridAxisFit CreateFit(bool start, bool end, bool removeStart, bool removeEnd)
        {
            var count = SampleCount + (start ? 1 : 0) + (end ? 1 : 0);
            var knots = Knots;
            if (removeStart || removeEnd)
            {
                knots = new double[count + _degree + 1];
                var output = 0;
                for (var i = 0; i < Knots.Length; i++)
                    if (!(removeStart && i == _degree + 1) && !(removeEnd && i == ControlCount - 1))
                        knots[output++] = Knots[i];
            }
            return new GridAxisFit(_sites, count, _degree, leastSquares: false, knots, start, end);
        }

        private static Vector3d?[] CopyConstraints(ReadOnlySpan<Vector3d?> constraints, int lineCount, bool directions,
            string name)
        {
            if (constraints.IsEmpty)
                return new Vector3d?[lineCount];
            if (constraints.Length != lineCount)
                throw new ArgumentException("A boundary constraint list must match the transverse sample count.", name);
            foreach (var constraint in constraints)
                if (constraint is { } value && (!value.IsFinite || (directions && value == default)))
                    throw new ArgumentException("Constraint vectors must be finite and tangent directions must be nonzero.", name);
            return constraints.ToArray();
        }

        private static Vector3d? ScaleDirection(Vector3d? direction, double speed)
        {
            if (direction is null)
                return null;
            if (!direction.Value.TryNormalizeDirection(out var unit))
                throw new ArithmeticException("The closed boundary samples do not define a seam tangent.");
            return unit.Scale(speed);
        }
    }
}
