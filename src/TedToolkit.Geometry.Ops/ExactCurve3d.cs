// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/eval_curve.rs and the interval and jet queries in solidcore/src/eval/curve.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A position, unit tangent, and curvature vector in the direction of the curve parameter.</summary>
public readonly record struct CurveDifferentialGeometry(Point3d Point, Vector3d UnitTangent, Vector3d CurvatureVector);

/// <summary>Evaluates an immutable portable curve directly in its record parameters.</summary>
public sealed class ExactCurve3d
{
    private const int MaximumSplineDegree = 16;
    private readonly ICurve3d _curve;

    /// <summary>Reads a line, conic, polyline, spline, or guided surface intersection from a spatial record.</summary>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record is invalid or contains an unsupported curve kind, degree, or intersection leader.</exception>
    public ExactCurve3d(CurveRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        var primitive = record is SegmentRecord or CircleRecord or EllipseRecord || IsSplineOrPolyline(record);
        if (!primitive && !(record is SurfaceIntersectionCurveRecord trace && IsSplineOrPolyline(trace.Leader)))
            throw new ArgumentException("A supported spatial curve and, for an intersection, a spline or polyline leader is required.", nameof(record));
        _curve = CurveConverter.ToKernel(record);
    }

    /// <summary>Whether this is a line record or a degree-one spline with exactly two control points.</summary>
    public bool IsLinear => _curve switch
    {
        LineSegment3d => true,
        BSplineCurve spline => spline.Degree == 1 && spline.ControlPoints.Length == 2,
        HomogeneousBSplineCurve spline => spline.Degree == 1 && spline.ControlPoints.Length == 2,
        _ => false,
    };

    /// <summary>Evaluates a point and the first derivative in the original curve parameter.</summary>
    /// <param name="parameter">A finite record parameter. A corner uses the outgoing span except at the final endpoint.</param>
    /// <param name="sample">The finite position and derivative on success.</param>
    /// <returns>False when the query has no finite first derivative or the geometry cannot be resolved.</returns>
    /// <remarks>Primitive splines continue their end spans. A polyline outside its domain returns its nearest endpoint and the adjacent segment's derivative.</remarks>
    public bool TryEvaluateAtParameter(double parameter, out (Point3d Point, Vector3d Derivative) sample)
    {
        sample = default;
        if (!double.IsFinite(parameter))
            return false;
        try
        {
            if (_curve is SurfaceIntersectionCurve3d intersection)
                return intersection.TryEvaluateRecordDerivative(parameter, out sample);
            var jet = CurveParameterEvaluation.ReadFirst(_curve, parameter);
            if (!jet.Position.IsFinite || !jet.FirstDerivative.IsFinite)
                return false;
            sample = (jet.Position, jet.FirstDerivative);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Evaluates the point and derivative with respect to the fraction along an oriented parameter interval.</summary>
    /// <param name="startParameter">The finite parameter at fraction zero.</param>
    /// <param name="endParameter">The distinct finite parameter at fraction one. It may precede the start.</param>
    /// <param name="fraction">A value in [0,1].</param>
    /// <param name="sample">The position and derivative with respect to the fraction on success.</param>
    /// <returns>False when the interval, fraction, or evaluated geometry cannot produce a finite result.</returns>
    public bool TryEvaluateAtFraction(double startParameter, double endParameter, double fraction,
        out (Point3d Point, Vector3d Derivative) sample)
    {
        sample = default;
        var span = endParameter - startParameter;
        if (!(fraction >= 0 && fraction <= 1 && span != 0 && double.IsFinite(span)) ||
            !TryEvaluateAtParameter(startParameter * (1 - fraction) + endParameter * fraction, out var value))
            return false;
        var derivative = value.Derivative.Scale(span);
        if (!derivative.IsFinite)
            return false;
        sample = (value.Point, derivative);
        return true;
    }

    /// <summary>Evaluates the intrinsic tangent and curvature at a regular point in record parameters.</summary>
    /// <returns>False at a stationary point, an unresolved intersection, or when a value is nonfinite.</returns>
    /// <remarks>Standalone splines use their active domain, including the rounding zone at each endpoint.</remarks>
    public bool TryGetDifferentialGeometry(double parameter, out CurveDifferentialGeometry geometry)
    {
        geometry = default;
        if (!double.IsFinite(parameter))
            return false;
        try
        {
            if (_curve is SurfaceIntersectionCurve3d intersection)
            {
                if (!intersection.TryEvaluateRecordGeometry(parameter, out var value))
                    return false;
                geometry = new(value.Point, value.UnitTangent, value.CurvatureVector);
                return true;
            }
            if (!CurveParameterEvaluation.TryReadSecond(_curve, parameter, out var jet) ||
                !(jet.FirstDerivative.LengthSquared > 0) || !jet.TryGetFrenetFrame(out var frame))
                return false;
            geometry = new(frame.Position, frame.Tangent, frame.CurvatureVector);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool IsSplineOrPolyline(CurveRecord record) => record is PolylineRecord or
        SplineCurveRecord { Degree: >= 1 and <= MaximumSplineDegree } or
        HomogeneousSplineCurveRecord { Degree: >= 1 and <= MaximumSplineDegree };
}
