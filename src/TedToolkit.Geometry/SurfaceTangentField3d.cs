// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/tangent_field.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A tangent sampled from a spatial curve for use at an end of a surface field.</summary>
/// <param name="Curve">The spatial curve that meets the boundary.</param>
/// <param name="Parameter">The parameter of the meeting point.</param>
/// <param name="ReverseTangent">Whether to negate the sampled tangent.</param>
public readonly record struct SurfaceTangentSource(ICurve3d Curve, double Parameter, bool ReverseTangent = false);

/// <summary>Represents a measured gap between a spatial field boundary and an adjacent curve that exceeds the allowed tolerance.</summary>
public sealed class SurfaceTangentEndpointGapException : ArgumentException
{
    internal SurfaceTangentEndpointGapException(bool isStart, double gap, double tolerance)
        : base("The adjacent curve does not meet the spatial boundary within tolerance.", "source") =>
        (IsStart, Gap, Tolerance) = (isStart, gap, tolerance);

    /// <summary>Gets whether the gap is at the start of the spatial boundary. False identifies its end.</summary>
    public bool IsStart { get; }

    /// <summary>Gets the measured distance between the adjacent curve station and the boundary endpoint in model units.</summary>
    public double Gap { get; }

    /// <summary>Gets the maximum allowed endpoint gap in model units.</summary>
    public double Tolerance { get; }
}

/// <summary>Cosine-interpolates two vectors along a UV curve and projects the interior values onto surface tangent planes.</summary>
public sealed class SurfaceTangentField3d : ICurve3d
{
    private const double EffectiveZero = 1e-12;
    private const double DifferenceStep = 1e-8;

    /// <summary>Creates a field over the parameter interval of a surface trace.</summary>
    /// <param name="trace">The source UV spline and its supporting spline surface.</param>
    /// <param name="startTangent">The vector returned at the start of the interval.</param>
    /// <param name="endTangent">The vector returned at the end of the interval.</param>
    /// <param name="directionTypeCode">The archived direction code. All codes use the same interpolation.</param>
    /// <exception cref="ArgumentException">A tangent or the trace domain is invalid.</exception>
    public SurfaceTangentField3d(CurveOnSurface trace, Vector3d startTangent, Vector3d endTangent, ulong directionTypeCode = 1)
    {
        ArgumentNullException.ThrowIfNull(trace);
        var width = trace.DomainEnd - trace.DomainStart;
        if (!(width > 0 && double.IsFinite(width)) || !startTangent.IsFinite || !endTangent.IsFinite)
            throw new ArgumentException("The trace must have a finite positive interval and the end tangents must be finite.");
        Trace = trace;
        StartTangent = startTangent;
        EndTangent = endTangent;
        DirectionTypeCode = directionTypeCode;
    }

    /// <summary>Gets the UV curve, spline support and authored UV bounds.</summary>
    public CurveOnSurface Trace { get; }

    /// <summary>Gets the stored start vector.</summary>
    public Vector3d StartTangent { get; }

    /// <summary>Gets the stored end vector.</summary>
    public Vector3d EndTangent { get; }

    /// <summary>Gets the direction code retained for archive compatibility.</summary>
    public ulong DirectionTypeCode { get; }

    /// <inheritdoc/>
    public double DomainStart => Trace.DomainStart;

    /// <inheritdoc/>
    public double DomainEnd => Trace.DomainEnd;

    /// <summary>Creates a field using tangents from two curves that meet a spatial boundary at its ends.</summary>
    /// <param name="trace">The UV spline and surface used to evaluate the field.</param>
    /// <param name="boundary">The spatial curve whose endpoint positions must match.</param>
    /// <param name="start">The curve, parameter and tangent orientation at the start.</param>
    /// <param name="end">The curve, parameter and tangent orientation at the end.</param>
    /// <param name="distanceTolerance">The finite nonnegative tolerance for matching endpoint positions.</param>
    /// <returns>The field with the sampled start and end tangents.</returns>
    /// <exception cref="SurfaceTangentEndpointGapException">A finite endpoint gap exceeds the tolerance. The start is checked first.</exception>
    /// <exception cref="ArgumentNullException">The trace, boundary or an adjacent curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or an adjacent curve parameter is invalid.</exception>
    /// <exception cref="ArgumentException">A boundary endpoint parameter, endpoint gap or sampled tangent is nonfinite, or the trace interval is invalid.</exception>
    public static SurfaceTangentField3d CreateFromAdjacentCurves(CurveOnSurface trace, ICurve3d boundary,
        SurfaceTangentSource start, SurfaceTangentSource end, double distanceTolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (!(double.IsFinite(boundary.DomainStart) && double.IsFinite(boundary.DomainEnd)))
            throw new ArgumentException("The spatial boundary must have finite endpoints.", nameof(boundary));
        return new(trace, ReadEndTangent(start, boundary.Evaluate(boundary.DomainStart), distanceTolerance, isStart: true),
            ReadEndTangent(end, boundary.Evaluate(boundary.DomainEnd, SplineKnotSide.Left), distanceTolerance, isStart: false));
    }

    /// <summary>Evaluates the vector at a finite parameter, with constant continuation beyond the interval.</summary>
    /// <remarks>
    /// Endpoint values retain their stored directions, including any component normal to the surface.
    /// Interior values use the surface normal at the raw UV location on the left spans of both surface axes.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or its UV location is outside the spline surface.</exception>
    /// <exception cref="ArithmeticException">The tangent plane or its projected vector cannot be computed.</exception>
    public Vector3d Evaluate(double parameter)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (parameter < DomainStart + DifferenceStep + EffectiveZero)
            return StartTangent;
        if (parameter > DomainEnd - DifferenceStep - EffectiveZero)
            return EndTangent;

        var fraction = (parameter - DomainStart) / (DomainEnd - DomainStart);
        var weight = .5 * Math.Cos(Math.PI * fraction) + .5;
        var value = StartTangent.Scale(weight).Add(EndTangent.Scale(1 - weight));
        var uv = Trace.EvaluateUv(parameter);
        const SplineKnotSide left = SplineKnotSide.Left;
        if (!Trace.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, left, left))
            throw new ArithmeticException("The surface has no recoverable tangent plane at this parameter.");
        var projected = value.Subtract(normal.Scale(value.Dot(normal)));
        if (!projected.IsFinite)
            throw new ArithmeticException("The projected field exceeds the finite coordinate range.");
        return projected;
    }

    /// <summary>Evaluates the vector and its native forward difference with a parameter step of 1e-8.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or a UV location is outside the spline surface.</exception>
    /// <exception cref="ArithmeticException">A sampled vector or the difference exceeds the finite coordinate range.</exception>
    public (Vector3d Value, Vector3d Derivative) EvaluateWithDerivative(double parameter)
    {
        var value = Evaluate(parameter);
        var derivative = Evaluate(parameter + DifferenceStep).Subtract(value).Divide(DifferenceStep);
        if (!derivative.IsFinite)
            throw new ArithmeticException("The field derivative exceeds the finite coordinate range.");
        return (value, derivative);
    }

    /// <summary>Compares the field's tangents, direction code, UV bounds and spline definitions within the native scale.</summary>
    public bool ApproximatelyEquals(SurfaceTangentField3d? other)
    {
        if (ReferenceEquals(this, other))
            return true;
        if (other is null || DirectionTypeCode != other.DirectionTypeCode ||
            !TangentMatches(StartTangent, other.StartTangent) || !TangentMatches(EndTangent, other.EndTangent) ||
            !Trace.SurfaceDomain.Min.IsWithinDistanceOf(other.Trace.SurfaceDomain.Min, EffectiveZero) ||
            !Trace.SurfaceDomain.Max.IsWithinDistanceOf(other.Trace.SurfaceDomain.Max, EffectiveZero))
            return false;

        var uv = Trace.ParameterCurve;
        var otherUv = other.Trace.ParameterCurve;
        var surface = Trace.Surface;
        var otherSurface = other.Trace.Surface;
        return uv.Degree == otherUv.Degree && ValuesMatch(uv.Knots, otherUv.Knots) &&
            ValuesMatch(uv.Weights, otherUv.Weights) && PointsMatch(uv.ControlPoints, otherUv.ControlPoints) &&
            surface.DegreeU == otherSurface.DegreeU && surface.DegreeV == otherSurface.DegreeV &&
            ValuesMatch(surface.KnotsU, otherSurface.KnotsU) && ValuesMatch(surface.KnotsV, otherSurface.KnotsV) &&
            ValuesMatch(surface.Weights, otherSurface.Weights) && PointsMatch(surface.ControlPoints, otherSurface.ControlPoints);
    }

    Point3d ICurve3d.Evaluate(double parameter, SplineKnotSide side) => Evaluate(parameter).AsPoint();

    // The curve interface asks for a second derivative, which the native field does not define.
    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) =>
        throw new NotSupportedException("A tangent field supplies only a value and first derivative. Use EvaluateWithDerivative.");

    private static Vector3d ReadEndTangent(SurfaceTangentSource source, Point3d endpoint, double tolerance, bool isStart)
    {
        ArgumentNullException.ThrowIfNull(source.Curve);
        if (!(double.IsFinite(source.Parameter) && source.Parameter >= source.Curve.DomainStart &&
            source.Parameter <= source.Curve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(source), "The tangent parameter is outside the adjacent curve.");
        var jet = source.Curve.EvaluateJet(source.Parameter, SplineKnotSide.Left);
        var gap = jet.Position.OffsetFrom(endpoint).Length;
        if (!double.IsFinite(gap))
            throw new ArgumentException("The adjacent curve does not meet the spatial boundary within tolerance.", nameof(source));
        if (gap > tolerance)
            throw new SurfaceTangentEndpointGapException(isStart, gap, tolerance);
        return source.ReverseTangent ? jet.FirstDerivative.Scale(-1) : jet.FirstDerivative;
    }

    private static bool TangentMatches(Vector3d a, Vector3d b)
    {
        var difference = a.Subtract(b);
        return Math.Abs(difference.X) + Math.Abs(difference.Y) + Math.Abs(difference.Z) < EffectiveZero * (1 + a.MaximumMagnitude);
    }

    private static bool ValuesMatch(ReadOnlySpan<double> a, ReadOnlySpan<double> b)
    {
        if (a.Length != b.Length)
            return false;
        for (var i = 0; i < a.Length; i++)
            if (Math.Abs(a[i] - b[i]) > EffectiveZero)
                return false;
        return true;
    }

    private static bool PointsMatch(ReadOnlySpan<Point3d> a, ReadOnlySpan<Point3d> b)
    {
        if (a.Length != b.Length)
            return false;
        for (var i = 0; i < a.Length; i++)
            if (a[i].OffsetFrom(b[i]).Length > EffectiveZero)
                return false;
        return true;
    }
}
