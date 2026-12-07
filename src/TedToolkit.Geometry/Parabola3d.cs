// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmParabola in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A placed parabola on a finite STEP parameter interval.</summary>
public readonly record struct Parabola3d : ICurve3d
{
    private const double ParameterLimit = 1111.111;

    /// <summary>Creates a parabola opening along the frame's positive X axis, with its vertex at the frame origin.</summary>
    /// <param name="frame">The placement of the conic in world space.</param>
    /// <param name="focalDistance">The positive distance from the vertex to the focus.</param>
    /// <param name="domain">The requested STEP interval, clipped to [-1111.111, 1111.111]. Null uses that whole interval.</param>
    /// <exception cref="ArgumentOutOfRangeException">The focal distance is invalid or the clipped interval has no positive width.</exception>
    /// <exception cref="ArgumentException">The frame has a nonfinite origin.</exception>
    public Parabola3d(Frame3d frame, double focalDistance, ParameterInterval? domain = null)
    {
        OpenConic.ValidatePositive(focalDistance, nameof(focalDistance));
        if (!frame.Origin.IsFinite)
            throw new ArgumentException("The frame origin must be finite.", nameof(frame));
        var range = domain ?? new ParameterInterval(-ParameterLimit, ParameterLimit);
        Domain = OpenConic.ValidateDomain(ParameterInterval.FromEndpoints(
            Math.Max(-ParameterLimit, range.Min), Math.Min(ParameterLimit, range.Max)));
        Frame = frame;
        FocalDistance = focalDistance;
    }

    /// <summary>Gets the vertex placement and the opening and transverse directions.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the distance along X from the vertex to the focus.</summary>
    public double FocalDistance { get; }

    /// <summary>Gets the finite STEP parameter interval.</summary>
    public ParameterInterval Domain { get; }

    /// <summary>Gets the inclusive start parameter.</summary>
    public double DomainStart => Domain.Min;

    /// <summary>Gets the inclusive end parameter.</summary>
    public double DomainEnd => Domain.Max;

    /// <summary>Selects a STEP interval on the same parabola.</summary>
    public Parabola3d WithDomain(ParameterInterval domain) => new(Frame, FocalDistance, domain);

    /// <summary>Reverses traversal by negating the STEP parameter and reversing the frame's Y axis.</summary>
    public Parabola3d Reverse() => new(OpenConic.ReverseFrame(Frame), FocalDistance,
        new ParameterInterval(-DomainEnd, -DomainStart));

    /// <summary>Uniformly scales about the world origin and then applies a rigid placement.</summary>
    /// <param name="placement">The rigid movement from the scaled coordinates to the result.</param>
    /// <param name="scale">The finite nonzero scale factor. A negative value reflects through the world origin.</param>
    public Parabola3d Transform(Frame3d placement, double scale = 1) =>
        new(OpenConic.TransformFrame(Frame, placement, scale), FocalDistance * Math.Abs(scale), Domain);

    /// <summary>Evaluates the point at a finite STEP parameter, clamped to the curve interval.</summary>
    /// <remarks>The local coordinates are (focalDistance × t², 2 × focalDistance × t).</remarks>
    /// <exception cref="InvalidOperationException">The curve is the default value.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The coordinates exceed double precision.</exception>
    public Point3d Evaluate(double parameter) => EvaluateAt(OpenConic.ClampParameter(Domain, parameter));

    /// <summary>Evaluates the point and the first three STEP derivatives at the clamped parameter.</summary>
    /// <exception cref="InvalidOperationException">The curve is the default value.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or derivatives exceed double precision.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter)
    {
        var t = OpenConic.ClampParameter(Domain, parameter);
        var x = Frame.XAxis.Scale(2 * FocalDistance);
        var first = x.Scale(t).Add(Frame.YAxis.Scale(2 * FocalDistance));
        return OpenConic.CheckedJet(EvaluateAt(t), first, x, default);
    }

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => EvaluateJet(parameter);

    /// <summary>Recovers the unbounded STEP parameter candidate from the point's local Y coordinate.</summary>
    /// <remarks>Use <see cref="TryGetParameter"/> to verify that the point belongs to the trimmed curve.</remarks>
    /// <exception cref="ArgumentException">The point has nonfinite coordinates.</exception>
    /// <exception cref="ArithmeticException">The candidate is nonfinite, including for the default curve.</exception>
    public double GetParameterCandidate(Point3d point) =>
        OpenConic.CheckedCandidate(OpenConic.LocalY(Frame, point) * .5 / FocalDistance);

    /// <summary>Recovers a parameter on the trimmed curve and verifies the point within the scaled coordinate tolerance.</summary>
    /// <param name="point">The world point to check.</param>
    /// <param name="parameter">The STEP parameter on success, otherwise zero.</param>
    public bool TryGetParameter(Point3d point, out double parameter)
    {
        parameter = 0;
        if (!point.IsFinite || !(FocalDistance > 0))
            return false;
        try
        {
            var candidate = OpenConic.ClampParameter(Domain, GetParameterCandidate(point));
            return OpenConic.ConfirmParameter(point, EvaluateAt(candidate), candidate, out parameter);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Returns an exact clamped polynomial quadratic B-spline with the same STEP parameters.</summary>
    /// <exception cref="InvalidOperationException">The curve is the default value.</exception>
    /// <exception cref="ArithmeticException">The control coordinates exceed double precision.</exception>
    public BSplineCurve ToBSplineCurve() => ToBSplineCurve(Domain);

    internal BSplineCurve ToBSplineCurve(ParameterInterval interval)
    {
        if (!(Domain.Length > 0))
            throw new InvalidOperationException("The curve has no parameter domain.");
        // STEP edge bounds come from the vertices and can extend beyond the standalone evaluator's limits.
        var start = EvaluateAt(interval.Min);
        var end = EvaluateAt(interval.Max);
        // The endpoint tangent lines meet at (f * min * max, f * (min + max)).
        var middle = Frame.EvaluatePlane(new(FocalDistance * interval.Min * interval.Max,
            FocalDistance * (interval.Min + interval.Max)));
        return OpenConic.CreateQuadratic(interval, start, middle, end);
    }

    private Point3d EvaluateAt(double t) =>
        OpenConic.CheckedPoint(Frame.EvaluatePlane(new(FocalDistance * t * t, FocalDistance * t * 2)));
}
