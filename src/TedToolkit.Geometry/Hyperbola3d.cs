// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmHyperbola in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A placed hyperbola branch on a finite STEP parameter interval in hyperbolic radians.</summary>
public readonly record struct Hyperbola3d : ICurve3d
{
    /// <summary>Creates the branch on the positive X side of its placement.</summary>
    /// <param name="frame">The placement of the hyperbola center and its axes in world space.</param>
    /// <param name="semiAxis">The positive transverse semiaxis length along X.</param>
    /// <param name="semiImaginaryAxis">The positive conjugate semiaxis length along Y.</param>
    /// <param name="domain">The finite STEP interval. Null uses [-1, 1].</param>
    /// <exception cref="ArgumentOutOfRangeException">A semiaxis or the interval is invalid.</exception>
    /// <exception cref="ArgumentException">The frame has a nonfinite origin.</exception>
    public Hyperbola3d(Frame3d frame, double semiAxis, double semiImaginaryAxis, ParameterInterval? domain = null)
    {
        OpenConic.ValidatePositive(semiAxis, nameof(semiAxis));
        OpenConic.ValidatePositive(semiImaginaryAxis, nameof(semiImaginaryAxis));
        if (!frame.Origin.IsFinite)
            throw new ArgumentException("The frame origin must be finite.", nameof(frame));
        Domain = OpenConic.ValidateDomain(domain ?? new ParameterInterval(-1, 1));
        Frame = frame;
        SemiAxis = semiAxis;
        SemiImaginaryAxis = semiImaginaryAxis;
    }

    /// <summary>Gets the center and the placement of the conic axes.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the transverse semiaxis length along X.</summary>
    public double SemiAxis { get; }

    /// <summary>Gets the conjugate semiaxis length along Y.</summary>
    public double SemiImaginaryAxis { get; }

    /// <summary>Gets the finite STEP interval in hyperbolic radians.</summary>
    public ParameterInterval Domain { get; }

    /// <summary>Gets the inclusive start parameter.</summary>
    public double DomainStart => Domain.Min;

    /// <summary>Gets the inclusive end parameter.</summary>
    public double DomainEnd => Domain.Max;

    /// <summary>Selects a STEP interval on the same branch.</summary>
    public Hyperbola3d WithDomain(ParameterInterval domain) => new(Frame, SemiAxis, SemiImaginaryAxis, domain);

    /// <summary>Reverses traversal by negating the STEP parameter and reversing the frame's Y axis.</summary>
    public Hyperbola3d Reverse() => new(OpenConic.ReverseFrame(Frame), SemiAxis, SemiImaginaryAxis,
        new ParameterInterval(-DomainEnd, -DomainStart));

    /// <summary>Uniformly scales about the world origin and then applies a rigid placement.</summary>
    /// <param name="placement">The rigid movement from the scaled coordinates to the result.</param>
    /// <param name="scale">The finite nonzero scale factor. A negative value reflects through the world origin.</param>
    public Hyperbola3d Transform(Frame3d placement, double scale = 1) =>
        new(OpenConic.TransformFrame(Frame, placement, scale), SemiAxis * Math.Abs(scale), SemiImaginaryAxis * Math.Abs(scale), Domain);

    /// <summary>Evaluates the point at a finite STEP parameter, clamped to the curve interval.</summary>
    /// <remarks>The local coordinates are (semiAxis × cosh(t), semiImaginaryAxis × sinh(t)).</remarks>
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
        var sin = Math.Sinh(t);
        var cos = Math.Cosh(t);
        var x = SemiAxis * cos;
        var y = SemiImaginaryAxis * sin;
        var first = Frame.XAxis.Scale(SemiAxis * sin).Add(Frame.YAxis.Scale(SemiImaginaryAxis * cos));
        var second = Frame.XAxis.Scale(x).Add(Frame.YAxis.Scale(y));
        return OpenConic.CheckedJet(Frame.EvaluatePlane(new(x, y)), first, second, first);
    }

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => EvaluateJet(parameter);

    /// <summary>Recovers the unbounded STEP parameter candidate from the point's local Y coordinate.</summary>
    /// <remarks>Use <see cref="TryGetParameter"/> to verify that the point belongs to the trimmed curve.</remarks>
    /// <exception cref="ArgumentException">The point has nonfinite coordinates.</exception>
    /// <exception cref="ArithmeticException">The candidate is nonfinite, including for the default curve.</exception>
    public double GetParameterCandidate(Point3d point) =>
        OpenConic.CheckedCandidate(Math.Asinh(OpenConic.LocalY(Frame, point) / SemiImaginaryAxis));

    /// <summary>Recovers a parameter on the trimmed curve and verifies the point within the scaled coordinate tolerance.</summary>
    /// <param name="point">The world point to check.</param>
    /// <param name="parameter">The STEP parameter on success, otherwise zero.</param>
    public bool TryGetParameter(Point3d point, out double parameter)
    {
        parameter = 0;
        if (!point.IsFinite || !(SemiImaginaryAxis > 0))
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

    /// <summary>Returns an exact clamped rational quadratic B-spline covering the same oriented hyperbola branch.</summary>
    /// <remarks>The domain endpoints match the STEP interval. Interior spline parameters use a rational parameterization.</remarks>
    /// <exception cref="InvalidOperationException">The curve is the default value.</exception>
    /// <exception cref="ArithmeticException">The control coordinates or middle weight exceed double precision.</exception>
    public BSplineCurve ToBSplineCurve()
    {
        var start = Evaluate(DomainStart);
        var end = Evaluate(DomainEnd);
        var halfWidth = Domain.Length * .5;
        var center = DomainStart + halfWidth;
        var weight = Math.Cosh(halfWidth);
        if (!double.IsFinite(weight))
            throw new ArithmeticException("The hyperbola middle weight exceeds the finite double-precision range.");

        // The endpoint tangents meet at the analytic midpoint divided by cosh(halfWidth) in local coordinates.
        var middle = Frame.EvaluatePlane(new(SemiAxis * (Math.Cosh(center) / weight),
            SemiImaginaryAxis * (Math.Sinh(center) / weight)));
        return OpenConic.CreateQuadratic(Domain, start, middle, end, [1, weight, 1]);
    }

    private Point3d EvaluateAt(double t) =>
        OpenConic.CheckedPoint(Frame.EvaluatePlane(new(SemiAxis * Math.Cosh(t), SemiImaginaryAxis * Math.Sinh(t))));
}
