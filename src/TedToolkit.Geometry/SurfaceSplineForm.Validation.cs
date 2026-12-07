// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface-of-revolution and cone checks in surface/surface/assert_valid.rs.

namespace TedToolkit.Geometry;

/// <summary>The sampled differences between an analytic revolution and its spline representation.</summary>
[Flags]
public enum AnalyticParameterizationIssues
{
    /// <summary>The requested checks passed.</summary>
    None = 0,
    /// <summary>The candidate spline has a different active support rectangle.</summary>
    SupportDomain = 1,
    /// <summary>The profile axis has a different knot vector.</summary>
    GeneratorKnots = 2,
    /// <summary>The angular axis has a different knot vector.</summary>
    SweepKnots = 4,
    /// <summary>A point on the generator at the start angle differs between the two forms.</summary>
    GeneratorPoint = 8,
    /// <summary>An interior point differs between the two forms.</summary>
    SweepPoint = 16,
    /// <summary>A cylinder or cone spline does not sweep positively around its axis.</summary>
    SweepDirection = 32,
    /// <summary>A cylinder or cone generator has incompatible speed in the height parameter.</summary>
    GeneratorScale = 64,
}

/// <summary>The findings and largest available sample difference from an analytic spline check.</summary>
/// <param name="Issues">The failed conditions.</param>
/// <param name="MaximumGap">The largest sampled model-space gap, or null when no points were compared.</param>
/// <param name="AtAnalyticParameters">The analytic parameters where the largest gap was measured.</param>
public readonly record struct AnalyticParameterizationCheck(AnalyticParameterizationIssues Issues, double? MaximumGap = null,
    Point2d? AtAnalyticParameters = null);

public sealed partial class SurfaceSplineForm
{
    /// <summary>Compares a spline with this form's analytic chart, knot layout, and sampled positions.</summary>
    /// <param name="spline">The candidate spline in the same mapped chart, or null to validate this form's spline.</param>
    /// <param name="cancellationToken">Cancels knot and sample comparisons.</param>
    /// <returns>The findings and maximum measured position difference.</returns>
    /// <remarks>Coordinates in the analytic chart use radians for angles. The point comparison probes the
    /// generator at the first sweep angle and a point inside the rectangle. Cones and cylinders also check
    /// the sweep direction and the generator speed in the original height parameter.</remarks>
    /// <exception cref="ArithmeticException">A measurement exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public AnalyticParameterizationCheck CheckParameterization(BSplineSurface? spline = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        spline ??= Spline;
        var profileFirst = Label is RevolutionFaceLabel { Revolution.ProfileParameterFirst: true };
        var issues = AnalyticParameterizationIssues.None;
        if (!SplineKnots.HasSameLayout(spline.KnotsU, Spline.KnotsU, cancellationToken))
            issues |= profileFirst ? AnalyticParameterizationIssues.GeneratorKnots : AnalyticParameterizationIssues.SweepKnots;
        if (!SplineKnots.HasSameLayout(spline.KnotsV, Spline.KnotsV, cancellationToken))
            issues |= profileFirst ? AnalyticParameterizationIssues.SweepKnots : AnalyticParameterizationIssues.GeneratorKnots;
        var actual = spline.ActiveSurfaceBounds;
        var expected = Spline.ActiveSurfaceBounds;
        if (!SameParameter(actual.Min.X, expected.Min.X) || !SameParameter(actual.Min.Y, expected.Min.Y) ||
            !SameParameter(actual.Max.X, expected.Max.X) || !SameParameter(actual.Max.Y, expected.Max.Y))
            return new(issues | AnalyticParameterizationIssues.SupportDomain);

        var domain = AnalyticChart.Domain;
        var sweep = profileFirst ? domain.V : domain.U;
        var profile = profileFirst ? domain.U : domain.V;
        var maximum = -1d;
        var witness = default(Point2d);
        for (var i = 0; i < 4; i++)
            Compare(sweep.Min, profile.Evaluate(i / 3d), 1e-10, AnalyticParameterizationIssues.GeneratorPoint);
        Compare(sweep.Min, profile.Evaluate(.4567), 1e-12, AnalyticParameterizationIssues.GeneratorPoint);
        Compare(sweep.Evaluate(.4567), profile.Evaluate(.7654), 1e-11, AnalyticParameterizationIssues.SweepPoint);

        if (Label is CylinderFaceLabel cylinder)
            CheckConicDifferentials(cylinder.Frame, 0);
        else if (Label is ConeFaceLabel cone)
            CheckConicDifferentials(cone.Frame, cone.HalfAngleRadians);
        return new(issues, maximum, witness);

        void Compare(double angle, double parameter, double relativeTolerance, AnalyticParameterizationIssues issue)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uv = profileFirst ? new Point2d(parameter, angle) : new(angle, parameter);
            var point = EvaluateAnalytic(uv);
            var mapped = MapIntoCandidate(uv);
            var gap = spline.Evaluate(mapped.X, mapped.Y).OffsetFrom(point).Length;
            if (!double.IsFinite(gap))
                throw new ArithmeticException("The sample gap exceeds the finite range.");
            if (gap > maximum)
                (maximum, witness) = (gap, uv);
            if (gap > relativeTolerance * (1 + point.MaximumMagnitude))
                issues |= issue;
        }

        Point2d MapIntoCandidate(Point2d uv)
        {
            var mapped = ToSplineParameters(uv);
            return new(Math.Clamp(mapped.X, actual.Min.X, actual.Max.X), Math.Clamp(mapped.Y, actual.Min.Y, actual.Max.Y));
        }

        void CheckConicDifferentials(Frame3d frame, double halfAngle)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var mapped = MapIntoCandidate(new(sweep.Evaluate(.45678), profile.Evaluate(.45678)));
            var (point, tangent, generator) = spline.EvaluateWithDerivatives(mapped.X, mapped.Y);
            var axis = frame.ZAxis;
            var fromOrigin = point.OffsetFrom(frame.Origin);
            var radial = fromOrigin.Subtract(axis.Scale(fromOrigin.Dot(axis)));
            if (!radial.TryNormalizeDirection(out var radialDirection) ||
                !tangent.TryNormalizeDirection(out var tangentDirection) || radialDirection.Cross(tangentDirection).Dot(axis) <= 0)
                issues |= AnalyticParameterizationIssues.SweepDirection;

            const double machineEpsilon = 2.220446049250313e-16;
            var (sine, cosine) = Math.SinCos(halfAngle);
            var expectedScale = 1 / cosine;
            var measuredScale = generator.Length;
            var tolerance = (1 + measuredScale) * 1e-12 +
                4 * machineEpsilon * Math.Abs(halfAngle) * (Math.Abs(sine) / (cosine * cosine));
            if (!(tolerance < expectedScale && Math.Abs(measuredScale - expectedScale) <= tolerance))
                issues |= AnalyticParameterizationIssues.GeneratorScale;
        }
    }

    private static bool SameParameter(double a, double b) =>
        Math.Abs(a - b) <= 1e-12 * (1 + Math.Max(Math.Abs(a), Math.Abs(b)));

    private Point3d EvaluateAnalytic(Point2d uv) => Label switch
    {
        CylinderFaceLabel cylinder => RadialSurfaceEvaluation.Linear(cylinder.Frame, uv.X, uv.Y, cylinder.Radius, 0).Point,
        ConeFaceLabel cone => RadialSurfaceEvaluation.Linear(cone.Frame, uv.X, uv.Y, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)).Point,
        SphereFaceLabel sphere => RadialSurfaceEvaluation.Circular(sphere.Frame, uv.X, uv.Y, 0, sphere.Radius, 0).Point,
        TorusFaceLabel torus => RadialSurfaceEvaluation.Circular(torus.Frame, uv.X, uv.Y, torus.MajorRadius, torus.MinorRadius,
            torus.TubeStartRadians).Point,
        RevolutionFaceLabel revolution => EvaluatePlaced(revolution.Revolution, uv),
        _ => throw new NotSupportedException("The face has no analytic evaluator."),
    };

    private static Point3d EvaluatePlaced(PlacedRevolutionSurface3d revolution, Point2d uv)
    {
        // Line generators can be extended when creating the form, including past a
        // bounded segment's nominal [0, 1] interval.
        if (revolution.Profile is not LineSegment3d segment)
            return revolution.Evaluate(uv.X, uv.Y);
        var u = revolution.ProfileParameterFirst ? uv.X : uv.Y;
        if (revolution.ProfileDomain.Contains(u))
            return revolution.Evaluate(uv.X, uv.Y);
        var generator = new Line3d(segment.Start, segment.End.OffsetFrom(segment.Start));
        return new PlacedRevolutionSurface3d(generator, revolution.AxisOrigin, revolution.AxisDirection,
            revolution.Placement, revolution.ProfileParameterFirst).Evaluate(uv.X, uv.Y);
    }
}
