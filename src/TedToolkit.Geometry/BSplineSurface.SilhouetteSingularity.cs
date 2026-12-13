// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FindSilSingEfo::evaluate_into and surface/surface/p2.rs::evaluate_geometric.

namespace TedToolkit.Geometry;

/// <summary>The equation evaluated along a silhouette singularity search line.</summary>
public enum SilhouetteSingularityEquation
{
    /// <summary>The Gaussian curvature of the surface.</summary>
    GaussianCurvature,
    /// <summary>The signed view component along whichever principal direction has the smaller absolute component.</summary>
    PrincipalDirection,
}

/// <summary>The result of evaluating the singularity equation along a UV line.</summary>
public readonly record struct SilhouetteSingularitySample(double Value, double Derivative, bool FoundAnswer);

/// <summary>Identifies the failed station of a singularity equation evaluation by its cause.</summary>
public enum SilhouetteSingularityFailure
{
    /// <summary>A sampled UV is outside the active spline domain.</summary>
    OutsideActiveDomain,
    /// <summary>The station has no regular principal frame at the working precision.</summary>
    SingularSurface,
    /// <summary>The squared length of the view vector is less than 1e-12.</summary>
    PointAtEye,
    /// <summary>The equation or its derivative exceeded the finite range.</summary>
    NonFiniteEvaluation,
}

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates a silhouette singularity equation and its forward difference along a UV line on regular spline spans.</summary>
    /// <param name="start">The UV station at parameter zero.</param>
    /// <param name="end">The UV station at parameter one.</param>
    /// <param name="parameter">The parameter of the first station. The second station uses parameter + 1e-8.</param>
    /// <param name="equation">The scalar equation to evaluate.</param>
    /// <param name="projection">The parallel direction or perspective eye, used for the principal-direction equation.</param>
    /// <param name="sample">The signed value, forward derivative and strict root test. A failure at the second station retains the first value.</param>
    /// <param name="failure">The refusal, or null on success.</param>
    /// <remarks>Both stations use the left derivative at interior knots. View vectors retain their magnitude.</remarks>
    public bool TryEvaluateSilhouetteSingularity(Point2d start, Point2d end, double parameter,
        SilhouetteSingularityEquation equation, PlaneProjection3d projection, out SilhouetteSingularitySample sample,
        out SilhouetteSingularityFailure? failure)
    {
        const double step = 1e-8;
        if (equation is not (SilhouetteSingularityEquation.GaussianCurvature or SilhouetteSingularityEquation.PrincipalDirection))
            throw new ArgumentOutOfRangeException(nameof(equation));
        if (equation == SilhouetteSingularityEquation.PrincipalDirection &&
            projection.Kind is not (PlaneProjection3d.ProjectionKind.Parallel or PlaneProjection3d.ProjectionKind.Oblique
                or PlaneProjection3d.ProjectionKind.Perspective))
            throw new ArgumentException("Provide a parallel direction or perspective eye.", nameof(projection));
        sample = default;
        var along = end.OffsetFrom(start);
        failure = Read(start.Along(along, parameter), out var first);
        if (failure.HasValue)
            return false;
        sample = new(first, 0, false);
        failure = Read(start.Along(along, parameter + step), out var next);
        if (failure.HasValue)
            return false;
        var derivative = (next - first) / step;
        if (!double.IsFinite(derivative))
        {
            failure = SilhouetteSingularityFailure.NonFiniteEvaluation;
            return false;
        }
        sample = new(first, derivative, Math.Abs(first) < 1e-24);
        return true;

        SilhouetteSingularityFailure? Read(Point2d uv, out double value)
        {
            value = 0;
            if (!uv.IsFinite || !ActiveSurfaceBounds.Contains(uv))
                return SilhouetteSingularityFailure.OutsideActiveDomain;
            SurfaceDerivatives3d jet;
            try
            {
                jet = EvaluateJet(uv.X, uv.Y, SplineKnotSide.Left, SplineKnotSide.Left);
            }
            catch (ArithmeticException)
            {
                return SilhouetteSingularityFailure.NonFiniteEvaluation;
            }
            if (!TryGetSilhouettePrincipalFrame(jet, out var gaussian, out var firstDirection, out var secondDirection))
                return SilhouetteSingularityFailure.SingularSurface;
            if (equation == SilhouetteSingularityEquation.GaussianCurvature)
            {
                value = gaussian;
                return null;
            }
            var view = projection.Kind switch
            {
                PlaneProjection3d.ProjectionKind.Perspective => jet.Position.OffsetFrom(projection.Auxiliary.AsPoint()),
                PlaneProjection3d.ProjectionKind.Oblique => projection.Auxiliary,
                _ => projection.Axis,
            };
            if (view.LengthSquared < 1e-12)
                return SilhouetteSingularityFailure.PointAtEye;
            var a = view.Dot(firstDirection);
            var b = view.Dot(secondDirection);
            value = Math.Abs(b) < Math.Abs(a) ? b : a;
            return double.IsFinite(value) ? null : SilhouetteSingularityFailure.NonFiniteEvaluation;
        }
    }

    // Principal directions admit a sign ambiguity. This equation tests their signed components,
    // so it needs the orientation and root order chosen by SolidCore's EvaluateGeometric.
    private static bool TryGetSilhouettePrincipalFrame(SurfaceDerivatives3d jet, out double gaussian,
        out Vector3d first, out Vector3d second)
    {
        const double zero = 1e-12;
        const double squaredZero = 1e-24;
        gaussian = 0;
        first = default;
        second = default;
        var du = jet.DerivativeU;
        var dv = jet.DerivativeV;
        var normal = du.Cross(dv);
        // Limiting normals at poles require a separate one-sided evaluation.
        if (!Normalize(ref normal))
            return false;
        if (du.LengthSquared < squaredZero)
            du = dv.Cross(normal);
        if (dv.LengthSquared < squaredZero)
            dv = normal.Cross(du);
        var e = du.Dot(du);
        var f = du.Dot(dv);
        var g = dv.Dot(dv);
        var l = jet.DerivativeUU.Dot(normal);
        var m = jet.DerivativeUV.Dot(normal);
        var n = jet.DerivativeVV.Dot(normal);
        var determinant = e * g - f * f;
        var gaussianNumerator = l * n - m * m;
        var meanNumerator = e * n - 2 * f * m + g * l;
        if (Math.Abs(determinant) <= zero * Math.Abs(gaussianNumerator) ||
            Math.Abs(2 * determinant) <= zero * Math.Abs(meanNumerator))
            return false;
        gaussian = gaussianNumerator / determinant;
        var mean = meanNumerator / (2 * determinant);
        var discriminant = mean * mean - gaussian;
        var radius = discriminant < squaredZero ? 0 : Math.Sqrt(discriminant);
        var larger = mean + radius;
        var smaller = mean - radius;
        if (!double.IsFinite(larger) || !double.IsFinite(smaller))
            return false;
        if (Math.Abs(larger - smaller) < 1e-6 * (1 + Math.Abs(larger) + Math.Abs(smaller)))
        {
            first = du;
            if (!Normalize(ref first))
                return false;
            second = first.Cross(dv).Cross(first);
            return Normalize(ref second);
        }

        var roots = PolynomialRoots.SolveQuadratic(e * m - f * l, e * n - g * l, f * n - g * m, zero);
        if (roots.Count > 0)
        {
            first = du.Add(dv.Scale(roots.First));
            if (first.LengthSquared < squaredZero)
                first = du;
            second = normal.Cross(first);
        }
        else if (du.MaximumMagnitude > dv.MaximumMagnitude)
        {
            first = du;
            second = normal.Cross(first);
        }
        else
        {
            first = dv;
            second = first.Cross(normal);
        }
        var wu = first.Dot(du);
        var wv = first.Dot(dv);
        var a = (g * wu - f * wv) / determinant;
        var b = (-f * wu + e * wv) / determinant;
        var metric = e * a * a + 2 * f * a * b + g * b * b;
        if (metric > squaredZero)
        {
            var curvature = (l * a * a + 2 * m * a * b + n * b * b) / metric;
            if (Math.Abs(curvature - smaller) < Math.Abs(curvature - larger))
                (first, second) = (second, first);
        }
        if (first.LengthSquared > squaredZero && !Normalize(ref first) ||
            second.LengthSquared > squaredZero && !Normalize(ref second))
            return false;
        if (first.Cross(second).Dot(normal) < 0)
            second = second.Scale(-1);
        return first.IsFinite && second.IsFinite;

        static bool Normalize(ref Vector3d vector)
        {
            var squared = vector.LengthSquared;
            if (!double.IsFinite(squared) || squared < squaredZero)
                return false;
            if (Math.Abs(squared - 1) > squaredZero)
                vector = vector.Divide(Math.Sqrt(squared));
            return true;
        }
    }
}
