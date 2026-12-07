// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts extent, linear-generator and representation checks in surface/surface/assert_valid.rs.

namespace TedToolkit.Geometry;

/// <summary>Failed geometric conditions on a bounded linear extrusion.</summary>
[Flags]
public enum LinearExtrusionGeometryIssues
{
    /// <summary>The requested checks passed.</summary>
    None = 0,
    /// <summary>The translation per unit of V has negligible or nonfinite length.</summary>
    SweepVector = 1,
    /// <summary>The U rectangle width is nonfinite or no larger than the effective zero.</summary>
    InvalidURange = 2,
    /// <summary>The V rectangle width is nonfinite or no larger than the effective zero.</summary>
    InvalidVRange = 4,
    /// <summary>The U range extends beyond the active interval of the generator.</summary>
    OutsideProfile = 8,
    /// <summary>A line sweep is singular because the directions are parallel or one is negligible.</summary>
    SingularLineSweep = 16,
    /// <summary>The spline uses a different parameter rectangle.</summary>
    SplineDomain = 32,
    /// <summary>At least one sampled point disagrees with the affine sweep.</summary>
    SplinePoint = 64,
    /// <summary>A profile tangent is parallel or antiparallel to the sweep vector.</summary>
    ParallelProfileTangent = 128,
    /// <summary>The candidate's profile axis has different knot locations or multiplicities from the bounded generator.</summary>
    SplineGeneratorKnots = 256,
    /// <summary>At least one mapped sample fails to recover its original parameter within the scaled tolerance.</summary>
    SplineParameterRoundTrip = 512,
}

public sealed partial class LinearExtrusionSurface3d
{
    /// <summary>Checks a bounded extrusion and optionally compares it with a spline in the same parameters.</summary>
    /// <param name="domain">The bounded profile interval in U and the translation interval in V.</param>
    /// <param name="spline">The optional corresponding spline.</param>
    /// <param name="cancellationToken">Cancels during the tangent search or between sample comparisons.</param>
    /// <returns>The failed extent, generator direction, and representation checks.</returns>
    /// <remarks>U may be a proper subinterval of the generator. The equivalence test uses a four-by-four sample
    /// grid and the native absolute point tolerance of 10⁻⁶. Exact spline profiles also check the candidate's
    /// U knots and multiplicities against the bounded generator. Line sweeps check uniqueness analytically.
    /// Exact spline, circular, elliptical, and hyperbolic profiles search for parallel tangents throughout the bounded profile. Full circles
    /// and ellipses may cross their parameter seams.</remarks>
    /// <exception cref="ArithmeticException">A tangent search, sampled point, or distance exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public LinearExtrusionGeometryIssues CheckGeometry(Bounds2d domain, BSplineSurface? spline = null,
        CancellationToken cancellationToken = default)
    {
        const double effectiveZero = 1e-12;
        cancellationToken.ThrowIfCancellationRequested();
        var issues = LinearExtrusionGeometryIssues.None;
        var length = TranslationPerUnit.Length;
        if (!(length > effectiveZero && double.IsFinite(length)))
            issues |= LinearExtrusionGeometryIssues.SweepVector;
        if (!(domain.Width > effectiveZero && double.IsFinite(domain.Width)))
            issues |= LinearExtrusionGeometryIssues.InvalidURange;
        if (!(domain.Height > effectiveZero && double.IsFinite(domain.Height)))
            issues |= LinearExtrusionGeometryIssues.InvalidVRange;
        if (!IsWithinProfileRange(domain.U))
            issues |= LinearExtrusionGeometryIssues.OutsideProfile;

        var direction = Profile switch
        {
            Line3d line => line.Direction,
            LineSegment3d segment => segment.End.OffsetFrom(segment.Start),
            _ => default,
        };
        var isLine = Profile is Line3d or LineSegment3d;
        if (isLine)
        {
            if (length <= effectiveZero ||
                !direction.TryGetLengthAndDirection(out var lineLength, out var generator) || lineLength <= effectiveZero ||
                !TranslationPerUnit.TryNormalizeDirection(out var sweep) ||
                Math.Atan2(generator.Cross(sweep).Length, Math.Abs(generator.Dot(sweep))) <= ExtrusionAngularTolerance)
                issues |= LinearExtrusionGeometryIssues.SingularLineSweep;
        }

        const LinearExtrusionGeometryIssues invalidProfileRange =
            LinearExtrusionGeometryIssues.InvalidURange | LinearExtrusionGeometryIssues.OutsideProfile;
        const LinearExtrusionGeometryIssues invalidDomain = invalidProfileRange | LinearExtrusionGeometryIssues.InvalidVRange;
        var scanTangents = !isLine && (issues & (invalidProfileRange | LinearExtrusionGeometryIssues.SweepVector)) == 0;
        var candidate = (issues & invalidDomain) == 0 ? spline : null;
        var profile = scanTangents || candidate is not null ? TryReadSplineProfile(domain.U) : null;
        if (scanTangents)
        {
            var angular = TryReadAngularProfile(domain.U, out var arc);
            var tangentProfile = Profile is Hyperbola3d hyperbola ? hyperbola.WithDomain(domain.U).ToBSplineCurve() : profile;
            if (angular || tangentProfile is not null)
            {
                var angleLimit = Math.Min(Math.PI / 2, ReadProfileClassificationTolerance(
                    Profile.Evaluate(domain.U.Min), Profile.Evaluate(domain.U.Evaluate(.45678))));
                var parallel = angular ? HasParallelAngularTangent(arc, angleLimit) :
                    tangentProfile!.FindParallelTangents(TranslationPerUnit, angleLimit, cancellationToken: cancellationToken).Length != 0;
                if (parallel)
                    issues |= LinearExtrusionGeometryIssues.ParallelProfileTangent;
            }
        }

        return candidate is null ? issues : issues | CheckSplineRepresentation(domain, candidate,
            profile is null ? [] : profile.Knots, cancellationToken).Issues;
    }
}
