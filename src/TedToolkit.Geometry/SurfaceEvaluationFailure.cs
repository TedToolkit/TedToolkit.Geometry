// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts eval.rs::EvalError, eval/surface.rs::nurbs, eval/spline.rs::EvalSurface::eval and eval/collapse.rs::collapse_near.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Identifies why the SolidCore curve or surface evaluator cannot answer a query.</summary>
public enum EvaluationFailureKind
{
    /// <summary>The evaluator does not support the geometry type or degree.</summary>
    Unsupported,
    /// <summary>The geometry or query options are malformed.</summary>
    Invalid,
    /// <summary>The control net or knot vector exceeds the evaluator's supported storage.</summary>
    TooLarge,
    /// <summary>The point or a required derivative cannot be evaluated.</summary>
    Unevaluable,
    /// <summary>The derivatives provide no limiting normal at the pole.</summary>
    Degenerate,
    /// <summary>The query's reach cannot cover its displacement onto the knot range.</summary>
    OffRange,
}

/// <summary>A geometry evaluation failure with the site-specific reason.</summary>
public sealed record EvaluationFailure(EvaluationFailureKind Kind, string Detail)
{
    /// <summary>Gets the SolidCore error message.</summary>
    public override string ToString() => (Kind switch
    {
        EvaluationFailureKind.Unsupported => "not supported yet",
        EvaluationFailureKind.Invalid => "invalid geometry",
        EvaluationFailureKind.TooLarge => "too large",
        EvaluationFailureKind.Unevaluable => "cannot be evaluated",
        EvaluationFailureKind.Degenerate => "degenerate",
        EvaluationFailureKind.OffRange => "off the surface's range",
        _ => throw new ArgumentOutOfRangeException(nameof(Kind)),
    }) + ": " + Detail;
}

public sealed partial class SurfaceEvaluationPlan
{
    private const int MaximumEvaluatorKnots = 1 << 18;

    /// <summary>Creates an evaluation plan with degree at most 16 and up to 262144 knots per axis.</summary>
    /// <remarks>The immutable control net is retained at its allocated size, within the managed array limits.</remarks>
    public static bool TryCreate(ISurface3d surface, Bounds2d domain, [NotNullWhen(true)] out SurfaceEvaluationPlan? plan,
        [NotNullWhen(false)] out EvaluationFailure? failure)
    {
        ArgumentNullException.ThrowIfNull(surface);
        plan = null;
        failure = (surface is PeriodicSplineSurface3d periodic ? periodic.Spline : surface) switch
        {
            BSplineSurface spline => Check(new CertifiedSplinePartials.Net(spline)),
            HomogeneousBSplineSurface spline => Check(new CertifiedSplinePartials.Net(spline)),
            PlacedRevolutionSurface3d revolution => CheckRevolution(revolution),
            _ => null,
        };
        if (failure is not null)
            return false;
        try
        {
            plan = Create(surface, domain);
            return true;
        }
        catch (NotSupportedException ex) { failure = new(EvaluationFailureKind.Unsupported, ex.Message); }
        catch (ArgumentException ex) { failure = new(EvaluationFailureKind.Invalid, ex.Message); }
        catch (ArithmeticException ex) { failure = new(EvaluationFailureKind.Unevaluable, ex.Message); }
        return false;

        static EvaluationFailure? Check(CertifiedSplinePartials.Net net)
        {
            if (net.DegreeU is 0 or > 16 || net.DegreeV is 0 or > 16)
                return new(EvaluationFailureKind.Unsupported, $"a spline surface of degree ({net.DegreeU}, {net.DegreeV})");
            // The control sources already validate their grid against an allocated span.
            // SolidCore limits the point count by addressable storage rather than a fixed work cap.
            return net.KnotsU.Length > MaximumEvaluatorKnots || net.KnotsV.Length > MaximumEvaluatorKnots ||
                (long)net.CountU * net.CountV > Array.MaxLength
                ? new(EvaluationFailureKind.TooLarge, $"a spline surface of {net.CountU} × {net.CountV} points") : null;
        }

        static EvaluationFailure? CheckRevolution(PlacedRevolutionSurface3d revolution)
        {
            int degree = revolution.Profile switch
            {
                BSplineCurve spline => spline.Degree,
                HomogeneousBSplineCurve spline => spline.Degree,
                LineSegment3d => 1,
                _ => -1,
            };
            if (degree < 0)
                return new(EvaluationFailureKind.Unsupported, "a revolution of a conic, polyline or intersection profile");
            if (degree is 0 or > 16)
                return new(EvaluationFailureKind.Unsupported, $"a spline curve of degree {degree}");
            var length = Math.Sqrt(revolution.AxisDirection.LengthSquared);
            return length > 1e-9 && double.IsFinite(length) ? null : new(EvaluationFailureKind.Invalid, "revolution axis");
        }
    }

    /// <summary>Evaluates a point and its unit normal, using the native mixed second derivative limit at a pole.</summary>
    public bool TryEvaluatePointNormal(Point2d at, out Point3d point, out Vector3d normal,
        [NotNullWhen(false)] out EvaluationFailure? failure)
    {
        point = default;
        normal = default;
        failure = null;
        if (!TryReadPartials(at, out var sample))
        {
            failure = new(EvaluationFailureKind.Unevaluable, FormattableString.Invariant($"the surface at ({at.X}, {at.Y})"));
            return false;
        }
        var u = sample.DerivativeU;
        var v = sample.DerivativeV;
        var cross = u.Cross(v);
        if (!(cross.LengthSquared > 1e-20 * Math.Max(1e-300, u.LengthSquared * v.LengthSquared)) ||
            !TryNormalize(cross, out normal))
        {
            if (!TryEvaluateSecondDerivatives(at, out var partials))
            {
                failure = new(EvaluationFailureKind.Unevaluable, FormattableString.Invariant($"the surface at ({at.X}, {at.Y})"));
                return false;
            }
            var uv = partials.DerivativeUV;
            var limit = u.LengthSquared <= v.LengthSquared
                ? uv.Cross(AtEnd(false, at.Y) ? v.Scale(-1) : v)
                : (AtEnd(true, at.X) ? u.Scale(-1) : u).Cross(uv);
            if (!TryNormalize(limit, out normal))
            {
                failure = new(EvaluationFailureKind.Degenerate, FormattableString.Invariant($"no normal at the pole ({at.X}, {at.Y})"));
                return false;
            }
        }
        if (_reversesNormal)
            normal = normal.Scale(-1);
        point = sample.Point;
        return true;

        bool AtEnd(bool alongU, double parameter) => Evaluator switch
        {
            PeriodicSplineSurface3d spline => parameter >= (alongU ? spline.DomainU.Max : spline.DomainV.Max),
            PlacedRevolutionSurface3d revolution when revolution.ProfileParameterFirst == alongU => parameter >= revolution.ProfileDomain.Max,
            _ => false,
        };

        static bool TryNormalize(Vector3d candidate, out Vector3d result)
        {
            var length = Math.Sqrt(candidate.LengthSquared);
            result = default;
            if (!(length > 1e-9 && double.IsFinite(length)))
                return false;
            result = candidate.Divide(length);
            return true;
        }
    }
}

public sealed partial class PeriodicSplineSurface3d
{
    /// <summary>Classifies the two isocurves and reports the native refusal when the knot-range shift cannot be covered.</summary>
    public bool TryClassifyCollapsedIsocurvesNear(double u, double v, out SurfaceSingularDirections directions,
        [NotNullWhen(false)] out EvaluationFailure? failure, double reach = 0)
    {
        directions = SurfaceSingularDirections.None;
        if (!double.IsFinite(u) || !double.IsFinite(v))
        {
            failure = new(EvaluationFailureKind.Unevaluable, FormattableString.Invariant($"pole classification: parameters ({u}, {v}) not finite"));
            return false;
        }
        if (!(double.IsFinite(reach) && reach >= 0))
        {
            failure = new(EvaluationFailureKind.Invalid, FormattableString.Invariant($"pole classification: reach {reach} is not a finite length"));
            return false;
        }
        return CertifiedSplinePartials.TryClassifyNear(ControlNet, WrapParameters(u, v), reach, out directions, out failure);
    }
}
