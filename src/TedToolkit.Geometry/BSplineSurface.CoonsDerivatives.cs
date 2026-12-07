// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateCoonsBoundaryCrvs and the bicubic SmBSplineSurface::CreateCoonsPatch route, USD BRep v1.0.2.
// Face-side twist selection follows SolidCore's nurbs/b_spline_surface_n_lib/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>A polynomial boundary and its transverse first-partial field.</summary>
/// <param name="Curve">The boundary curve in increasing parameter order.</param>
/// <param name="CrossDerivative">
/// A polynomial spline whose XYZ coordinates are vectors in the increasing transverse direction.
/// Its parameter runs along the boundary.
/// </param>
public readonly record struct CoonsBoundary(BSplineCurve Curve, BSplineCurve CrossDerivative)
{
    /// <summary>Marks a boundary on a body face for corner twist selection.</summary>
    /// <remarks>At a corner with one marked boundary, the unmarked boundary supplies the mixed partial
    /// used by the corner interpolant. This preserves the slope of the marked transverse field at that end.</remarks>
    public bool IsFaceSide { get; init; }
}

/// <summary>Controls how a Coons patch reconciles its boundary partials at the corners.</summary>
public enum CoonsDerivativeCompatibility
{
    /// <summary>Rejects incompatible endpoint partials or mixed partials.</summary>
    Strict,

    /// <summary>Uses the supplied fields with the selected corner twists.</summary>
    Unchecked,

    /// <summary>Rescales field control vectors to match endpoint magnitudes before choosing corner twists.</summary>
    AdjustEndpointMagnitudes,
}

/// <summary>Controls construction of a derivative-constrained Coons patch.</summary>
/// <param name="Compatibility">The treatment of transverse partials and corner twists.</param>
/// <param name="UseUnitInterval">
/// Builds the Hermite blends on [0, 1] in both axes, as in the SMLib public wrapper.
/// Curves in a family with different domains are first mapped to [0, 1].
/// </param>
/// <param name="ModelTolerance">The tolerance for matching positions and transverse derivatives at a corner.</param>
/// <param name="TwistTolerance">The strict compatibility tolerance for mixed partials, or 100 times the model tolerance.</param>
/// <param name="KnotTolerance">The tolerance for merging nearby knots. Zero retains distinct knots. Null uses the SMLib rules.</param>
public sealed record CoonsDerivativeOptions(
    CoonsDerivativeCompatibility Compatibility = CoonsDerivativeCompatibility.Strict,
    bool UseUnitInterval = false,
    double ModelTolerance = 1e-7,
    double? TwistTolerance = null,
    double? KnotTolerance = 0);

public sealed partial class BSplineSurface
{
    /// <summary>Creates a Coons patch from four polynomial boundary curves and their transverse partials.</summary>
    /// <param name="uAtMinimumV">The increasing-U boundary and its V partial at minimum V.</param>
    /// <param name="uAtMaximumV">The increasing-U boundary and its V partial at maximum V.</param>
    /// <param name="vAtMinimumU">The increasing-V boundary and its U partial at minimum U.</param>
    /// <param name="vAtMaximumU">The increasing-V boundary and its U partial at maximum U.</param>
    /// <param name="options">The compatibility policy, parameterization, and tolerances.</param>
    /// <returns>A polynomial patch built from two cubic Hermite blends and a corner interpolant.</returns>
    /// <remarks>
    /// Each family consists of two opposite boundaries and their fields. The default requires a common
    /// parameter domain within each family and uses the supplied vector components in those parameter
    /// units. Unit-interval blending uses the vector components in output parameter units.
    /// When the two sides at a corner have the same face-side designation, the patch averages their mixed partials.
    /// The magnitude adjustment preserves each nonzero control vector's direction and keeps a zero
    /// endpoint vector zero. Unchecked and adjusted inputs can produce transverse derivatives that
    /// differ from the supplied fields.
    /// </remarks>
    /// <exception cref="ArgumentException">A boundary or derivative field is invalid or fails the selected compatibility checks.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The options contain a negative or nonfinite tolerance or an undefined policy.</exception>
    /// <exception cref="ArithmeticException">The patch cannot be represented with finite coordinates or a valid knot vector.</exception>
    public static BSplineSurface CreateCoonsPatch(CoonsBoundary uAtMinimumV, CoonsBoundary uAtMaximumV,
        CoonsBoundary vAtMinimumU, CoonsBoundary vAtMaximumU, CoonsDerivativeOptions? options = null)
    {
        options ??= new();
        var tolerance = options.ModelTolerance;
        var twistTolerance = options.TwistTolerance ?? Math.Min(double.MaxValue, 100 * tolerance);
        if (!Enum.IsDefined(options.Compatibility) || !IsCoonsTolerance(tolerance) ||
            !IsCoonsTolerance(twistTolerance) || options.KnotTolerance is double knots && !IsCoonsTolerance(knots))
            throw new ArgumentOutOfRangeException(nameof(options));

        var u = PrepareCoonsDerivativeFamily(uAtMinimumV, uAtMaximumV, options);
        var v = PrepareCoonsDerivativeFamily(vAtMinimumU, vAtMaximumU, options);
        var uKnots = CoonsHermiteKnots(u[0], options.UseUnitInterval);
        var vKnots = CoonsHermiteKnots(v[0], options.UseUnitInterval);
        var twists = PrepareCoonsCornerTwists(u, v, options.Compatibility, tolerance, twistTolerance,
            [uAtMinimumV.IsFaceSide, uAtMaximumV.IsFaceSide, vAtMinimumU.IsFaceSide, vAtMaximumU.IsFaceSide]);
        var acrossU = BuildCoonsHermiteStrip(v, uKnots, SurfaceParameterAxis.U);
        var acrossV = BuildCoonsHermiteStrip(u, vKnots, SurfaceParameterAxis.V);
        var tensor = BuildCoonsCornerPatch(acrossU, acrossV, twists, uKnots, vKnots);
        return CombinePolynomialSurfaceBlends(acrossU, acrossV, tensor, options.KnotTolerance ?? 1e-8);
    }

    private static bool IsCoonsTolerance(double value) => value >= 0 && double.IsFinite(value);

    private static BSplineCurve[] PrepareCoonsDerivativeFamily(CoonsBoundary first, CoonsBoundary last,
        CoonsDerivativeOptions options)
    {
        BSplineCurve[] family = [first.Curve, last.Curve, first.CrossDerivative, last.CrossDerivative];
        foreach (var member in family)
        {
            if (member is null || !member.Weights.IsEmpty)
                throw new ArgumentException("Every derivative-constrained Coons boundary and field must be a polynomial spline.");
            if (!options.UseUnitInterval &&
                (member.DomainStart != family[0].DomainStart || member.DomainEnd != family[0].DomainEnd))
                throw new ArgumentException("The Coons curves and fields in each axis must share a parameter domain.");
        }
        return BSplineCurve.MakeCompatible(family, options.KnotTolerance);
    }

    private static Vector3d[] PrepareCoonsCornerTwists(BSplineCurve[] u, BSplineCurve[] v,
        CoonsDerivativeCompatibility compatibility, double tolerance, double twistTolerance,
        ReadOnlySpan<bool> faceSides)
    {
        for (var i = 0; i < 2; i++)
        for (var j = 0; j < 2; j++)
            _ = CoonsCorner(CoonsSplineEndpoint(u[j], i), CoonsSplineEndpoint(v[i], j), tolerance);

        for (var i = 0; i < 2; i++)
        {
            var normalU = CoonsSplineTangent(v[0], i);
            var normalV = CoonsSplineTangent(u[0], i);
            var otherU = CoonsSplineTangent(v[1], i);
            var otherV = CoonsSplineTangent(u[1], i);
            u[i + 2] = ReconcileCoonsDerivatives(u[i + 2], normalU, otherU, compatibility, tolerance);
            v[i + 2] = ReconcileCoonsDerivatives(v[i + 2], normalV, otherV, compatibility, tolerance);
        }

        var twists = new Vector3d[4];
        for (var i = 0; i < 2; i++)
        for (var j = 0; j < 2; j++)
        {
            var first = CoonsSplineTangent(u[j + 2], i);
            var second = CoonsSplineTangent(v[i + 2], j);
            if (compatibility == CoonsDerivativeCompatibility.Strict && first.Subtract(second).Length > twistTolerance)
                throw new ArgumentException("The Coons corner mixed partials disagree.");
            var onFaceU = faceSides[j];
            var onFaceV = faceSides[i + 2];
            twists[i * 2 + j] = onFaceU == onFaceV
                ? first.AsPoint().Midpoint(second.AsPoint()).OffsetFrom(default)
                : onFaceU ? second : first;
        }
        return twists;
    }

    private static Point3d CoonsSplineEndpoint(BSplineCurve curve, int end) =>
        curve.ControlPoints[end == 0 ? 0 : curve.ControlPoints.Length - 1];

    private static Vector3d CoonsSplineTangent(BSplineCurve curve, int end) =>
        curve.EvaluateWithDerivative(end == 0 ? curve.DomainStart : curve.DomainEnd).Derivative;

    private static BSplineCurve ReconcileCoonsDerivatives(BSplineCurve field, Vector3d first, Vector3d last,
        CoonsDerivativeCompatibility compatibility, double tolerance)
    {
        if (compatibility == CoonsDerivativeCompatibility.Unchecked)
            return field;
        var start = field.ControlPoints[0].OffsetFrom(default);
        var end = field.ControlPoints[^1].OffsetFrom(default);
        if (start.Subtract(first).Length <= tolerance && end.Subtract(last).Length <= tolerance)
            return field;
        if (compatibility == CoonsDerivativeCompatibility.Strict)
            throw new ArgumentException("A transverse Coons derivative disagrees with the adjacent boundary tangent.");

        var ratio0 = CoonsMagnitudeRatio(first, start);
        var ratio1 = CoonsMagnitudeRatio(last, end);
        var sites = GetGrevilleSites(field);
        var width = field.DomainEnd - field.DomainStart;
        var constant = Math.Abs(ratio0.Subtract(ratio1).ToDouble()) < 1e-12;
        var points = new Point3d[sites.Length];
        for (var i = 0; i < points.Length; i++)
        {
            // SMLib applies the affine scale at the controls' Greville sites.
            var fraction = constant ? .5 : (sites[i] - field.DomainStart) / width;
            var scale = ratio0.Multiply(ScaledNumber.From(1 - fraction)).Add(ratio1.Multiply(ScaledNumber.From(fraction)));
            points[i] = CreateWeightedTaylorControl(field.ControlPoints[i], scale).ToVector().AsPoint();
        }
        return new(field.Degree, points, field.Knots);
    }

    private static ScaledNumber CoonsMagnitudeRatio(Vector3d target, Vector3d current) =>
        current == default ? ScaledNumber.From(1) : ScaledVector3d.From(target).Length.Divide(ScaledVector3d.From(current).Length);

    private static double[] CoonsHermiteKnots(BSplineCurve family, bool unitInterval)
    {
        var lower = unitInterval ? 0 : family.DomainStart;
        var upper = unitInterval ? 1 : family.DomainEnd;
        return [lower, lower, lower, lower, upper, upper, upper, upper];
    }

    private static BSplineSurface BuildCoonsHermiteStrip(BSplineCurve[] family, double[] crossKnots, SurfaceParameterAxis crossAxis)
    {
        var count = family[0].ControlPoints.Length;
        if (4L * count > Array.MaxLength)
            throw new ArgumentException("The Coons control grid exceeds the supported array size.");
        var points = new Point3d[4 * count];
        var crossU = crossAxis == SurfaceParameterAxis.U;
        var crossStride = crossU ? count : 1;
        var familyStride = crossU ? 1 : 4;
        var thirdWidth = ScaledNumber.From(crossKnots[^1] - crossKnots[0]).Divide(ScaledNumber.From(3));
        var negative = default(ScaledNumber).Subtract(thirdWidth);
        var one = ScaledNumber.From(1);
        for (var i = 0; i < count; i++)
        {
            var index = i * familyStride;
            var first = family[0].ControlPoints[i];
            var last = family[1].ControlPoints[i];
            points[index] = first;
            points[index + crossStride] = CreateWeightedTaylorControl(first, one)
                .Add(CreateWeightedTaylorControl(family[2].ControlPoints[i], thirdWidth)).ToVector().AsPoint();
            points[index + 2 * crossStride] = CreateWeightedTaylorControl(last, one)
                .Add(CreateWeightedTaylorControl(family[3].ControlPoints[i], negative)).ToVector().AsPoint();
            points[index + 3 * crossStride] = last;
        }
        return crossU ? new(3, family[0].Degree, points, crossKnots, family[0].Knots) :
            new(family[0].Degree, 3, points, family[0].Knots, crossKnots);
    }

    private static BSplineSurface BuildCoonsCornerPatch(BSplineSurface acrossU, BSplineSurface acrossV,
        Vector3d[] twists, double[] uKnots, double[] vKnots)
    {
        var points = new Point3d[16];
        var lastU = acrossV.ControlPointCountU - 1;
        var lastV = acrossU.ControlPointCountV - 1;
        var twistScale = ScaledNumber.From(uKnots[^1] - uKnots[0]).Multiply(ScaledNumber.From(vKnots[^1] - vKnots[0]))
            .Divide(ScaledNumber.From(9));
        var one = ScaledNumber.From(1);
        for (var u = 0; u < 4; u++)
        {
            points[u * 4] = acrossU.ControlPoints[u * (lastV + 1)];
            points[u * 4 + 3] = acrossU.ControlPoints[u * (lastV + 1) + lastV];
        }
        for (var v = 1; v < 3; v++)
        {
            points[v] = acrossV.ControlPoints[v];
            points[12 + v] = acrossV.ControlPoints[lastU * 4 + v];
        }
        for (var i = 0; i < 2; i++)
        for (var j = 0; j < 2; j++)
        {
            var u = i * 3;
            var v = j * 3;
            var uStep = i == 0 ? 4 : -4;
            var vStep = j == 0 ? 1 : -1;
            var corner = u * 4 + v;
            var scale = i == j ? twistScale : default(ScaledNumber).Subtract(twistScale);
            points[corner + uStep + vStep] =
                CreateWeightedTaylorControl(points[corner + uStep], one).Subtract(CreateWeightedTaylorControl(points[corner], one))
                    .Add(CreateWeightedTaylorControl(points[corner + vStep], one)).Add(CreateWeightedTaylorControl(twists[i * 2 + j].AsPoint(), scale))
                    .ToVector().AsPoint();
        }
        return new(3, 3, points, uKnots, vKnots);
    }
}
