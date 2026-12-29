// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts network and build in nurbs/gordon.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Describes why a curve network could not produce a certified Gordon surface.</summary>
public enum GordonNetworkFailure
{
    /// <summary>A pair lacks exactly one isolated crossing.</summary>
    CrossingCount,
    /// <summary>Crossing parameters are out of order.</summary>
    CrossingOrder,
    /// <summary>A pair does not meet within tolerance at its required common parameter.</summary>
    CrossingGap,
    /// <summary>The surface cannot be certified within tolerance of the input curves.</summary>
    InsufficientTolerance,
    /// <summary>A collapsed side is repeated or appears inside a family.</summary>
    CollapsedSidePlacement,
    /// <summary>Two neighboring sections meet at one end that the full family does not share.</summary>
    MeetingSectionEnds,
    /// <summary>Two neighboring sections have no usable separation.</summary>
    CoincidentSections,
    /// <summary>A face continuity condition is outside the supported outer ends.</summary>
    ConditionPlacement,
    /// <summary>A required face frame or tangent field could not be evaluated or verified.</summary>
    BoundaryTangency,
    /// <summary>A loft with increased tangent strength could not be shown regular.</summary>
    StrengthRegularity,
    /// <summary>The loft does not meet the required normal curvature along the adjacent face.</summary>
    BoundaryCurvature,
    /// <summary>The mixed derivatives from two face conditions could not be fitted within tolerance.</summary>
    BoundaryTwist,
    /// <summary>Face conditions act in both network directions and include a curvature condition.</summary>
    CrossedCurvature,
    /// <summary>A single transversal meets some sections at an end and some in the interior.</summary>
    CrossingEndAndInterior,
    /// <summary>A single transversal meets opposite section ends.</summary>
    CrossingOppositeEnds,
    /// <summary>A guide to a lone face-conditioned edge meets that edge partway along the guide.</summary>
    TransversalMustStartOnBoundary,
    /// <summary>A spline interpolation step failed before the network could be certified.</summary>
    FitFailed,
}

/// <summary>Represents the tangent incompatibility measured where an input curve crosses a face-conditioned boundary.</summary>
public enum GordonBoundaryCrossingFailure
{
    /// <summary>The placed crossing curve has a zero first derivative at the boundary.</summary>
    NoDirection,
    /// <summary>The crossing curve leaves the face's tangent plane beyond the angular tolerance.</summary>
    LeavesFace,
    /// <summary>The crossing curve has too little outward direction to continue the face at that boundary.</summary>
    TurnsBack,
}

/// <summary>Represents a measured tangent failure at a crossing between two authored network curves.</summary>
/// <param name="Failure">The failed tangent check.</param>
/// <param name="ConditionedFamily">The caller's U or V input family containing the face-conditioned curve.</param>
/// <param name="Continuity">The requested G1 or G2 continuity for a <see cref="GordonBoundaryCrossingFailure.LeavesFace"/>
/// failure, or <see langword="null"/> for the other checks.</param>
/// <param name="AngleDegrees">The unsigned angle to the tangent plane in degrees, from zero through 90, for a
/// <see cref="GordonBoundaryCrossingFailure.LeavesFace"/> failure, or <see langword="null"/> for the other checks.</param>
public readonly record struct GordonBoundaryCrossingDiagnostic(GordonBoundaryCrossingFailure Failure, SurfaceParameterAxis ConditionedFamily,
    SurfaceContinuityLevel? Continuity, double? AngleDegrees);

/// <summary>Represents a measured normal-curvature mismatch at an input crossing with a G2 boundary.</summary>
/// <param name="ConditionedFamily">The caller's U or V family containing the face-conditioned boundary.</param>
/// <param name="Observed">The signed normal curvature of the placed crossing curve at unit tangent strength,
/// in inverse model units.</param>
/// <param name="Expected">The signed normal curvature of the adjacent face in the checked direction, in inverse model units.</param>
public readonly record struct GordonBoundaryCurvatureDiagnostic(SurfaceParameterAxis ConditionedFamily, double Observed, double Expected);

/// <summary>Identifies the spline operation that prevented a network fit.</summary>
public enum GordonFitFailure
{
    /// <summary>The interpolation matrix has a vanishing or unresolved pivot.</summary>
    Singular,
    /// <summary>The interpolating knot sequence cannot be separated at working precision.</summary>
    Knots,
    /// <summary>A solved control has no finite Cartesian representation.</summary>
    Numerical,
}

/// <summary>Reports the reason a Gordon network could not be certified.</summary>
public sealed class GordonNetworkException : InvalidOperationException
{
    internal GordonNetworkException(GordonNetworkFailure reason, int? uCurveIndex = null, int? vCurveIndex = null,
        int? crossingCount = null, double? deviationBound = null, SplineSolveException? fit = null)
        : base(reason switch
        {
            GordonNetworkFailure.CrossingCount => $"U curve {uCurveIndex} and V curve {vCurveIndex} must have exactly one isolated crossing.",
            GordonNetworkFailure.CrossingOrder => "The network crossing parameters are out of order.",
            GordonNetworkFailure.CrossingGap => $"U curve {uCurveIndex} and V curve {vCurveIndex} do not meet at their required common site.",
            GordonNetworkFailure.CollapsedSidePlacement => "The collapsed boundary side must be unique and outermost.",
            GordonNetworkFailure.MeetingSectionEnds => "Adjacent sections meet at an end that the full family does not share.",
            GordonNetworkFailure.CoincidentSections => "Adjacent boundary sections coincide within the parameter placement tolerance.",
            GordonNetworkFailure.ConditionPlacement => "A face continuity condition requires an outer section of a boundary family.",
            GordonNetworkFailure.BoundaryTangency => "The loft's tangent field could not be verified against the adjacent face.",
            GordonNetworkFailure.BoundaryCurvature => "The loft's normal curvature could not be verified against the adjacent face.",
            GordonNetworkFailure.BoundaryTwist => "The mixed derivatives from the face conditions could not be fitted within tolerance.",
            GordonNetworkFailure.CrossedCurvature => "A network with a curvature condition requires a single conditioned direction.",
            GordonNetworkFailure.CrossingEndAndInterior => "A single transversal must meet all sections at ends or all in their interiors.",
            GordonNetworkFailure.CrossingOppositeEnds => "A single transversal cannot meet opposite section ends.",
            GordonNetworkFailure.TransversalMustStartOnBoundary => "Every guide to a lone face-conditioned edge must start on that edge.",
            GordonNetworkFailure.StrengthRegularity => "The loft could not be shown regular at the requested tangent strength.",
            GordonNetworkFailure.FitFailed => fit!.Message,
            _ => "The Gordon surface cannot be certified within the requested tolerance.",
        }, fit)
    {
        FitFailure = fit?.Cause;
        Reason = reason;
        UCurveIndex = uCurveIndex;
        VCurveIndex = vCurveIndex;
        CrossingCount = crossingCount;
        DeviationBound = deviationBound;
    }

    /// <summary>Gets the reason a spline fit failed, or <see langword="null"/> for a geometric refusal.</summary>
    /// <remarks>A curve refit names its original input index. A cross-boundary derivative fit names its
    /// conditioned curve and sets <see cref="IsCrossTangentFit"/>. Both indices are null for a shared solve.</remarks>
    public GordonFitFailure? FitFailure { get; }

    /// <summary>Gets whether the failed fit was a derivative field across a conditioned boundary.</summary>
    public bool IsCrossTangentFit { get; internal init; }

    /// <summary>Gets the failed network condition.</summary>
    public GordonNetworkFailure Reason { get; }

    /// <summary>Gets the affected U-directed curve index, when a single pair is identified.</summary>
    public int? UCurveIndex { get; }

    /// <summary>Gets the affected V-directed curve index, when a single pair is identified.</summary>
    public int? VCurveIndex { get; }

    /// <summary>Gets the second input curve index when two neighboring loft sections meet at an end.</summary>
    /// <value>The index in the same input family as the first section, identified by <see cref="UCurveIndex"/>
    /// or <see cref="VCurveIndex"/>. This is <see langword="null"/> for other failures.</value>
    public int? MeetingCurveIndex { get; internal init; }

    /// <summary>Gets the measured input-crossing detail for a boundary tangency failure.</summary>
    /// <value>The tangent failure detail for the pair identified by <see cref="UCurveIndex"/> and <see cref="VCurveIndex"/>,
    /// or <see langword="null"/> when no measured crossing failure is available.</value>
    public GordonBoundaryCrossingDiagnostic? BoundaryCrossing { get; internal init; }

    /// <summary>Gets the measured normal-curvature mismatch for the authored input pair.</summary>
    /// <value>The observed and required curvatures for <see cref="UCurveIndex"/> and <see cref="VCurveIndex"/>,
    /// or <see langword="null"/> when no input-crossing mismatch was measured.</value>
    public GordonBoundaryCurvatureDiagnostic? BoundaryCurvature { get; internal init; }

    /// <summary>Gets the unsigned angle between the adjacent tangent planes at a corner conditioned in both directions.</summary>
    /// <value>The measured crease angle in degrees for the authored pair identified by <see cref="UCurveIndex"/> and
    /// <see cref="VCurveIndex"/>, or <see langword="null"/> when no corner crease was identified.</value>
    public double? BoundaryCreaseAngleDegrees { get; internal init; }

    /// <summary>Gets the number of isolated crossings for a failed pair.</summary>
    public int? CrossingCount { get; }

    /// <summary>Gets the measured upper bound when a finite certificate is available.</summary>
    public double? DeviationBound { get; }
}

/// <summary>A spline surface with a positional certificate for its construction from a curve network.</summary>
/// <param name="Surface">The polynomial Gordon surface.</param>
/// <param name="DeviationBound">The largest certified distance from an input curve to the surface.</param>
/// <param name="ParametersU">The common U crossing parameters, in V-directed curve order.</param>
/// <param name="ParametersV">The common V crossing parameters, in U-directed curve order.</param>
/// <param name="WasRefitted">Whether the input families were refitted to align or move crossing sites.</param>
public sealed record GordonNetworkSurface(BSplineSurface Surface, double DeviationBound,
    ImmutableArray<double> ParametersU, ImmutableArray<double> ParametersV, bool WasRefitted);

public sealed partial class BSplineSurface
{
    /// <summary>Fits and certifies a polynomial Gordon surface through an ordered network of curves.</summary>
    /// <param name="curvesAlongU">Two to 64 U-directed splines in increasing V order.</param>
    /// <param name="curvesAlongV">Two to 64 V-directed splines in increasing U order.</param>
    /// <param name="tolerance">The finite positive model-space deviation limit.</param>
    /// <param name="cancellationToken">Cancels crossing discovery and certification.</param>
    /// <returns>The surface, common parameter sites, and certified distance bound for the original network.</returns>
    /// <remarks>Each pair must cross once. The outer curves must cross the other family at its ends.
    /// Families with differing crossing parameters are refitted using a monotone parameter map.
    /// The certificate covers the full input traces, including between crossing sites.</remarks>
    /// <exception cref="ArgumentException">A family is outside the supported count or degree range, or contains a null curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve has unequal rational weights.</exception>
    /// <exception cref="GordonNetworkException">A spline fit failed, or the crossings or resulting surface cannot be certified.</exception>
    /// <exception cref="ArithmeticException">A parameter map or the fitted surface cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static GordonNetworkSurface CreateCertifiedGordonSurface(ReadOnlySpan<BSplineCurve> curvesAlongU,
        ReadOnlySpan<BSplineCurve> curvesAlongV, double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        try
        {
            return CreateCertifiedGordonSurfaceCore(curvesAlongU, curvesAlongV, Brep.DefaultTolerance, tolerance, cancellationToken);
        }
        catch (SplineSolveException failure)
        {
            throw new GordonNetworkException(GordonNetworkFailure.FitFailed, fit: failure);
        }
    }

    // solidcore-kernel/src/nurbs/network.rs::fit_failed attributes only single-target solves.
    internal static BSplineCurve FitNetworkSamples(Point3d[] points, double[] sites, bool alongU, int index,
        bool crossTangent, int degree = 3)
    {
        try
        {
            return BSplineCurve.Interpolate(points, sites, degree);
        }
        catch (SplineSolveException failure)
        {
            throw new GordonNetworkException(GordonNetworkFailure.FitFailed, alongU ? index : null, alongU ? null : index,
                fit: failure) { IsCrossTangentFit = crossTangent };
        }
    }

    private static GordonNetworkSurface CreateCertifiedGordonSurfaceCore(ReadOnlySpan<BSplineCurve> curvesAlongU,
        ReadOnlySpan<BSplineCurve> curvesAlongV, double crossingTolerance, double tolerance, CancellationToken cancellationToken,
        CertifiedNetworkSites? assignedSites = null, CrossedBoundaryConditions? conditions = null,
        int[]? orderU = null, int[]? orderV = null)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var u = PrepareCertifiedNetworkFamily(curvesAlongU, nameof(curvesAlongU), cancellationToken);
        var v = PrepareCertifiedNetworkFamily(curvesAlongV, nameof(curvesAlongV), cancellationToken);
        var network = assignedSites ?? ReadCertifiedCrossings(u.Compatible, v.Compatible, crossingTolerance, cancellationToken);
        var origin = u.Source[0].ControlPoints[0];
        var contacts = new Point3d[u.Source.Length * v.Source.Length];
        var (localU, localV) = (LocalNetworkCurves(u.Source, origin), LocalNetworkCurves(v.Source, origin));
        var gap = ReadCertifiedNetworkGrid(u.Compatible, localU, localV, network, tolerance, contacts);
        if (gap is not null)
        {
            if (assignedSites is not null)
                throw gap;
            return RefitCertifiedGordon(u, v, network, gap, origin, crossingTolerance, tolerance, cancellationToken,
                orderU, orderV);
        }

        var surface = FitPreparedGordon(u.Compatible, v.Compatible, network.U, network.V, contacts, new());
        if (conditions is not null)
            surface = FitCrossedBoundaryConditions(surface, u.Compatible, v.Compatible, network, conditions, tolerance, cancellationToken);
        var bound = BoundNetworkIsocurves(surface, localU, localV, network, origin, cancellationToken);
        if (bound > tolerance)
            throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance, deviationBound: bound);
        return new(surface, bound, [.. network.U], [.. network.V], false);
    }

    private static CertifiedNetworkFamily PrepareCertifiedNetworkFamily(ReadOnlySpan<BSplineCurve> curves, string name, CancellationToken token)
    {
        if (curves.Length is < 2 or > 64)
            throw new ArgumentException("A Gordon family requires two to 64 curves.", name);
        var source = new BSplineCurve[curves.Length];
        for (var i = 0; i < source.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var curve = curves[i] ?? throw new ArgumentException("Every network curve must be non-null.", name);
            if (curve.Degree > 17)
                throw new ArgumentException("The network degree exceeds the supported certificate degree.", name);
            if (!curve.Weights.IsEmpty && curve.Weights.IndexOfAnyExcept(curve.Weights[0]) >= 0)
                throw new NotSupportedException("A certified Gordon network requires polynomial curves.");
            source[i] = curve.Weights.IsEmpty ? curve : BSplineCurve.CreateUnclamped(curve.Degree, curve.ControlPoints, curve.Knots);
        }
        var compatible = BSplineCurve.MakeCompatible(source, knotTolerance: 0);
        for (var i = 0; i < source.Length; i++)
            source[i] = source[i].Reparameterize(new(compatible[i].DomainStart, compatible[i].DomainEnd));
        return new(source, compatible);
    }

    private static CertifiedNetworkSites ReadCertifiedCrossings(BSplineCurve[] u, BSplineCurve[] v, double tolerance, CancellationToken token)
    {
        var uSites = new double[v.Length];
        var vSites = new double[u.Length];
        var uCross = new double[u.Length][];
        var vCross = new double[v.Length][];
        for (var j = 0; j < v.Length; j++)
            vCross[j] = new double[u.Length];
        for (var i = 0; i < u.Length; i++)
        {
            uCross[i] = new double[v.Length];
            for (var j = 0; j < v.Length; j++)
            {
                token.ThrowIfCancellationRequested();
                if (ReferenceEquals(u[i], v[j]))
                    throw new GordonNetworkException(GordonNetworkFailure.CrossingCount, i, j, 0);
                var crossings = u[i].IntersectCurve(v[j], tolerance);
                if (crossings.Points.Length != 1 || crossings.LinearOverlaps.Length != 0 || crossings.CurvedOverlaps.Length != 0)
                    throw new GordonNetworkException(GordonNetworkFailure.CrossingCount, i, j, crossings.Points.Length);
                var hit = crossings.Points[0];
                uCross[i][j] = hit.FirstParameter;
                vCross[j][i] = hit.SecondParameter;
                uSites[j] += hit.FirstParameter / u.Length;
                vSites[i] += hit.SecondParameter / v.Length;
            }
        }
        RequireNetworkOrder(uSites);
        RequireNetworkOrder(vSites);
        (uSites[0], uSites[^1]) = (u[0].DomainStart, u[0].DomainEnd);
        (vSites[0], vSites[^1]) = (v[0].DomainStart, v[0].DomainEnd);
        RequireNetworkOrder(uSites);
        RequireNetworkOrder(vSites);
        return new(uSites, vSites, uCross, vCross);
    }

    private static void RequireNetworkOrder(ReadOnlySpan<double> sites)
    {
        for (var i = 1; i < sites.Length; i++)
            if (!(sites[i - 1] < sites[i]))
                throw new GordonNetworkException(GordonNetworkFailure.CrossingOrder);
    }

    private static BSplineCurve[] LocalNetworkCurves(BSplineCurve[] curves, Point3d origin) =>
        Array.ConvertAll(curves, curve =>
        {
            var local = BSplineCurve.CreateUnclamped(curve.Degree, MoveNetworkControls(curve.ControlPoints, origin), curve.Knots);
            return local.Extract(new(local.DomainStart, local.DomainEnd));
        });

    private static Point3d[] MoveNetworkControls(ReadOnlySpan<Point3d> points, Point3d origin)
    {
        var local = new Point3d[points.Length];
        for (var i = 0; i < local.Length; i++)
        {
            local[i] = points[i].OffsetFrom(origin).AsPoint();
            if (!local[i].IsFinite)
                throw new ArithmeticException("The local Gordon control coordinates exceed the finite range.");
        }
        return local;
    }

    private static GordonNetworkException? ReadCertifiedNetworkGrid(BSplineCurve[] fitU, BSplineCurve[] localU,
        BSplineCurve[] localV, CertifiedNetworkSites sites, double tolerance, Point3d[] grid)
    {
        var size = NetworkControlSize(localU, localV);
        var move = 4 * CertifiedGeometry.Gamma(1) * size;
        Span<double> u = stackalloc double[1];
        Span<double> v = stackalloc double[1];
        Span<Point3d> witness = stackalloc Point3d[1];
        for (var i = 0; i < fitU.Length; i++)
        {
            v[0] = sites.V[i];
            for (var j = 0; j < localV.Length; j++)
            {
                u[0] = sites.U[j];
                witness[0] = localU[i].Evaluate(u[0], SplineKnotSide.Left);
                var gap = Math.BitIncrement((localU[i].GetCertifiedInterpolationBound(u, witness) +
                    localV[j].GetCertifiedInterpolationBound(v, witness) + move) * (1 + CertifiedGeometry.Gamma(2)));
                if (gap > tolerance)
                    return new(GordonNetworkFailure.CrossingGap, i, j, deviationBound: gap);
                grid[j * fitU.Length + i] = fitU[i].Evaluate(u[0], SplineKnotSide.Left);
            }
        }
        return null;
    }

    private static double NetworkControlSize(BSplineCurve[] u, BSplineCurve[] v)
    {
        var size = 0d;
        foreach (var curve in u.Concat(v))
            foreach (var point in curve.ControlPoints)
                size = Math.Max(size, point.MaximumMagnitude);
        return size;
    }

    private static double BoundNetworkIsocurves(BSplineSurface result, BSplineCurve[] u, BSplineCurve[] v,
        CertifiedNetworkSites sites, Point3d origin, CancellationToken token)
    {
        var local = new BSplineSurface(result.DegreeU, result.DegreeV, MoveNetworkControls(result.ControlPoints, origin), result.KnotsU, result.KnotsV);
        var size = NetworkControlSize(u, v);
        foreach (var point in local.ControlPoints)
            size = Math.Max(size, point.MaximumMagnitude);
        return Math.Max(BoundFamily(u, sites.V, constantU: false), BoundFamily(v, sites.U, constantU: true));

        double BoundFamily(BSplineCurve[] family, double[] cross, bool constantU)
        {
            var degree = constantU ? local.DegreeU : local.DegreeV;
            var rounding = 4 * (CertifiedGeometry.Gamma(12 * (degree + 1)) + CertifiedGeometry.Gamma(1)) * size
                + (48d * (degree + 1) + 4) * double.Epsilon;
            var bound = 0d;
            for (var i = 0; i < family.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var iso = constantU ? local.CreateIsoCurveAtU(cross[i]) : local.CreateIsoCurveAtV(cross[i]);
                var gap = iso.GetCertifiedDeviationBound(family[i]);
                bound = Math.Max(bound, Math.BitIncrement((gap + rounding) * (1 + CertifiedGeometry.Gamma(3))));
            }
            if (!double.IsFinite(bound))
                throw new ArithmeticException("The network certificate exceeds the finite coordinate range.");
            return bound;
        }
    }

    private sealed record CertifiedNetworkFamily(BSplineCurve[] Source, BSplineCurve[] Compatible);
    private sealed record CertifiedNetworkSites(double[] U, double[] V, double[][] CrossU, double[][] CrossV);
}
