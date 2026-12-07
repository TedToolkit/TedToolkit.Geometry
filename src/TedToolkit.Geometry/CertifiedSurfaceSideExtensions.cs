// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the in-turn extension in surface/extend/sides.rs and the cylindrical cap in surface/extend/analytic.rs.

namespace TedToolkit.Geometry;

/// <summary>Describes what a successful multi-side extension did at a boundary.</summary>
public enum CertifiedSideExtensionStatus
{
    /// <summary>The side was omitted from the request.</summary>
    NotAsked,

    /// <summary>The side was extended by the requested distance.</summary>
    Extended,

    /// <summary>The source closes along the axis across this side.</summary>
    Closed,

    /// <summary>The source boundary could not be proved larger than a point.</summary>
    Collapsed,

    /// <summary>The plane has no bound at this side.</summary>
    Unbounded,

    /// <summary>The side would extend the sweep of a surface of revolution.</summary>
    AroundAxis,

    /// <summary>The side was extended to its geometric limit.</summary>
    UpToLimit,

    /// <summary>The requested distance was below the side's parameter resolution.</summary>
    Unchanged,
}

/// <summary>A side of a surface and its final extension evidence.</summary>
/// <param name="Side">The original side.</param>
/// <param name="Status">The action on that side.</param>
/// <param name="Length">The length certificate for a side that grew.</param>
public readonly record struct CertifiedSideExtension(SurfaceBoundarySides Side, CertifiedSideExtensionStatus Status,
    SurfaceSideLength? Length = null);

/// <summary>A failed multi-side extension, with the first refusal and an optional shorter distance.</summary>
/// <param name="Side">The side on which the extension stopped.</param>
/// <param name="Status">The reason the side refused the request.</param>
/// <param name="WorkableDistance">A shorter distance, when available. A generic spline solve can verify it across all
/// requested sides. A specialized geometric refusal can name a limit on the reported side.</param>
public readonly record struct CertifiedSideExtensionFailure(SurfaceBoundarySides Side, CertifiedSurfaceExtensionStatus Status,
    double? WorkableDistance);

/// <summary>A multi-side extension and its retained domains and evidence.</summary>
public sealed class CertifiedSurfaceSidesExtension
{
    internal CertifiedSurfaceSidesExtension(ISurface3d surface, Bounds2d domain, Bounds2d sourceDomain,
        CertifiedSideExtension[] sides, double sourceError = 0, double constructionError = 0,
        SurfaceSplineForm? sourceSplineForm = null, bool lengthMeasuredOnBasis = false,
        CertifiedSideExtensionFailure? failure = null)
    {
        Surface = surface;
        Domain = domain;
        SourceDomain = sourceDomain;
        Sides = Array.AsReadOnly(sides);
        MaximumSourceError = sourceError;
        MaximumConstructionError = constructionError;
        SourceSplineForm = sourceSplineForm;
        LengthMeasuredOnBasis = lengthMeasuredOnBasis;
        Failure = failure;
    }

    /// <summary>Gets the result surface, or the original when any side is refused.</summary>
    public ISurface3d Surface { get; }

    /// <summary>Gets the final rectangle in the result chart.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets the source rectangle in the result chart.</summary>
    public Bounds2d SourceDomain { get; }

    /// <summary>Gets the final results in minimum U, maximum U, minimum V, maximum V order, empty on refusal.</summary>
    public IReadOnlyList<CertifiedSideExtension> Sides { get; }

    /// <summary>Gets the sum of the certified changes to the source net over the original rectangle.</summary>
    public double MaximumSourceError { get; }

    /// <summary>Gets the largest construction error bound among the appended sides.</summary>
    public double MaximumConstructionError { get; }

    /// <summary>Gets the analytic-to-spline parameter map when the support changed charts.</summary>
    public SurfaceSplineForm? SourceSplineForm { get; }

    /// <summary>Gets whether the length and error bounds were measured on the basis of an offset.</summary>
    public bool LengthMeasuredOnBasis { get; }

    /// <summary>Gets the refusal, if any.</summary>
    public CertifiedSideExtensionFailure? Failure { get; }
}

public static partial class CertifiedSurfaceExtensions
{
    private const int MaximumMultiSideRetries = 60;

    /// <summary>Extends the selected sides serially in the fixed order of their parameter axes.</summary>
    /// <param name="surface">The spline, analytic, placed revolution or procedural blend support, optionally offset.</param>
    /// <param name="domain">The source rectangle in the support chart, with analytic angles in radians.</param>
    /// <param name="distance">The finite positive length to add across each requested side.</param>
    /// <param name="sides">The requested side mask.</param>
    /// <param name="continuation">The spline continuation mode. Radial analytic supports and procedural blend sections
    /// continue naturally in their spline charts.</param>
    /// <param name="keepPlaneAsSpline">Whether to return a bilinear support in the same UV coordinates for a bounded plane.</param>
    /// <param name="cancellationToken">Cancels processing between side solves.</param>
    /// <returns>The extended support and per-side evidence, or the original surface and a refusal.</returns>
    /// <remarks>Closed, collapsed and unbounded sides are left in place. Spline distances are checked at the
    /// source rectangle's transverse midpoint after the last extension.</remarks>
    /// <exception cref="ArgumentNullException">The input surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, mask, continuation, or rectangle is invalid.</exception>
    /// <exception cref="ArgumentException">A source spline side is interior to its active rectangle.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static CertifiedSurfaceSidesExtension ExtendBoundariesByCertifiedDistance(this ISurface3d surface,
        Bounds2d domain, double distance, SurfaceBoundarySides sides = SurfaceBoundarySides.All,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, bool keepPlaneAsSpline = false,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if ((sides & ~SurfaceBoundarySides.All) != 0)
            throw new ArgumentOutOfRangeException(nameof(sides));
        if (continuation is < CertifiedSurfaceContinuation.Natural or > CertifiedSurfaceContinuation.Curvature)
            throw new ArgumentOutOfRangeException(nameof(continuation));
        var carrier = surface;
        var offsets = new List<double>();
        while (carrier is OffsetSurface3d offset)
        {
            offsets.Add(offset.Distance);
            carrier = offset.Basis;
        }
        if (!(domain.Width > 0 && domain.Height > 0) ||
            (carrier is not PlanarSurface3d && !(domain.IsBounded && double.IsFinite(domain.MaximumLength))))
            throw new ArgumentOutOfRangeException(nameof(domain));
        ValidateAnalyticDomain(carrier, domain);

        if (carrier is BallPatchSurface3d ball &&
            ExtendBallPatch(surface, ball, domain, distance, sides, offsets, cancellationToken) is { } continuedBall)
            return continuedBall;

        var periodic = carrier as PeriodicSplineSurface3d;
        var original = periodic?.Spline ?? (carrier is BallPatchSurface3d patch ? patch.Spline : carrier);
        var classification = original is ProceduralBlendSurface3d blendForClassification ? blendForClassification.NurbsForm : original;
        var states = ClassifySourceSides(classification, periodic, domain, sides);
        if (!states.Any(static side => side.Status == CertifiedSideExtensionStatus.Extended))
            return new(surface, domain, domain, states);

        var mode = continuation;
        var face = domain;
        SurfaceSplineForm? form = null;
        var radial = RadialContinuation.From(original);
        if (radial is not null)
        {
            form = SurfaceSplineForm.CreateOnOwnArcs(GetAnalyticSplineLabel(original)!, domain);
            mode = CertifiedSurfaceContinuation.Natural;
        }
        else if (original is PlacedRevolutionSurface3d revolution)
            form = SurfaceSplineForm.Create(new RevolutionFaceLabel(revolution), domain);

        ISurface3d supported = original;
        if (form is not null)
        {
            face = form.ModeledDomain;
            supported = radial is null || face == ReadSplineDomain(form.Spline) ? form.Spline : form.Spline.Extract(face);
        }
        var result = Run(distance);
        if (result.Failure is not { } failed || failed.Status != CertifiedSurfaceExtensionStatus.DistanceNotCertified)
            return result;
        var retry = failed.WorkableDistance ?? distance * .5;
        double? workable = null;
        for (var attempt = 0; attempt < MaximumMultiSideRetries && retry > 0 && retry < distance; attempt++)
        {
            var checkedResult = Run(retry);
            if (checkedResult.Failure is null)
            {
                if (checkedResult.Sides.Any(static side =>
                    side.Status is CertifiedSideExtensionStatus.Extended or CertifiedSideExtensionStatus.UpToLimit))
                    workable = retry;
                break;
            }
            var shorter = checkedResult.Failure.Value.WorkableDistance;
            retry = shorter is > 0 && shorter < retry ? shorter.Value : retry * .5;
        }
        return Refused(failed.Side, failed.Status, workable);

        CertifiedSurfaceSidesExtension Run(double ask)
        {
            var current = supported;
            var grown = face;
            var report = (CertifiedSideExtension[])states.Clone();
            var sourceError = (RoundedInterval)0d;
            var extensionError = 0d;
            var changed = false;
            for (var i = 0; i < report.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (report[i].Status != CertifiedSideExtensionStatus.Extended)
                    continue;
                var side = report[i].Side;
                var alongU = IsUSide(side);
                var low = IsLowSide(side);
                var measured = alongU ? new Bounds2d(grown.U, face.V) : new Bounds2d(face.U, grown.V);
                var span = ask;
                CertifiedSurfaceBoundaryExtension step;
                try
                {
                    if (radial is { } layout && form is not null)
                        span = Math.Min(ask, layout.GetLimit(original, form, domain, measured, alongU, low));
                    if (!(span > 0))
                    {
                        report[i] = new(side, CertifiedSideExtensionStatus.Unchanged);
                        continue;
                    }
                    step = current switch
                    {
                        BSplineSurface spline => ExtendSpline(spline, grown, measured, side, alongU, low, mode, span),
                        PlanarSurface3d plane => ExtendAnalytic(plane, grown, measured, side, alongU, low, mode, span),
                        ProceduralBlendSurface3d blend => ExtendBlend(blend, grown, measured, side, alongU, low, span),
                        _ => new(CertifiedSurfaceExtensionStatus.UnsupportedSurface, null, grown, grown),
                    };
                    if (step.Status == CertifiedSurfaceExtensionStatus.Extended && radial is { } support &&
                        step.Surface is BSplineSurface continued)
                    {
                        if (support.Reconstruct(continued, alongU, low) is not { } fit)
                            return Refused(side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
                        var error = ((RoundedInterval)step.MaximumConstructionError).TightAdd(fit.ConstructionError).High;
                        if (!(error <= span * RelativeAnalyticRoundingLimit))
                            return Refused(side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
                        step = step with
                        {
                            Surface = fit.Surface,
                            MaximumConstructionError = error,
                            MaximumSourceError = ((RoundedInterval)step.MaximumSourceError).TightAdd(fit.SourceError).High,
                        };
                    }
                }
                catch (ArithmeticException)
                {
                    return Refused(side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
                }
                if (step.Status == CertifiedSurfaceExtensionStatus.BelowParameterResolution)
                {
                    report[i] = new(side, CertifiedSideExtensionStatus.Unchanged);
                    continue;
                }
                if (step.Status != CertifiedSurfaceExtensionStatus.Extended)
                    return Refused(side, step.Status, step.WorkableDistance);
                current = step.Surface!;
                grown = step.Domain;
                sourceError = sourceError.TightAdd(step.MaximumSourceError);
                extensionError = Math.Max(extensionError, step.MaximumConstructionError);
                report[i] = new(side, span < ask ? CertifiedSideExtensionStatus.UpToLimit : CertifiedSideExtensionStatus.Extended,
                    step.Length);
                changed = true;
            }

            if (keepPlaneAsSpline && current is PlanarSurface3d planar && grown.IsBounded && double.IsFinite(grown.MaximumLength))
            {
                var (spline, error) = CreatePlanarContinuationForm(planar, grown);
                current = spline;
                sourceError = sourceError.TightAdd(error);
                if (changed)
                    extensionError = Math.Max(extensionError, error);
                changed = true;
            }
            if (current is BSplineSurface final)
            {
                if (changed && radial is not null && !final.LiesOnAnalyticSupport(original))
                    return Refused(report.First(static x => x.Length is not null).Side,
                        CertifiedSurfaceExtensionStatus.DistanceNotCertified);
                for (var i = 0; i < report.Length; i++)
                {
                    var candidate = report[i];
                    if (candidate.Length is not { } before)
                        continue;
                    SurfaceSideLength length;
                    try
                    {
                        length = final.GetLengthAcrossSide(candidate.Side, face, RelativeAnalyticLengthStop * .5);
                    }
                    catch (ArithmeticException)
                    {
                        return Refused(candidate.Side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
                    }
                    var expected = candidate.Status == CertifiedSideExtensionStatus.UpToLimit
                        ? double.Lerp(before.Lower, before.Upper, .5)
                        : ask;
                    if (!length.Converged || length.Lower < expected -
                            Math.Max(RelativeAnalyticLengthStop * expected, length.Truncation + length.Rounding) ||
                        radial is not null && length.Upper > expected +
                            Math.Max(RelativeAnalyticLengthStop * expected, length.Truncation + length.Rounding))
                        return Refused(candidate.Side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
                    report[i] = candidate with { Length = length };
                }
            }
            if (form is not null)
                changed = true;
            if (!changed)
                return new(surface, domain, domain, report);
            if (periodic is not null && current is BSplineSurface periodicSpline)
                current = new PeriodicSplineSurface3d(periodicSpline).WithPeriodicAxes(periodic.IsPeriodicU, periodic.IsPeriodicV)
                    .WithBoundaryContinuation(periodic.ContinuesOpenAxes);
            for (var i = offsets.Count - 1; i >= 0; i--)
                current = new OffsetSurface3d(current, offsets[i]);
            return new(current, grown, face, report, sourceError.High, extensionError, form, offsets.Count > 0);
        }

        CertifiedSurfaceSidesExtension Refused(SurfaceBoundarySides side, CertifiedSurfaceExtensionStatus status,
            double? named = null) => new(surface, domain, domain, [], failure: new(side, status, named));
    }

    private static CertifiedSideExtension[] ClassifySourceSides(ISurface3d surface, PeriodicSplineSurface3d? periodic,
        Bounds2d domain, SurfaceBoundarySides requested)
    {
        SurfaceBoundarySides[] order = [SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU,
            SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV];
        var states = new CertifiedSideExtension[order.Length];
        for (var i = 0; i < order.Length; i++)
        {
            var side = order[i];
            var alongU = IsUSide(side);
            var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
            var range = alongU ? domain.U : domain.V;
            var parameter = IsLowSide(side) ? range.Min : range.Max;
            var state = CertifiedSideExtensionStatus.Extended;
            if ((requested & side) == 0)
                state = CertifiedSideExtensionStatus.NotAsked;
            else if (surface is PlanarSurface3d && (ParameterInterval.IsUnbounded(parameter) || double.IsInfinity(parameter)))
                state = CertifiedSideExtensionStatus.Unbounded;
            else if (IsClosed(surface, periodic, axis, alongU, domain))
                state = CertifiedSideExtensionStatus.Closed;
            else if (surface is BSplineSurface spline && spline.GetSideDiameter(side, domain).Lower <= 0 ||
                     !alongU && GetAnalyticScale(surface, alongU: true, parameter) is { Low: <= 0 })
                state = CertifiedSideExtensionStatus.Collapsed;
            else if (surface is PlacedRevolutionSurface3d revolution && alongU != revolution.ProfileParameterFirst)
                state = CertifiedSideExtensionStatus.AroundAxis;
            states[i] = new(side, state);
        }
        return states;
    }

    private static bool IsClosed(ISurface3d surface, PeriodicSplineSurface3d? periodic, SurfaceParameterAxis axis,
        bool alongU, Bounds2d domain)
    {
        var length = alongU ? domain.Width : domain.Height;
        if (periodic is not null && (alongU ? periodic.IsPeriodicU : periodic.IsPeriodicV) &&
            length >= (alongU ? periodic.DomainU.Length : periodic.DomainV.Length))
            return true;
        if (surface is PlacedRevolutionSurface3d revolution)
        {
            double? period = alongU != revolution.ProfileParameterFirst ? Math.Tau : revolution.ProfilePeriod;
            return period is { } turn && length >= turn * (1 - ParameterRoundoff);
        }
        return GetAnalyticLimit(surface, alongU) == AnalyticLimit.Turn && length >= Math.Tau * (1 - ParameterRoundoff) ||
            surface is BSplineSurface spline && spline.IsClosed(axis, domain);
    }

    private static bool IsUSide(SurfaceBoundarySides side) => side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;

    private static bool IsLowSide(SurfaceBoundarySides side) => side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;

    private static (BSplineSurface Spline, double Error) CreatePlanarContinuationForm(PlanarSurface3d plane, Bounds2d domain)
    {
        var (a, b) = (domain.Min, domain.Max);
        var points = new Point3d[4];
        var error = 0d;
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        var i = 0;
        foreach (var x in new[] { a.X, b.X })
        foreach (var y in new[] { a.Y, b.Y })
        {
            var point = plane.Evaluate(x, y);
            points[i++] = point;
            var enclosure = origin + u * x + v * y;
            error = Math.Max(error, (enclosure - new RoundedVector3d(point)).Length().High);
        }
        // Affine interpolation keeps the maximum corner error over the whole rectangle.
        return (new BSplineSurface(1, 1, points, [a.X, a.X, b.X, b.X], [a.Y, a.Y, b.Y, b.Y]), error);
    }
}
