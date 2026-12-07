using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Creates a reusable point morph from portable base and target surfaces.</summary>
    /// <param name="baseSurface">The surface onto which source points project.</param>
    /// <param name="baseDomain">The finite base rectangle used for projection and normalization.</param>
    /// <param name="targetSurface">The surface to which normalized parameters map.</param>
    /// <param name="targetDomain">The finite target rectangle.</param>
    /// <param name="options">The projection, chart and blend options.</param>
    /// <returns>The map for spatial points.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentException">A record, chart, direction or option is invalid.</exception>
    public static SurfaceMorphMap CreateMorphMap(SurfaceRecord baseSurface, FaceDomainRecord baseDomain,
        SurfaceRecord targetSurface, FaceDomainRecord targetDomain, SurfaceMorphOptions? options = null) =>
        new(SurfaceConverter.ToKernel(baseSurface), new(baseDomain.UStart, baseDomain.VStart, baseDomain.UEnd, baseDomain.VEnd),
            SurfaceConverter.ToKernel(targetSurface), new(targetDomain.UStart, targetDomain.VStart, targetDomain.UEnd, targetDomain.VEnd),
            options);

    /// <summary>Refits a portable spatial spline through a surface morph with a certified model-space error.</summary>
    /// <param name="map">The prepared surface morph.</param>
    /// <param name="source">The polynomial or positive-weight rational source spline.</param>
    /// <param name="interval">The increasing interval to refit in source curve coordinates.</param>
    /// <param name="tolerance">The finite positive model-space error limit.</param>
    /// <param name="curve">The portable spline on the original interval on success.</param>
    /// <param name="deviationBound">The outward upper bound on the paired-parameter error on success.</param>
    /// <param name="cancellationToken">Cancels the fit and proof search.</param>
    /// <returns>True when the entire curve interval is certified within tolerance.</returns>
    /// <exception cref="ArgumentNullException">The map or source spline is null.</exception>
    /// <exception cref="ArgumentException">The source spline, interval, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRefitMorphedCurve(SurfaceMorphMap map, SplineCurveRecord source, TrimIntervalRecord interval,
        double tolerance, [NotNullWhen(true)] out SplineCurveRecord? curve, out double deviationBound,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(map);
        curve = null;
        var spline = (BSplineCurve)CurveConverter.ToKernel(source);
        if (!map.TryRefitCurve(spline, ParameterInterval.FromEndpoints(interval.Start, interval.End), tolerance,
                out var fitted, out deviationBound, cancellationToken))
            return false;
        curve = (SplineCurveRecord)CurveConverter.ToRecord(fitted);
        return true;
    }

    /// <summary>Refits a portable spline surface after mapping it through a surface morph.</summary>
    /// <param name="map">The prepared surface morph.</param>
    /// <param name="source">The polynomial or positive-weight rational source surface.</param>
    /// <param name="domain">The increasing rectangle to refit in source chart coordinates.</param>
    /// <param name="tolerance">The finite positive model-space error limit.</param>
    /// <param name="surface">The portable spline on the original rectangle on success.</param>
    /// <param name="deviationBound">The outward upper bound on the paired-UV error on success.</param>
    /// <param name="cancellationToken">Cancels the fit and proof search.</param>
    /// <returns>True when the entire chart is certified within tolerance.</returns>
    /// <exception cref="ArgumentNullException">The map or source surface is null.</exception>
    /// <exception cref="ArgumentException">The source surface, domain, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRefitMorphedSurface(SurfaceMorphMap map, SplineSurfaceRecord source, FaceDomainRecord domain,
        double tolerance, [NotNullWhen(true)] out SplineSurfaceRecord? surface, out double deviationBound,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(map);
        surface = null;
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(source);
        if (!map.TryRefitSurface(spline, new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd), tolerance,
                out var fitted, out deviationBound, cancellationToken))
            return false;
        surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(fitted);
        return true;
    }
}
