using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>An analytic support in portable form and its sampled fit deviation, when fitted.</summary>
/// <param name="Support">The analytic surface in its own chart.</param>
/// <param name="MaximumSampleDeviation">The largest sampled gap, or null for an analytic or certified support.</param>
public sealed record AnalyticSupportMatch(SurfaceRecord Support, double? MaximumSampleDeviation)
{
    /// <summary>Whether the full support is analytic or has a whole-form certificate.</summary>
    public bool IsCertified => MaximumSampleDeviation is null;
}

public static partial class SurfaceOperations
{
    /// <summary>Recognizes an analytic support from a portable surface.</summary>
    /// <param name="surface">An analytic surface or Cartesian spline record.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for a sampled match.</param>
    /// <param name="recognition">The analytic support and its evidence on success.</param>
    /// <param name="cancellationToken">Cancels support fitting and sampling.</param>
    /// <returns>True for an analytic input, a certified spline support, or an accepted sampled fit.</returns>
    /// <inheritdoc cref="SurfaceConverter.ToKernel" path="/exception"/>
    /// <inheritdoc cref="BSplineSurface.TryRecognizeAnalyticSupport" path="/exception"/>
    public static bool TryRecognizeAnalyticSupport(SurfaceRecord surface, double tolerance,
        [NotNullWhen(true)] out AnalyticSupportMatch? recognition, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        recognition = null;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (surface is not (PlanarSurfaceRecord or CylinderSurfaceRecord or ConeSurfaceRecord or SphereSurfaceRecord or
            TorusSurfaceRecord or ToroidalSurfaceRecord or SplineSurfaceRecord))
            return false;
        if (SurfaceConverter.ToKernel(surface) is not BSplineSurface spline)
        {
            recognition = new(surface, null);
            return true;
        }
        if (!spline.TryRecognizeAnalyticSupport(tolerance, out var match, cancellationToken))
            return false;
        recognition = new(SurfaceConverter.ToRecord(match.Support), match.MaximumSampleDeviation);
        return true;
    }
}
