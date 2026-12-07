// Adapts the positional case of boundary_surface in SolidCore's solidcore-ops/src/network.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Fits a portable surface through one or two families of boundary curves.</summary>
    /// <param name="curvesAlongU">Two to 32 directed sources along U, one transversal or conditioned edge, or empty to loft the V sources.</param>
    /// <param name="curvesAlongV">Two to 32 directed sources along V, one transversal or conditioned edge, or empty to loft the U sources.</param>
    /// <param name="crossingTolerance">The positive finite model distance allowed at an isolated crossing.</param>
    /// <param name="fitTolerance">The positive finite model distance allowed from the source curves to the surface.</param>
    /// <param name="cancellationToken">Cancels source preparation and surface fitting.</param>
    /// <returns>The spline surface record and the certified deviation from the curve sources.</returns>
    /// <inheritdoc cref="BSplineSurface.CreateBoundaryNetworkSurface" path="/exception"/>
    public static (SplineSurfaceRecord Surface, double DeviationBound) CreateBoundaryNetworkSurface(
        ReadOnlySpan<BoundaryNetworkCurveRecord> curvesAlongU, ReadOnlySpan<BoundaryNetworkCurveRecord> curvesAlongV,
        double crossingTolerance, double fitTolerance, CancellationToken cancellationToken = default)
    {
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(ConvertFamily(curvesAlongU, cancellationToken),
            ConvertFamily(curvesAlongV, cancellationToken), crossingTolerance, fitTolerance, cancellationToken);
        return ((SplineSurfaceRecord)SurfaceConverter.ToRecord(fit.Surface), fit.DeviationBound);
    }

    private static BoundaryNetworkCurve[] ConvertFamily(ReadOnlySpan<BoundaryNetworkCurveRecord> family, CancellationToken cancellationToken)
    {
        var result = new BoundaryNetworkCurve[family.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = BoundaryNetworkCurveConverter.ToKernel(family[i], cancellationToken);
        return result;
    }
}
