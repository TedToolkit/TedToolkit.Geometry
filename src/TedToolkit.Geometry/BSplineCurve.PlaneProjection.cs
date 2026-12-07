using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <inheritdoc cref="HomogeneousBSplineCurve.TryProjectOntoPlane"/>
    public bool TryProjectOntoPlane(PlaneProjection3d projection, [NotNullWhen(true)] out HomogeneousBSplineCurve? projected) =>
        HomogeneousBSplineCurve.TryProjectControlNet(projection, Degree, _knots, [], _controlPoints, _weights, out projected);
}
