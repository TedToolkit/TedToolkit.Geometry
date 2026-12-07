using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Creates a portable spline sheet trimmed by ordered spatial boundary records.</summary>
    /// <param name="surface">The spline support in its existing chart.</param>
    /// <param name="boundaries">The outer loop followed by the holes, in their traversal directions.</param>
    /// <param name="tolerance">The model distance for endpoint joins and UV lift recovery.</param>
    /// <param name="cancellationToken">Cancels conversion, trim recovery, and assembly.</param>
    /// <returns>A portable trimmed sheet.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateTrimmedSurfaceSheet" path="/exception"/>
    public static BrepRecord CreateTrimmedSurfaceSheet(SplineSurfaceRecord surface,
        ReadOnlySpan<ImmutableArray<CurveRecord>> boundaries, double tolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var support = (BSplineSurface)SurfaceConverter.ToKernel(surface);
        var loops = new ImmutableArray<ICurve3d>[boundaries.Length];
        for (var i = 0; i < boundaries.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            loops[i] = boundaries[i].IsDefault ? default : [.. boundaries[i].Select(CurveConverter.ToKernel)];
        }
        return BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateTrimmedSurfaceSheet(support, loops, tolerance, cancellationToken));
    }
}
