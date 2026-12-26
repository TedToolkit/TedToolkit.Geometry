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
        CancellationToken cancellationToken = default) =>
        CreateTrimmedSurfaceSheetWithVertexLoops(surface, boundaries, [], tolerance, cancellationToken);

    /// <summary>Creates a portable trimmed spline sheet with additional spatial vertex loops.</summary>
    /// <param name="surface">The spline support in its original chart.</param>
    /// <param name="boundaries">The outer loop followed by its holes, in traversal order.</param>
    /// <param name="loopPoints">The finite spatial points of the additional vertex loops.</param>
    /// <param name="tolerance">The model distance for joins, trim recovery and point-to-piece acceptance.</param>
    /// <param name="cancellationToken">Cancels conversion, trim recovery, crease partitioning and placement.</param>
    /// <returns>The portable sheet with its vertex loops assigned to occupied crease pieces.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops" path="/exception"/>
    public static BrepRecord CreateTrimmedSurfaceSheetWithVertexLoops(SplineSurfaceRecord surface,
        ReadOnlySpan<ImmutableArray<CurveRecord>> boundaries, ReadOnlySpan<Coordinate3> loopPoints,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var support = (BSplineSurface)SurfaceConverter.ToKernel(surface);
        var loops = new ImmutableArray<ICurve3d>[boundaries.Length];
        for (var i = 0; i < boundaries.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            loops[i] = boundaries[i].IsDefault ? default : [.. boundaries[i].Select(CurveConverter.ToKernel)];
        }
        var points = new Point3d[loopPoints.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(loopPoints[i].X, loopPoints[i].Y, loopPoints[i].Z);
        return BrepConverter.ToRecordWithRadialUses(
            BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops(support, loops, points, tolerance, cancellationToken));
    }

    /// <summary>Creates portable spline sheets from ordered UV trims, grouped by their outer loops.</summary>
    /// <param name="surface">The spline support in its authored chart.</param>
    /// <param name="boundaries">Counterclockwise outer UV loops and clockwise holes in traversal order.</param>
    /// <param name="loopPoints">Finite spatial points of additional vertex loops.</param>
    /// <param name="tolerance">The model distance for lifts, joins and placement.</param>
    /// <param name="cancellationToken">Cancels conversion, lifting, crease cutting and assembly.</param>
    /// <returns>The sheet faces in a portable record with edge uses in radial order.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateUvTrimmedSurfaceSheets" path="/exception"/>
    public static BrepRecord CreateUvTrimmedSurfaceSheets(SplineSurfaceRecord surface,
        ReadOnlySpan<ImmutableArray<UvCurveRecord>> boundaries, ReadOnlySpan<Coordinate3> loopPoints = default,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var support = (BSplineSurface)SurfaceConverter.ToKernel(surface);
        var loops = new ImmutableArray<ICurve2d>[boundaries.Length];
        for (var i = 0; i < boundaries.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            loops[i] = boundaries[i].IsDefault ? default : [.. boundaries[i].Select(UvCurveConverter.ToKernel)];
        }
        var points = new Point3d[loopPoints.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(loopPoints[i].X, loopPoints[i].Y, loopPoints[i].Z);
        return BrepConverter.ToRecordWithRadialUses(
            BrepPrimitives.CreateUvTrimmedSurfaceSheets(support, loops, points, tolerance, cancellationToken));
    }
}
