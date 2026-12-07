using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Builds portable sheet faces by partitioning a spline at its continuity breaks and interior poles.</summary>
    /// <param name="surface">The spline record whose parameter chart the result retains.</param>
    /// <param name="continuity">The highest knot continuity at which to divide the surface.</param>
    /// <param name="modelTolerance">The positive model distance for identifying collapsed boundaries and sharing trims.</param>
    /// <param name="cancellationToken">Cancels conversion and construction of the sheet.</param>
    /// <returns>The portable sheet and its shared edge and vertex topology.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateSurfaceFaces" path="/exception"/>
    public static BrepRecord CreateSurfaceFaces(SplineSurfaceRecord surface, SurfaceContinuityLevel continuity = SurfaceContinuityLevel.G1,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceFaces((BSplineSurface)SurfaceConverter.ToKernel(surface),
            continuity, modelTolerance, cancellationToken));
    }
}
