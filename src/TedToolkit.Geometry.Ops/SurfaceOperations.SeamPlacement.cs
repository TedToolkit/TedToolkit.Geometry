using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Places an analytic surface record's seams in the gaps left by its spatial boundary.</summary>
    /// <param name="surface">The portable analytic surface.</param>
    /// <param name="loops">The directed spatial boundary loops, with the face on the left.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance.</param>
    /// <param name="seamPoint">The optional seam direction when the boundary covers a full turn.</param>
    /// <returns>The reparameterized surface record and the sweep and tube seam decisions in radians.</returns>
    /// <inheritdoc cref="SurfaceSeams.PlaceInWidestGap" path="/exception"/>
    public static (SurfaceRecord Surface, ClosedSurfaceSeam Sweep, ClosedSurfaceSeam? Tube) PlaceSeamInWidestGap(SurfaceRecord surface,
        IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops, double tolerance = 1e-7, Point3d? seamPoint = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var placement = SurfaceSeams.PlaceInWidestGap(SurfaceConverter.ToKernel(surface), loops, tolerance, seamPoint);
        return (SurfaceConverter.ToRecord(placement.Surface), placement.Sweep, placement.Tube);
    }
}
