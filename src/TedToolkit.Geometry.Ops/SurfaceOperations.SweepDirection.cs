using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Determines whether a linear sweep lies along the plane or axis described by a portable surface.</summary>
    /// <param name="surface">The portable surface to classify.</param>
    /// <param name="direction">The model-space direction of travel. Its length has no effect.</param>
    /// <returns>True for a sweep along the surface, false for other surfaces or directions, or null for an invalid direction.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool? RunsAlong(SurfaceRecord surface, Vector3d direction)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!direction.TryGetLengthAndDirection(out _, out _))
            return null;
        if (surface is not (PlanarSurfaceRecord or CylinderSurfaceRecord))
            return false;
        try
        {
            return SurfaceConverter.ToKernel(surface).RunsAlong(direction);
        }
        catch (ArgumentException)
        {
            // A malformed plane or cylinder axis supplies no surface direction to compare.
            return false;
        }
    }
}
