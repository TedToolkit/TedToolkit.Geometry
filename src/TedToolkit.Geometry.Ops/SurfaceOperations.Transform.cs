using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Applies a world-axis scale followed by a rigid placement to a portable standalone surface.</summary>
    /// <param name="surface">The source surface record.</param>
    /// <inheritdoc cref="GeometryTransforms.TransformSurface" path="/param[not(@name='surface')]|/exception"/>
    /// <returns>The transformed surface in its original representation.</returns>
    public static SurfaceRecord Transform(SurfaceRecord surface, Frame3d placement, Vector3d? scale = null, Point3d? scaleCenter = null) =>
        SurfaceConverter.ToRecord(GeometryTransforms.TransformSurface(SurfaceConverter.ToKernel(surface), placement, scale, scaleCenter));
}
