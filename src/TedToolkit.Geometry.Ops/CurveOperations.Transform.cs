using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Applies a world-axis scale followed by a rigid placement to a portable standalone curve.</summary>
    /// <param name="curve">The source curve record.</param>
    /// <inheritdoc cref="GeometryTransforms.TransformCurve" path="/param[not(@name='curve')]|/exception"/>
    /// <returns>The transformed curve in its original parameterization.</returns>
    public static CurveRecord Transform(CurveRecord curve, Frame3d placement, Vector3d? scale = null, Point3d? scaleCenter = null) =>
        CurveConverter.ToRecord(GeometryTransforms.TransformCurve(CurveConverter.ToKernel(curve), placement, scale, scaleCenter));
}
