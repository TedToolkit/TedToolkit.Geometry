using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Creates a portable Bézier blend between the selected endpoints of two spatial curves.</summary>
    /// <param name="first">The first source curve record.</param>
    /// <param name="firstEnd">Its source endpoint and contact requirements.</param>
    /// <param name="last">The last source curve record.</param>
    /// <param name="lastEnd">Its source endpoint and contact requirements.</param>
    /// <param name="cancellationToken">Cancels preparation or construction.</param>
    /// <returns>A spline record on [0, 1] with the verified contacts.</returns>
    /// <inheritdoc cref="BSplineCurve.CreateBlend" path="/exception"/>
    public static SplineCurveRecord CreateBlend(CurveRecord first, CurveBlendEnd firstEnd, CurveRecord last, CurveBlendEnd lastEnd,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var blend = BSplineCurve.CreateBlend(CurveConverter.ToKernel(first), firstEnd, CurveConverter.ToKernel(last), lastEnd, cancellationToken);
        return (SplineCurveRecord)CurveConverter.ToRecord(blend.Curve);
    }
}
