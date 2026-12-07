using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Gives corresponding portable loft section curves one degree and one knot vector on [0, 1].</summary>
    /// <param name="curves">Clamped portable splines in section order.</param>
    /// <param name="cancellationToken">Cancels conversion and knot matching.</param>
    /// <returns>The compatible spline records in their original order.</returns>
    /// <seealso cref="BSplineCurve.UnifyLoftCurveColumn"/>
    public static SplineCurveRecord[] UnifyLoftCurveColumn(ReadOnlySpan<SplineCurveRecord> curves,
        CancellationToken cancellationToken = default)
    {
        var input = new BSplineCurve[curves.Length];
        for (var i = 0; i < input.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            input[i] = (BSplineCurve)CurveConverter.ToKernel(curves[i]);
        }
        var compatible = BSplineCurve.UnifyLoftCurveColumn(input, cancellationToken);
        return Array.ConvertAll(compatible, curve => (SplineCurveRecord)CurveConverter.ToRecord(curve));
    }
}
