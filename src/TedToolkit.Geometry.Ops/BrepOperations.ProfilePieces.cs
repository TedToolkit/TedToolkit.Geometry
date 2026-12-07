using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Joins portable clamped Bézier pieces into one spline for use as a sweep profile curve.</summary>
    /// <param name="pieces">The consecutive pieces in their traversal order.</param>
    /// <returns>The portable spline with the piece speeds matched at the joints.</returns>
    /// <seealso cref="BSplineCurve.JoinProfilePieces"/>
    public static CurveRecord JoinProfilePieces(ReadOnlySpan<SplineCurveRecord> pieces)
    {
        var curves = new BSplineCurve[pieces.Length];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = (BSplineCurve)CurveConverter.ToKernel(pieces[i]);
        return CurveConverter.ToRecord(BSplineCurve.JoinProfilePieces(curves));
    }
}
