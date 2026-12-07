// Adapts solidcore-ops/src/curve_gap.rs using managed curve and B-rep records.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Bounds the maximum distance from a record curve to the support rectangle of a record face.</summary>
    /// <param name="record">The body supplying the face index.</param>
    /// <param name="face">The selected face.</param>
    /// <param name="curve">A Cartesian or homogeneous spline, circle, or ellipse record.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <param name="interval">A positive-length source interval. Circle and ellipse intervals use radians and span at most one turn.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels the query.</param>
    /// <returns>True when the curve has a supported form and the query certifies its gap bound.</returns>
    /// <remarks>For a circle or ellipse, the interval defines the rational spline arc whose gap is bounded.</remarks>
    public static bool TryBoundCurveToFaceGap(BrepRecord record, BrepFaceId face, CurveRecord curve, out double upperBound,
        ParameterInterval? interval = null, double resolution = 1e-7, double? sufficientBound = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(curve);
        cancellationToken.ThrowIfCancellationRequested();
        upperBound = default;
        var formRange = interval;
        ICurve3d? spline;
        if (curve is SplineCurveRecord or HomogeneousSplineCurveRecord)
            spline = CurveConverter.ToKernel(curve);
        else if (curve is CircleRecord or EllipseRecord)
        {
            var angle = interval ?? new(0, Math.Tau);
            if (!(angle.Length > 0 && angle.Length <= Math.Tau && double.IsFinite(angle.Min) && double.IsFinite(angle.Max)))
                return false;
            spline = curve switch
            {
                CircleRecord circle => CurveConverter.TryToCircularArc(circle, angle.Min, angle.Max, out var arc) ? arc.ToBSplineCurve() : null,
                EllipseRecord ellipse => CurveConverter.ToEllipticalSweepSpline(ellipse, angle.Min, angle.Max),
                _ => null,
            };
            formRange = null;
        }
        else
            return false;

        return spline is not null && BrepConverter.ToKernel(record).TryBoundCurveToFaceGap(face, spline, out upperBound,
            formRange, resolution, sufficientBound, cancellationToken);
    }

    /// <summary>Bounds the two-way gap between a record edge and the image of its face trim.</summary>
    /// <param name="record">The body supplying the face and loop.</param>
    /// <param name="face">The selected face.</param>
    /// <param name="loopIndex">The zero-based loop index on that face.</param>
    /// <param name="trimIndex">The zero-based trim index in the loop's natural direction.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative upper bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels the query.</param>
    /// <returns>True when both directions are bounded for the modeled edge and trim intervals.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face or either index is outside the record.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryBoundEdgeTrimImageGap(BrepRecord record, BrepFaceId face, int loopIndex, int trimIndex,
        out double upperBound, double resolution = 1e-7, double? sufficientBound = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepConverter.ToKernel(record);
        if ((uint)face.Index >= body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var loops = body.GetFace(face).Loops;
        if ((uint)loopIndex >= loops.Length)
            throw new ArgumentOutOfRangeException(nameof(loopIndex));
        return body.TryBoundEdgeTrimImageGap(face, loops[loopIndex], trimIndex, out upperBound,
            resolution, sufficientBound, cancellationToken);
    }
}
