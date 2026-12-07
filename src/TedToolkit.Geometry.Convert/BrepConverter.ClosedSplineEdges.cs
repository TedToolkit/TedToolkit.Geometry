using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Moves a closed spatial spline's seam to support an edge across its original seam.</summary>
    /// <param name="edge">
    /// An edge on a spline or polyline. Its unwrapped interval starts in the source domain
    /// and can end past that domain's upper bound by up to one traversal from the start.
    /// </param>
    /// <returns>The edge with a curve supporting its modeled interval, or the original edge when the interval fits.</returns>
    /// <remarks>The modeled interval and endpoint indices are retained. Create the incident trims in that interval.</remarks>
    /// <exception cref="ArgumentNullException">The edge is null.</exception>
    /// <exception cref="ArgumentException">The modeled interval or attached curve label is invalid.</exception>
    /// <exception cref="InvalidOperationException">The curve's endpoints cannot form a closed seam.</exception>
    /// <exception cref="ArithmeticException">The rotated spline exceeds double precision.</exception>
    /// <exception cref="NotSupportedException">The spatial support is neither a spline nor a polyline.</exception>
    public static EdgeRecord WithClosedSplineEdgeForm(EdgeRecord edge)
    {
        ArgumentNullException.ThrowIfNull(edge);
        if (edge.Curve is not (SplineCurveRecord or HomogeneousSplineCurveRecord or PolylineRecord))
            throw new NotSupportedException("Moving a seam requires a spline or a polyline edge.");
        var curve = ReadCurve(edge.Curve);
        var a = curve.DomainStart;
        var b = curve.DomainEnd;
        if (!(a <= edge.Start && edge.Start < b && edge.Start < edge.End && double.IsFinite(edge.End)))
            throw new ArgumentException("The modeled interval must start in the domain and increase.", nameof(edge));
        if (edge.End <= b)
            return edge;
        var end = edge.Start + (b - a);
        if (!double.IsFinite(end) || edge.End > end)
            throw new ArgumentException("The modeled interval must fit within one traversal from the new seam.", nameof(edge));

        ICurve3d rotated = curve switch
        {
            BSplineCurve spline => spline.MoveSeam(edge.Start),
            HomogeneousBSplineCurve homogeneous => homogeneous.MoveSeam(edge.Start),
            Polyline3d polyline => polyline.MoveSeam(edge.Start),
            _ => throw new NotSupportedException("The modeled curve cannot move its seam."),
        };
        var label = edge.CurveLabel is { } definition ? ReadCurve(definition) : null;
        ValidateConicForm(rotated, label);
        return edge with { Curve = WriteCurve(rotated) };
    }
}
