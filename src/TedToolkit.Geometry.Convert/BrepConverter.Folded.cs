using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Writes the parameter curve of a folded spline edge in a cylinder or cone chart.</summary>
    /// <param name="label">The cylinder or cone defining angle and height.</param>
    /// <param name="edge">The record containing the modeled spatial spline and interval.</param>
    /// <param name="curve">The UV spline in the modeled edge's parameters on success.</param>
    /// <returns>True when a septic Hermite curve lifts onto the edge at the checked parameters.</returns>
    /// <exception cref="ArgumentException">The label or edge record is invalid.</exception>
    public static bool TryRecoverFoldedParameterCurve(IBrepFaceLabel label, EdgeRecord edge,
        [NotNullWhen(true)] out UvCurveRecord? curve)
    {
        ArgumentNullException.ThrowIfNull(label);
        var use = ReadFoldedEdge(edge);
        curve = SurfaceParameterCurves.TryRecoverFoldedEdge(label, use, out var recovered)
            ? UvCurveConverter.ToRecord(recovered) : null;
        return curve is not null;
    }

    /// <summary>Writes a folded spline edge's parameter curve in the supplied quarter-arc form.</summary>
    /// <param name="form">The cylindrical or conical spline form used by the face.</param>
    /// <param name="edge">The record containing the modeled spatial spline and interval.</param>
    /// <param name="curve">The UV spline in the modeled edge's parameters on success.</param>
    /// <returns>True when the recovered curve lifts onto the edge at the checked parameters.</returns>
    /// <exception cref="ArgumentException">The form or edge record is invalid.</exception>
    public static bool TryRecoverFoldedParameterCurve(SurfaceSplineForm form, EdgeRecord edge,
        [NotNullWhen(true)] out UvCurveRecord? curve)
    {
        ArgumentNullException.ThrowIfNull(form);
        var use = ReadFoldedEdge(edge);
        curve = SurfaceParameterCurves.TryRecoverFoldedEdge(form, use, out var recovered)
            ? UvCurveConverter.ToRecord(recovered) : null;
        return curve is not null;
    }

    private static SurfaceBoundaryEdge ReadFoldedEdge(EdgeRecord edge)
    {
        ArgumentNullException.ThrowIfNull(edge);
        if (!(edge.Start < edge.End))
            throw new ArgumentException("The modeled edge interval must be increasing.", nameof(edge));
        var spatial = ReadEdge(edge);
        return new(spatial.Curve, spatial.Interval);
    }
}
