// Adapts IsNurbSurfaceSurfOfExtrusion in SolidCore's surface/surf_of_extrusion/p2.rs.
namespace TedToolkit.Geometry;

/// <summary>A recognized linear extrusion and the coordinate correspondence to its source spline.</summary>
public sealed class LinearExtrusionRecognition
{
    private readonly double _endWeightRatio;

    internal LinearExtrusionRecognition(LinearExtrusionSurface3d surface, Bounds2d domain, bool swapsAxes, double endWeightRatio)
    {
        Surface = surface;
        Domain = domain;
        SwapsAxes = swapsAxes;
        _endWeightRatio = endWeightRatio;
    }

    /// <summary>Gets the recovered surface, with the generator in U and the physical sweep in V.</summary>
    public LinearExtrusionSurface3d Surface { get; }

    /// <summary>Gets the original knot endpoints in profile and sweep order.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets whether the input spline stores the sweep first.</summary>
    public bool SwapsAxes { get; }

    /// <summary>Converts source spline coordinates to coordinates on the recovered extrusion.</summary>
    /// <param name="parameters">A point inside the source spline's active rectangle.</param>
    /// <returns>The profile parameter and the coordinate that varies linearly with translation.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The coordinates are outside the source rectangle.</exception>
    public Point2d ToExtrusionParameters(Point2d parameters)
    {
        var ordered = SwapsAxes ? new Point2d(parameters.Y, parameters.X) : parameters;
        if (!Domain.Contains(ordered))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        return new(ordered.X, MapSweep(ordered.Y, toExtrusion: true));
    }

    /// <summary>Converts recovered extrusion coordinates to the source spline's axis order and parameterization.</summary>
    /// <param name="parameters">A point inside <see cref="Domain"/>.</param>
    /// <returns>The corresponding source spline coordinates.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The coordinates are outside the extrusion rectangle.</exception>
    public Point2d ToSplineParameters(Point2d parameters)
    {
        if (!Domain.Contains(parameters))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        var v = MapSweep(parameters.Y, toExtrusion: false);
        return SwapsAxes ? new(v, parameters.X) : new(parameters.X, v);
    }

    private double MapSweep(double parameter, bool toExtrusion)
    {
        var range = Domain.V;
        if (_endWeightRatio == 1 || parameter == range.Min || parameter == range.Max)
            return parameter;
        var fraction = (parameter - range.Min) / range.Length;
        // Different scales on the two homogeneous end rows change the sweep speed.
        var end = toExtrusion ? fraction * _endWeightRatio : fraction;
        var start = toExtrusion ? 1 - fraction : (1 - fraction) * _endWeightRatio;
        return range.Evaluate(end / (start + end));
    }
}

public sealed partial class BSplineSurface
{
    /// <summary>Recognizes a constant translation between two spline control rows.</summary>
    /// <param name="recognition">The reconstructed extrusion and its parameter maps on success.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for deviations from the common translation.</param>
    /// <returns>Whether one axis has degree one and two controls, the other has higher degree, and the end rows
    /// differ by one nonzero translation with proportional weights.</returns>
    /// <remarks>The recovered generator is at sweep parameter zero. Its sweep endpoints retain the source knot
    /// coordinates. Different weight scales on the end rows are handled by a fractional-linear parameter map.
    /// With a positive tolerance, the recognition may approximate the source spline.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public bool TryRecognizeLinearExtrusion(
        [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out LinearExtrusionRecognition? recognition, double tolerance = 1e-9)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        recognition = null;
        var alongU = DegreeU == 1;
        if (alongU == (DegreeV == 1) || (alongU ? ControlPointCountU : ControlPointCountV) != 2)
            return false;

        var bounds = ActiveSurfaceBounds;
        var domain = alongU ? new Bounds2d(bounds.V, bounds.U) : bounds;
        if (!(double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            return false;

        var stride = alongU ? 1 : 2;
        var rowOffset = alongU ? ControlPointCountV : 1;
        var translation = _controlPoints[rowOffset].OffsetFrom(_controlPoints[0]);
        var rate = translation.Divide(domain.Height);
        if (!rate.IsFinite || rate == default)
            return false;
        var rational = _weights.Length != 0;
        var ratio = rational ? _weights[rowOffset] / _weights[0] : 1;
        if (!(ratio > 0 && double.IsFinite(ratio)))
            return false;

        var controls = new Point3d[_controlPoints.Length / 2];
        var weights = rational ? new double[controls.Length] : [];
        var shift = -domain.Min.Y;
        for (var i = 0; i < controls.Length; i++)
        {
            var a = i * stride;
            var b = a + rowOffset;
            var start = _controlPoints[a];
            if (!(_controlPoints[b].OffsetFrom(start).Subtract(translation).Length <= tolerance))
                return false;
            if (rational)
            {
                const double weightRoundoff = 16 * 2.220446049250313e-16;
                var relativeScale = (_weights[b] / _weights[a]) / ratio;
                if (!(Math.Abs(relativeScale - 1) <= weightRoundoff))
                    return false;
                weights[i] = _weights[a];
            }
            controls[i] = new(Math.FusedMultiplyAdd(shift, rate.X, start.X),
                Math.FusedMultiplyAdd(shift, rate.Y, start.Y), Math.FusedMultiplyAdd(shift, rate.Z, start.Z));
            if (!controls[i].IsFinite)
                return false;
        }

        var generator = BSplineCurve.CreateUnclamped(alongU ? DegreeV : DegreeU, controls, alongU ? KnotsV : KnotsU, weights);
        recognition = new(new(generator, rate), domain, alongU, ratio);
        return true;
    }
}
