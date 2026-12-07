namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Classifies a single isocurve over an optional parameter subrange.</summary>
    /// <param name="axis">The varying axis of the isocurve.</param>
    /// <param name="fixedParameter">The constant parameter on the other axis, in its active interval.</param>
    /// <param name="collapsed">Whether the isocurve is constant to rounding or can be bounded within the requested reach.</param>
    /// <param name="range">The finite numeric endpoints along the varying axis, clipped to its active interval. Null uses the entire interval.</param>
    /// <param name="reach">A finite nonnegative length in model coordinates. Zero tests for collapse to rounding.</param>
    /// <param name="fixedSide">The side of an interior knot on the constant axis.</param>
    /// <returns>True when the classifier can decide. An interval disjoint from the active domain or an indeterminate signed row returns false.</returns>
    /// <remarks>Only control points supporting spans that meet the interval's interior are considered. A point interval uses the adjoining span to its right, or to its left at the active end.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis, fixed parameter, range, reach, or knot side is invalid.</exception>
    public bool TryClassifyCollapsedIsocurve(SurfaceParameterAxis axis, double fixedParameter, out bool collapsed,
        ParameterInterval? range = null, double reach = 0, SplineKnotSide fixedSide = SplineKnotSide.Right) =>
        CertifiedSplinePartials.TryClassify(new CertifiedSplinePartials.Net(this), axis, fixedParameter, reach, fixedSide, range, out collapsed);

    /// <summary>Classifies the complete isocurves through a parameter pair.</summary>
    /// <param name="u">A parameter in the active U interval.</param>
    /// <param name="v">A parameter in the active V interval.</param>
    /// <param name="directions">The axes along which the isocurve is constant to rounding or stays within the requested reach.</param>
    /// <param name="reach">A finite nonnegative length in model coordinates. Zero tests for collapse to rounding.</param>
    /// <param name="sideU">The side of an interior U knot used to evaluate the constant-U isocurve.</param>
    /// <param name="sideV">The side of an interior V knot used to evaluate the constant-V isocurve.</param>
    /// <returns>True when both directions could be classified. For example, a signed isocurve with no finite hull may be indeterminate.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, reach, or knot side is invalid.</exception>
    public bool TryClassifyCollapsedIsocurves(double u, double v, out SurfaceSingularDirections directions, double reach = 0,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        var net = new CertifiedSplinePartials.Net(this);
        SplineDirectionalNormal.ValidateQuery(net, u, v, reach, sideU, sideV);
        return CertifiedSplinePartials.TryClassify(net, new(u, v), reach, sideU, sideV, out directions);
    }

    /// <summary>Evaluates the oriented unit normal along a direction in the surface parameters.</summary>
    /// <param name="u">A parameter in the active U interval.</param>
    /// <param name="v">A parameter in the active V interval.</param>
    /// <param name="direction">A nonzero finite approach direction in UV. Its components select the side of each interior knot.</param>
    /// <param name="normal">The unit normal oriented by the U partial crossed with the V partial, or zero on failure.</param>
    /// <param name="order">Zero at a regular point, or the order of the first resolvable cross product coefficient at a pole. Returns −1 on failure.</param>
    /// <param name="reach">A finite nonnegative length in model coordinates for classifying an approximately collapsed isocurve.</param>
    /// <returns>True if a normal can be resolved through order three.</returns>
    /// <remarks>Endpoints use the in-domain knot span. At a classified pole, the expansion treats all pure partials along its collapsed isocurve as zero.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or reach is invalid.</exception>
    public bool TryEvaluateNormalAlong(double u, double v, Vector2d direction, out Vector3d normal, out int order, double reach = 0)
    {
        var net = new CertifiedSplinePartials.Net(this);
        SplineDirectionalNormal.ValidateQuery(net, u, v, reach);
        return SplineDirectionalNormal.TryEvaluate(net, new(u, v), direction, reach, out normal, out order);
    }
}

public sealed partial class HomogeneousBSplineSurface
{
    /// <inheritdoc cref="BSplineSurface.TryClassifyCollapsedIsocurve"/>
    public bool TryClassifyCollapsedIsocurve(SurfaceParameterAxis axis, double fixedParameter, out bool collapsed,
        ParameterInterval? range = null, double reach = 0, SplineKnotSide fixedSide = SplineKnotSide.Right) =>
        CertifiedSplinePartials.TryClassify(new CertifiedSplinePartials.Net(this), axis, fixedParameter, reach, fixedSide, range, out collapsed);

    /// <inheritdoc cref="BSplineSurface.TryClassifyCollapsedIsocurves"/>
    public bool TryClassifyCollapsedIsocurves(double u, double v, out SurfaceSingularDirections directions, double reach = 0,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        var net = new CertifiedSplinePartials.Net(this);
        SplineDirectionalNormal.ValidateQuery(net, u, v, reach, sideU, sideV);
        return CertifiedSplinePartials.TryClassify(net, new(u, v), reach, sideU, sideV, out directions);
    }

    /// <inheritdoc cref="BSplineSurface.TryEvaluateNormalAlong"/>
    public bool TryEvaluateNormalAlong(double u, double v, Vector2d direction, out Vector3d normal, out int order, double reach = 0)
    {
        var net = new CertifiedSplinePartials.Net(this);
        SplineDirectionalNormal.ValidateQuery(net, u, v, reach);
        return SplineDirectionalNormal.TryEvaluate(net, new(u, v), direction, reach, out normal, out order);
    }
}
