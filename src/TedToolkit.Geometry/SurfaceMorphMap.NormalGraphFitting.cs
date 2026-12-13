// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

namespace TedToolkit.Geometry;

public sealed partial class SurfaceMorphMap
{
    internal static bool TryReadPositiveControlHull(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights, out Bounds3d hull)
    {
        hull = Bounds3d.Empty;
        if (controls.IsEmpty || (!weights.IsEmpty && weights.Length != controls.Length))
            return false;
        foreach (var weight in weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        foreach (var point in controls)
        {
            if (!point.IsFinite)
                return false;
            hull = hull.Include(point);
        }
        return true;
    }

    private NormalGraph.Fit? PrepareNormalGraphFit(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights) =>
        TryReadNormalGraph(out var graph) && TryReadPositiveControlHull(controls, weights, out var hull) &&
        graph.TryPrepareFit(hull, out var fit) ? fit : null;

    private bool TryEncloseFitCenter(RoundedVector3d source, NormalGraph.Fit? graphFit, out RoundedVector3d mapped)
    {
        if (graphFit is not null)
            return graphFit.TryEnclosePosition(source, out mapped);
        mapped = default;
        if (!TryEncloseMappedBounds(ToBounds(source), out var bounds))
            return false;
        mapped = ReadBox(bounds);
        return true;
    }

    private (RoundedVector3d? Position, SurfaceMorphJacobianBounds? Jacobian) EncloseFitCell(RoundedVector3d source, NormalGraph.Fit? graphFit)
    {
        if (graphFit is not null)
        {
            if (graphFit.TryEnclosePositionAndJacobian(source, out var position, out var derivative))
                return (position, derivative);
            return (graphFit.TryEnclosePosition(source, out position) ? position : null, null);
        }

        var box = ToBounds(source);
        SurfaceMorphJacobianBounds? jacobian = TryEncloseJacobian(box, out var enclosed) ? enclosed : null;
        return (TryEncloseMappedBounds(box, out var bounds) ? ReadBox(bounds) : null, jacobian);
    }

    // A boundary station may round outside the source chart. Use the midpoint of the mapped
    // interval for the interpolation proposal. The fit itself still needs a whole-cell bound.
    private static bool TryReadGraphFitStation(NormalGraph.Fit fit, RoundedVector3d source, out Point3d point)
    {
        point = default;
        if (!fit.TryEnclosePosition(source, out var mapped))
            return false;
        point = new(Midpoint(mapped.X), Midpoint(mapped.Y), Midpoint(mapped.Z));
        return point.IsFinite;

        static double Midpoint(RoundedInterval bounds) => double.Lerp(bounds.Low, bounds.High, .5);
    }
}
