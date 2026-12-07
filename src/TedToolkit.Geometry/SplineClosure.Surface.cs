// Follows closed in SolidCore's eval/uv.rs.

namespace TedToolkit.Geometry;

internal static partial class SplineClosure
{
    internal static (bool U, bool V) GetClosedAxes(BSplineSurface surface)
    {
        var countU = surface.ControlPointCountU;
        var countV = surface.ControlPointCountV;
        if (countU < 2 || countV < 2)
            return default;
        var u = HasClampedEnds(surface.DegreeU, surface.KnotsU, countU);
        var v = HasClampedEnds(surface.DegreeV, surface.KnotsV, countV);
        if (!u && !v)
            return default;

        var points = surface.ControlPoints;
        var weights = surface.Weights;
        var bounds = new Bounds3d(points[0]);
        foreach (var point in points[1..])
            bounds = bounds.Include(point);
        var extent = bounds.Size.Length;

        for (var j = 0; u && j < countV; j++)
        {
            var opposite = (countU - 1) * countV + j;
            u = EndsMatch(points[j], points[opposite], extent) &&
                (weights.IsEmpty || WeightsMatch(weights[j], weights[opposite]));
        }
        for (var i = 0; v && i < points.Length; i += countV)
        {
            var opposite = i + countV - 1;
            v = EndsMatch(points[i], points[opposite], extent) &&
                (weights.IsEmpty || WeightsMatch(weights[i], weights[opposite]));
        }
        return (u, v);
    }

    internal static (bool U, bool V) GetClosedAxes(HomogeneousBSplineSurface surface)
    {
        var countU = surface.KnotsU.Length - surface.DegreeU - 1;
        var countV = surface.KnotsV.Length - surface.DegreeV - 1;
        if (countU < 2 || countV < 2)
            return default;
        var u = HasClampedEnds(surface.DegreeU, surface.KnotsU, countU);
        var v = HasClampedEnds(surface.DegreeV, surface.KnotsV, countV);
        if (!u && !v)
            return default;

        var controls = surface.ControlPoints;
        if (!controls[0].TryGetCartesianPoint(out var first))
            return default;
        var bounds = new Bounds3d(first);
        foreach (var control in controls[1..])
        {
            if (!control.TryGetCartesianPoint(out var point))
                return default;
            bounds = bounds.Include(point);
        }
        var extent = bounds.Size.Length;

        for (var j = 0; u && j < countV; j++)
            u = ControlsMatch(controls[j], controls[(countU - 1) * countV + j], extent);
        for (var i = 0; v && i < controls.Length; i += countV)
            v = ControlsMatch(controls[i], controls[i + countV - 1], extent);
        return (u, v);
    }

    private static bool ControlsMatch(HomogeneousPoint3d first, HomogeneousPoint3d last, double extent) =>
        WeightsMatch(first.Weight, last.Weight) && first.TryGetCartesianPoint(out var p) &&
        last.TryGetCartesianPoint(out var q) && EndsMatch(p, q, extent);
}
