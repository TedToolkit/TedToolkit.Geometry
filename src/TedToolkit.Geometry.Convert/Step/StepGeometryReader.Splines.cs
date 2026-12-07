using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private BSplineCurve ReadSplineCurve(StepEntity entity, Vector2d? chartScale) =>
        BuildSplineCurve(entity.Id, ReadData(() => _geometryRecords.ReadSplineCurve(entity.Id, ParameterUnits(chartScale))));

    private static BSplineCurve BuildSplineCurve(ulong id, StepSplineCurveRecord spline)
    {
        try
        {
            return BSplineCurve.FromControlNet(spline.Degree, CoordinateConversion.Read(spline.ControlPoints),
                ExpandKnots(spline.Knots, spline.ControlPoints.Length, spline.Degree), spline.Weights.AsSpan());
        }
        catch (ArgumentException error)
        {
            throw new StepGeometryException(id, "The curve does not have a valid spline control net.", error);
        }
    }

    private ISurface3d ReadSplineSurface(StepEntity entity) =>
        BuildSplineSurface(entity.Id, ReadData(() => _geometryRecords.ReadSplineSurface(entity.Id)));

    private static ISurface3d BuildSplineSurface(ulong id, StepSplineSurfaceRecord spline)
    {
        var knotsU = ExpandKnots(spline.KnotsU, spline.CountU, spline.DegreeU);
        var knotsV = ExpandKnots(spline.KnotsV, spline.CountV, spline.DegreeV);
        var points = CoordinateConversion.Read(spline.ControlPoints);
        var weights = spline.Weights;
        try
        {
            if (HasInteriorBreak(knotsU, spline.DegreeU, spline.CountU) || HasInteriorBreak(knotsV, spline.DegreeV, spline.CountV))
            {
                // The homogeneous surface type supports interior position breaks on either axis.
                var controls = new HomogeneousPoint3d[points.Length];
                var weightScale = weights.IsEmpty ? 1 : Math.Max(1, weights.Max());
                for (var i = 0; i < controls.Length; i++)
                {
                    var weight = weights.IsEmpty ? 1 : weights[i] / weightScale;
                    if (weight == 0)
                        throw new StepGeometryException(id, "The weight range cannot be represented on the broken surface.");
                    var point = points[i];
                    controls[i] = new(new(point.X * weight, point.Y * weight, point.Z * weight), weight);
                }
                return new HomogeneousBSplineSurface(spline.DegreeU, spline.DegreeV, controls, knotsU, knotsV);
            }
            return BSplineSurface.CreateUnclamped(spline.DegreeU, spline.DegreeV, points, knotsU, knotsV, weights.AsSpan());
        }
        catch (ArgumentException error)
        {
            throw new StepGeometryException(id, "The surface does not have a valid spline control net.", error);
        }
    }

    private Polyline3d ReadPolyline(StepEntity entity, Vector2d? chartScale) =>
        new(CoordinateConversion.Read(ReadData(() => _geometryRecords.ReadPolyline(entity.Id, ParameterUnits(chartScale)))));

    private static double[] ExpandKnots(StepKnotVector vector, int count, int degree)
    {
        var expanded = new double[count + degree + 1];
        var offset = 0;
        for (var i = 0; i < vector.Values.Length; i++)
        {
            var repeat = vector.Multiplicities[i];
            expanded.AsSpan(offset, repeat).Fill(vector.Values[i]);
            offset += repeat;
        }
        return expanded;
    }

    private static bool HasInteriorBreak(double[] knots, int degree, int count)
    {
        for (var i = degree + 1; i < count; i++)
            if (knots[degree] < knots[i] && knots[i] < knots[count] && knots[i] == knots[i + degree])
                return true;
        return false;
    }

    private static ImmutableArray<StepParameter> ReadList(ulong id, StepParameter? parameter, string role) =>
        parameter is StepParameter.List list ? list.Items : throw new StepGeometryException(id, $"Expected a list for the {role}.");
}
