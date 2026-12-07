// Adapts spline entities in solidcore-step/src/write.rs and knot/flag preparation in write/topology.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private static readonly Enumeration Unspecified = new("UNSPECIFIED");
    private static readonly Enumeration Unknown = new("U");

    private ulong AddHomogeneousCurve(HomogeneousBSplineCurve curve, bool planar)
    {
        var (points, weights) = CartesianNet(curve.ControlPoints);
        return AddSplineCurve(curve.Degree, points, curve.Knots, weights, planar);
    }

    private ulong AddHomogeneousSurface(HomogeneousBSplineSurface surface)
    {
        var (points, weights) = CartesianNet(surface.ControlPoints);
        return AddSplineSurface(surface.DegreeU, surface.DegreeV, points, surface.KnotsU, surface.KnotsV, weights);
    }

    private static (Point3d[] Points, double[] Weights) CartesianNet(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        var points = new Point3d[controls.Length];
        var weights = new double[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            if (control.Weight <= 0 || !control.TryGetCartesianPoint(out points[i]))
                throw new NotSupportedException("A STEP rational control must have a finite Cartesian point and a positive weight.");
            weights[i] = control.Weight;
        }
        return (points, weights);
    }

    private ulong AddSplineCurve(int degree, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> knots, ReadOnlySpan<double> weights, bool planar)
    {
        CheckDegree(degree);
        var (multiplicities, distinctKnots) = KnotRuns(knots);
        var (closed, selfIntersection) = CurveFlags(degree, points, knots);
        StepParameter[] definition = [new Integer(degree), ControlRefs(points, planar), Unspecified, closed, selfIntersection];
        StepParameter[] knotData = [multiplicities, distinctKnots, Unspecified];
        return weights.IsEmpty
            ? _writer.AddShared("B_SPLINE_CURVE_WITH_KNOTS", [Unnamed, .. definition, .. knotData])
            : _writer.AddComplex(new StepRecord("BOUNDED_CURVE", []), new("B_SPLINE_CURVE", [.. definition]),
                new("B_SPLINE_CURVE_WITH_KNOTS", [.. knotData]), new("CURVE", []), new("GEOMETRIC_REPRESENTATION_ITEM", []),
                new("RATIONAL_B_SPLINE_CURVE", [Reals(weights)]), new("REPRESENTATION_ITEM", [Unnamed]));
    }

    private ulong AddSplineSurface(int degreeU, int degreeV, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, ReadOnlySpan<double> weights)
    {
        CheckDegree(degreeU);
        CheckDegree(degreeV);
        var countU = knotsU.Length - degreeU - 1;
        var countV = knotsV.Length - degreeV - 1;
        var rows = ImmutableArray.CreateBuilder<StepParameter>(countU);
        var weightRows = ImmutableArray.CreateBuilder<StepParameter>(weights.IsEmpty ? 0 : countU);
        for (var row = 0; row < countU; row++)
        {
            rows.Add(ControlRefs(points.Slice(row * countV, countV)));
            if (!weights.IsEmpty)
                weightRows.Add(Reals(weights.Slice(row * countV, countV)));
        }
        var (multiplicitiesU, distinctU) = KnotRuns(knotsU);
        var (multiplicitiesV, distinctV) = KnotRuns(knotsV);
        StepParameter[] definition = [new Integer(degreeU), new Integer(degreeV), new List(rows.MoveToImmutable()),
            Unspecified, Unknown, Unknown, Unknown];
        StepParameter[] knotData = [multiplicitiesU, multiplicitiesV, distinctU, distinctV, Unspecified];
        return weights.IsEmpty
            ? _writer.AddShared("B_SPLINE_SURFACE_WITH_KNOTS", [Unnamed, .. definition, .. knotData])
            : _writer.AddComplex(new StepRecord("BOUNDED_SURFACE", []), new("B_SPLINE_SURFACE", [.. definition]),
                new("B_SPLINE_SURFACE_WITH_KNOTS", [.. knotData]), new("GEOMETRIC_REPRESENTATION_ITEM", []),
                new("RATIONAL_B_SPLINE_SURFACE", [new List(weightRows.MoveToImmutable())]), new("REPRESENTATION_ITEM", [Unnamed]), new("SURFACE", []));
    }

    private List ControlRefs(ReadOnlySpan<Point3d> points, bool planar = false)
    {
        var values = ImmutableArray.CreateBuilder<StepParameter>(points.Length);
        foreach (var point in points)
            values.Add(new Reference(AddPoint(point, planar)));
        return new(values.MoveToImmutable());
    }

    private static List Reals(ReadOnlySpan<double> values)
    {
        var parameters = ImmutableArray.CreateBuilder<StepParameter>(values.Length);
        foreach (var value in values)
            parameters.Add(new Real(value));
        return new(parameters.MoveToImmutable());
    }

    private static (List Multiplicities, List Knots) KnotRuns(ReadOnlySpan<double> expanded)
    {
        var distinct = ImmutableArray.CreateBuilder<StepParameter>();
        var multiplicities = ImmutableArray.CreateBuilder<StepParameter>();
        for (var first = 0; first < expanded.Length;)
        {
            var next = first + 1;
            while (next < expanded.Length && expanded[next] == expanded[first])
                next++;
            distinct.Add(new Real(expanded[first]));
            multiplicities.Add(new Integer(next - first));
            first = next;
        }
        return (new(multiplicities.ToImmutable()), new(distinct.ToImmutable()));
    }

    private static (Enumeration Closed, Enumeration SelfIntersection) CurveFlags(int degree, ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> knots)
    {
        var closed = Unknown;
        if (knots[0] == knots[degree] && knots[^1] == knots[points.Length])
        {
            var scale = 1d;
            foreach (var point in points)
                scale = Math.Max(scale, point.MaximumMagnitude);
            closed = Flag(points[0].OffsetFrom(points[^1]).Length <= 1e-12 * scale);
        }
        return (closed, degree == 1 && points.Length == 2 ? Flag(false) : Unknown);
    }

    private static void CheckDegree(int degree)
    {
        if (degree is < 1 or > StepGeometryRecordReader.MaxSplineDegree)
            throw new NotSupportedException($"STEP spline export requires a degree between one and {StepGeometryRecordReader.MaxSplineDegree}.");
    }
}
