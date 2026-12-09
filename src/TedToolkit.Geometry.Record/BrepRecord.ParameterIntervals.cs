// Adapts the natural-domain and pcurve interval checks in SolidCore's solidcore-record/src/brep.rs and topology.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

public sealed partial record BrepRecord
{
    private static void ValidateEdgeInterval(EdgeRecord edge)
    {
        if (edge.Curve is CircleRecord or EllipseRecord)
        {
            var slack = 1e-12 * (1 + Math.Max(Math.Abs(edge.Start), Math.Abs(edge.End)));
            Require(edge.End - edge.Start <= Math.Tau + slack, "A periodic edge interval may cover at most one turn.");
        }
        else if (GetCurveDomain(edge.Curve) is { } natural)
            Require(natural.Start <= edge.Start && edge.End <= natural.End, "The edge interval is outside its support's domain.");
    }

    private static void ValidateTrimInterval(TrimRecord trim)
    {
        if (trim.ParameterInterval is not { } interval)
            return;
        Require(GetCurveDomain(trim.ParameterCurve) is { } natural &&
            natural.Start <= interval.Start && interval.Start < interval.End && interval.End <= natural.End,
            "The UV trim interval must lie within its authored curve domain.");
    }

    private static void ValidateMatchedTrimInterval(TrimRecord trim, EdgeRecord edge)
    {
        var interval = trim.ParameterInterval ?? GetCurveDomain(trim.ParameterCurve);
        Require(interval is { } active && TrimIntervalMatchesEdge(active, edge),
            "An edge and its UV trim must have matching parameter limits.");
    }

    internal static bool TrimIntervalMatchesEdge(TrimIntervalRecord interval, EdgeRecord edge)
    {
        var tolerance = 1e-9 * Math.Max(1, Math.Max(Math.Abs(edge.Start), Math.Abs(edge.End)));
        return Math.Abs(interval.Start - edge.Start) <= tolerance && Math.Abs(interval.End - edge.End) <= tolerance;
    }

    private static TrimIntervalRecord? GetCurveDomain(CurveRecord curve) => curve switch
    {
        SegmentRecord => new(0, 1),
        CircleRecord or EllipseRecord => new(0, Math.Tau),
        PolylineRecord polyline => new(0, polyline.Points.Length - 1),
        SplineCurveRecord spline => KnotDomain(spline.Knots, spline.Degree),
        HomogeneousSplineCurveRecord spline => KnotDomain(spline.Knots, spline.Degree),
        UvCurveRecord uv => uv.KnotDomain,
        SurfaceIntersectionCurveRecord trace => GetCurveDomain(trace.Leader),
        _ => null,
    };

    internal static TrimIntervalRecord KnotDomain(ImmutableArray<double> knots, int degree) =>
        new(knots[degree], knots[knots.Length - degree - 1]);
}
