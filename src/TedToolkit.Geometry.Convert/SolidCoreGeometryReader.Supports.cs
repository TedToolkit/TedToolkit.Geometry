// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve and surface records in solidcore-record/src/brep.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private CurveRecord Curve(JsonElement curve, int depth = 0, bool leader = false)
    {
        EnterGeometry(depth);
        var kind = Kind(curve, "kind");
        Check(!leader || kind is "polyline" or "spline", "An intersection leader must be a polyline or spline.");
        switch (kind)
        {
            case "line":
                Fields(curve, ["kind", "start", "end"]);
                Count(2);
                var a = Point3(Member(curve, "start"));
                var b = Point3(Member(curve, "end"));
                Check(a != b, "A native line is collapsed.");
                return new SegmentRecord(a, b);
            case "circle":
                Fields(curve, ["kind", "frame", "radius"]);
                var circle = Frame(Member(curve, "frame"));
                return new CircleRecord(circle.Origin, circle.XAxis, circle.YAxis, Radius(Member(curve, "radius")));
            case "ellipse":
                Fields(curve, ["kind", "frame", "radii"]);
                var ellipse = Frame(Member(curve, "frame"));
                var radii = Array(Member(curve, "radii"), 2);
                return new EllipseRecord(ellipse.Origin, ellipse.XAxis, ellipse.YAxis, Radius(radii[0]), Radius(radii[1]));
            case "polyline":
                Fields(curve, ["kind", "points"]);
                var polyline = Array(Member(curve, "points"));
                Check(polyline.GetArrayLength() >= 2, "A native polyline needs at least two points.");
                Count(polyline.GetArrayLength());
                var polylinePoints = polyline.EnumerateArray().Select(Point3).ToImmutableArray();
                for (var i = 1; i < polylinePoints.Length; i++)
                    Check(leader || polylinePoints[i] != polylinePoints[i - 1], "A native polyline segment is collapsed.");
                return new PolylineRecord(polylinePoints);
            case "spline":
            case "rational_spline":
                var rational = kind == "rational_spline";
                var field = rational ? "homogeneous" : "points";
                Fields(curve, ["kind", "knots", field]);
                var points = Array(Member(curve, field));
                Count(points.GetArrayLength());
                var knots = Knots(Member(curve, "knots"), points.GetArrayLength(), out var degree);
                return rational ? new HomogeneousSplineCurveRecord(degree, [.. points.EnumerateArray().Select(Weighted)], knots) :
                    new SplineCurveRecord(degree, [.. points.EnumerateArray().Select(Point3)], knots, []);
            case "surface_intersection":
                Fields(curve, ["kind", "surfaces", "leader", "tolerance"]);
                var supports = Array(Member(curve, "surfaces"), 2);
                var tolerance = Scalar(Member(curve, "tolerance"));
                Check(tolerance >= 0 && tolerance <= 1000, "A native intersection tolerance is outside its range.");
                return new SurfaceIntersectionCurveRecord(Surface(supports[0], depth + 1), Surface(supports[1], depth + 1),
                    Curve(Member(curve, "leader"), depth + 1, leader: true), tolerance);
            default:
                throw new InvalidDataException("The native spatial curve kind is invalid.");
        }
    }

    private SurfaceRecord Surface(JsonElement surface, int depth = 0, bool isLabel = false)
    {
        EnterGeometry(depth);
        var kind = Kind(surface, "kind");
        switch (kind)
        {
            case "plane":
                Fields(surface, ["kind", "origin", "u_axis", "v_axis"]);
                Count(3);
                return new PlaneSurfaceRecord(Point3(Member(surface, "origin")), Point3(Member(surface, "u_axis")),
                    Point3(Member(surface, "v_axis")));
            case "plane_through":
                Fields(surface, ["kind", "origin", "u_point", "v_point"]);
                Count(3);
                return new PlaneThroughPointsRecord(Point3(Member(surface, "origin")), Point3(Member(surface, "u_point")),
                    Point3(Member(surface, "v_point")));
            case "cylinder":
                Fields(surface, ["kind", "frame", "radius"]);
                return new CylinderSurfaceRecord(Frame(Member(surface, "frame")), Radius(Member(surface, "radius")));
            case "cone":
                Fields(surface, ["kind", "frame", "radius_at_origin", "half_angle"]);
                var frame = Frame(Member(surface, "frame"));
                var radius = Scalar(Member(surface, "radius_at_origin"));
                var angle = Scalar(Member(surface, "half_angle"));
                Check(radius >= 0 && Math.Abs(angle) < Math.PI / 2 && (isLabel || Math.Abs(angle) >= 1e-12),
                    "A native cone's dimensions are invalid.");
                return angle == 0 && radius > 0 ? new CylinderSurfaceRecord(frame, radius) : new ConeSurfaceRecord(frame, radius, angle);
            case "sphere":
                Fields(surface, ["kind", "frame", "radius"]);
                return new SphereSurfaceRecord(Frame(Member(surface, "frame")), Radius(Member(surface, "radius")));
            case "ball_patch":
                Fields(surface, ["kind", "center", "radius"]);
                Count(1);
                return new BallPatchSurfaceRecord(Point3(Member(surface, "center")), Radius(Member(surface, "radius")));
            case "torus":
                Fields(surface, ["kind", "frame", "major_radius", "minor_radius", "tube_start"]);
                var torus = Frame(Member(surface, "frame"));
                var major = Radius(Member(surface, "major_radius"));
                var minor = Radius(Member(surface, "minor_radius"));
                var phase = surface.TryGetProperty("tube_start", out var tube) ? Scalar(tube) : 0;
                Check(Math.Abs(phase) <= Math.Tau && (isLabel || major > minor), "A native torus's dimensions or phase are invalid.");
                return new TorusSurfaceRecord(torus, major, minor, phase);
            case "spline":
            case "rational_spline":
                return SurfaceSpline(surface, kind == "rational_spline");
            case "placed_revolution":
                Fields(surface, ["kind", "profile", "origin", "axis", "matrix", "forward"]);
                Count(6);
                var placement = Array(Member(surface, "matrix"), 4);
                // Flattening the native column-vector columns yields the managed row-vector rows.
                ImmutableArray<double> matrix = [.. placement.EnumerateArray().SelectMany(col => Array(col, 4).EnumerateArray()).Select(Scalar)];
                return new PlacedRevolutionSurfaceRecord(Curve(Member(surface, "profile"), depth + 1), Point3(Member(surface, "origin")),
                    Point3(Member(surface, "axis")), matrix, Flag(Member(surface, "forward")));
            case "blend":
                throw new NotSupportedException("A native blend definition requires its authored spline form.");
            default:
                throw new InvalidDataException("The native surface kind is invalid.");
        }
    }

    private SurfaceRecord SurfaceSpline(JsonElement surface, bool rational)
    {
        var field = rational ? "homogeneous" : "points";
        Fields(surface, ["kind", "u_knots", "v_knots", field]);
        var rows = Array(Member(surface, field));
        var countU = rows.GetArrayLength();
        Check(countU > 0, "The native surface control grid is empty.");
        var countV = Array(rows[0]).GetArrayLength();
        var u = Knots(Member(surface, "u_knots"), countU, out var degreeU);
        var v = Knots(Member(surface, "v_knots"), countV, out var degreeV);
        Count(countU * countV);
        var controls = rows.EnumerateArray().SelectMany(row => Array(row, countV).EnumerateArray());
        return rational ? new HomogeneousSplineSurfaceRecord(degreeU, degreeV, [.. controls.Select(Weighted)], u, v) :
            new SplineSurfaceRecord(degreeU, degreeV, [.. controls.Select(Point3)], u, v, []);
    }

    private static SplineSurfaceRecord FaceSpline(SurfaceRecord surface)
    {
        if (surface is SplineSurfaceRecord spline)
            return spline;
        Check(surface is HomogeneousSplineSurfaceRecord, "The native face requires an authored spline form.");
        var rational = (HomogeneousSplineSurfaceRecord)surface;
        var controls = rational.Controls.Select(p => new Coordinate3(p.Numerator.X / p.Weight, p.Numerator.Y / p.Weight, p.Numerator.Z / p.Weight));
        return new(rational.DegreeU, rational.DegreeV, [.. controls], rational.KnotsU, rational.KnotsV, [.. rational.Controls.Select(p => p.Weight)]);
    }

    private FrameRecord Frame(JsonElement value)
    {
        Fields(value, ["origin", "x_axis", "y_axis"]);
        Count(3);
        return new(Point3(Member(value, "origin")), Point3(Member(value, "x_axis")), Point3(Member(value, "y_axis")));
    }

    private ImmutableArray<double> Knots(JsonElement value, int count, out int degree)
    {
        var array = Array(value);
        degree = array.GetArrayLength() - count - 1;
        Check(count is >= 2 and <= 4096 && degree is >= 1 and <= 16 && degree < count,
            "A native spline has invalid dimensions.");
        Count(array.GetArrayLength());
        ImmutableArray<double> knots = [.. array.EnumerateArray().Select(Scalar)];
        var multiplicity = 1;
        for (var i = 1; i < knots.Length; i++)
        {
            Check(knots[i - 1] <= knots[i], "The native spline knots decrease.");
            multiplicity = knots[i - 1] == knots[i] ? multiplicity + 1 : 1;
            Check(multiplicity <= degree + 1, "The native spline knot multiplicity is too large.");
        }
        Check(knots[degree] < knots[count], "The native spline domain is empty.");
        return knots;
    }

    private void EnterGeometry(int depth)
    {
        Check(depth <= MaximumDepth, "The native geometry nesting is too deep.");
        Count(1);
    }

    private static double Radius(JsonElement value)
    {
        var radius = Scalar(value);
        Check(radius > 0, "A native radius must be positive.");
        return radius;
    }

    private static Coordinate3 LinePoint(SegmentRecord line, double parameter) => new(
        double.FusedMultiplyAdd(parameter, line.End.X - line.Start.X, line.Start.X),
        double.FusedMultiplyAdd(parameter, line.End.Y - line.Start.Y, line.Start.Y),
        double.FusedMultiplyAdd(parameter, line.End.Z - line.Start.Z, line.Start.Z));
}
