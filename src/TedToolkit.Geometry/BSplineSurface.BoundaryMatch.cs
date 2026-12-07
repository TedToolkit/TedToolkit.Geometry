// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts match_boundary, its station jets and refinement in SolidCore's nurbs/srf_match.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaxMatchKnotInsertions = 64;

    /// <summary>Matches this surface's boundary to a boundary of another spline surface.</summary>
    /// <param name="side">The boundary of this surface to edit.</param>
    /// <param name="target">The spline whose boundary is fixed.</param>
    /// <param name="targetSide">The target boundary.</param>
    /// <param name="order">The geometric continuity required at the stations.</param>
    /// <param name="rows">How many rows can move and how the motion spreads. G0, G1 and G2 need one, two and three rows respectively.</param>
    /// <returns>The edited spline, station measurements and displacement of the first three rows.</returns>
    /// <remarks>Both surfaces must be clamped and polynomial. The target interval maps affinely to the edited
    /// boundary. The endpoints decide the direction. The match solves the required derivatives at Greville
    /// stations, so incompatible spline spaces can have residual separation between stations.</remarks>
    /// <exception cref="ArgumentNullException">The target is null.</exception>
    /// <exception cref="ArgumentException">The inputs, spline forms or station tangent planes are incompatible.</exception>
    /// <exception cref="ArithmeticException">The refinement, interpolation or measurements cannot be represented.</exception>
    public SurfaceSeamMatchResult MatchBoundaryTo(SurfaceBoundarySides side, BSplineSurface target,
        SurfaceBoundarySides targetSide, SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows)
    {
        ArgumentNullException.ThrowIfNull(target);
        ValidateMatchSettings(order, rows, (int)order + 1);
        RequireMatchableSpline();
        target.RequireMatchableSpline();
        var turned = TurnMatchBoundary(side);
        var boundary = new MatchTargetBoundary(target, targetSide);
        var reversed = boundary.RunsAgainst(turned);
        var fixedRows = (int)order + 1;
        var surface = turned.RefineForMatchTarget(boundary, reversed, fixedRows, rows.Count);
        var width = surface.ControlPointCountV;
        var parameters = new double[width];
        var stations = new MatchStation[width];
        var values = new Point3d[width];
        var domain = surface.ActiveSurfaceBounds.V;
        var reach = 0d;
        for (var j = 0; j < width; j++)
        {
            var g = parameters[j] = surface.GetMatchStation(j);
            var relative = (g - domain.Min) / domain.Length;
            var jet = boundary.ReadJet(boundary.Along.Evaluate(reversed ? 1 - relative : relative));
            stations[j] = new(g, jet, jet.GetUnitNormal());
            values[j] = jet.Point;
            reach = Math.Max(reach, values[j].OffsetFrom(values[0]).Length);
        }
        if (!(reach > SeamMatchZero))
            throw new ArgumentException("The target boundary collapses to a point.", nameof(target));

        var before = surface.MeasureBoundaryMatch(stations);
        var source = surface.ControlPoints;
        var controls = source.ToArray();
        var knots = surface.KnotsU;
        var degree = surface.DegreeU;
        InterpolateMatchRow(values, parameters, surface).ControlPoints.CopyTo(controls);
        if (order >= SurfaceSeamMatchOrder.Tangent)
        {
            var inverse = (knots[degree + 1] - knots[1]) / degree;
            for (var j = 0; j < width; j++)
            {
                var station = stations[j];
                var su = surface.ReadMatchJet(surface.DomainU.Start, station.Parameter).U;
                values[j] = su.Subtract(station.Normal.Scale(su.Dot(station.Normal))).Scale(inverse).AsPoint();
            }
            var lean = InterpolateMatchRow(values, parameters, surface);
            for (var j = 0; j < width; j++)
                controls[width + j] = controls[j].Along(lean.ControlPoints[j].OffsetFrom(default), 1);
        }
        if (order == SurfaceSeamMatchOrder.Curvature)
        {
            SpreadMatchRows(source, controls, width, 2, new(3, 1));
            var trial = new BSplineSurface(degree, surface.DegreeV, controls, knots, surface.KnotsV);
            var factor = ((knots[degree + 1] - knots[2]) / degree) * ((knots[degree + 2] - knots[2]) / (degree - 1));
            for (var j = 0; j < width; j++)
            {
                var station = stations[j];
                var jet = trial.ReadMatchJet(trial.DomainU.Start, station.Parameter);
                var correction = station.NormalCurvature(jet.U) * jet.U.LengthSquared - jet.UU.Dot(station.Normal);
                values[j] = station.Normal.Scale(correction * factor).AsPoint();
            }
            var lift = InterpolateMatchRow(values, parameters, surface);
            for (var j = 0; j < width; j++)
                controls[2 * width + j] = controls[2 * width + j].Along(lift.ControlPoints[j].OffsetFrom(default), 1);
        }
        else
            SpreadMatchRows(source, controls, width, fixedRows, rows);

        var matched = new BSplineSurface(degree, surface.DegreeV, controls, knots, surface.KnotsV);
        var after = matched.MeasureBoundaryMatch(stations);
        return new(matched.RestoreMatchBoundary(side), before, after, ReadMatchDisplacements(source, controls, width, rows.Count));
    }

    private BSplineSurface RefineForMatchTarget(MatchTargetBoundary boundary, bool reversed, int degree, int rows)
    {
        var refined = DegreeU < degree ? ElevateDegreeU(degree) : this;
        if (boundary.Degree > DegreeV && boundary.Degree - DegreeV <= 3)
            refined = refined.ElevateDegreeV(boundary.Degree);
        var range = refined.ActiveSurfaceBounds.V;
        var tolerance = SeamMatchZero * (1 + range.Length);
        var additions = new List<double>();
        foreach (var knot in boundary.Knots)
        {
            if (knot <= boundary.Along.Min || knot >= boundary.Along.Max)
                continue;
            var fraction = (knot - boundary.Along.Min) / boundary.Along.Length;
            var mapped = range.Evaluate(reversed ? 1 - fraction : fraction);
            if (mapped <= range.Min + tolerance || mapped >= range.Max - tolerance ||
                HasNearbyKnot(refined.KnotsV, mapped, tolerance) || additions.Any(candidate => Math.Abs(candidate - mapped) <= tolerance))
                continue;
            additions.Add(mapped);
            if (additions.Count == MaxMatchKnotInsertions)
                break;
        }
        if (additions.Count != 0)
        {
            additions.Sort();
            refined = refined.InsertKnotsV(additions.ToArray());
        }
        return refined.RefineMatchWidth(degree, rows);

        static bool HasNearbyKnot(ReadOnlySpan<double> knots, double at, double tolerance)
        {
            var index = knots.BinarySearch(at);
            if (index >= 0)
                return true;
            index = ~index;
            return (index > 0 && at - knots[index - 1] <= tolerance) ||
                (index < knots.Length && knots[index] - at <= tolerance);
        }
    }

    private static BSplineCurve InterpolateMatchRow(Point3d[] values, double[] parameters, BSplineSurface surface) =>
        BSplineCurve.SolveInterpolatingCurve(values, parameters, surface.KnotsV, surface.DegreeV, [], [], surface.DegreeV);

    private double GetMatchStation(int index) => SplineKnots.Average(KnotsV.Slice(index + 1, DegreeV));

    private MatchJet ReadMatchJet(double u, double v)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[5];
        var pu = u == DomainU.End ? SplineKnotSide.Left : SplineKnotSide.Right;
        var pv = v == DomainV.End ? SplineKnotSide.Left : SplineKnotSide.Right;
        var point = EvaluateDerivatives(u, v, 2, derivatives, pu, pv);
        return new(point, derivatives[2], derivatives[0], derivatives[4], derivatives[3], derivatives[1]);
    }

    private SurfaceSeamBounds MeasureBoundaryMatch(ReadOnlySpan<MatchStation> stations)
    {
        var gap = 0d;
        var angle = 0d;
        var curvature = 0d;
        foreach (var station in stations)
        {
            var jet = ReadMatchJet(DomainU.Start, station.Parameter);
            var normal = jet.GetUnitNormal();
            if (normal.Dot(station.Normal) < 0)
                normal = normal.Scale(-1);
            gap = Math.Max(gap, jet.Point.OffsetFrom(station.Jet.Point).Length);
            angle = Math.Max(angle, Math.Atan2(normal.Cross(station.Normal).Length, normal.Dot(station.Normal)));
            var squared = jet.U.LengthSquared;
            if (squared > SeamMatchZero)
                curvature = Math.Max(curvature, Math.Abs(jet.UU.Dot(normal) / squared - station.NormalCurvature(jet.U)));
        }
        var measurements = new SurfaceSeamBounds(gap, angle, curvature);
        return measurements.IsValid ? measurements : throw new ArithmeticException("The seam measurements exceed the finite range.");
    }

    private readonly record struct MatchJet(Point3d Point, Vector3d U, Vector3d V, Vector3d UU, Vector3d UV, Vector3d VV)
    {
        internal Vector3d GetUnitNormal() =>
            U.TryNormalizeDirection(out var u) && V.TryNormalizeDirection(out var v) && u.Cross(v).TryNormalizeDirection(out var normal)
                ? normal : throw new ArgumentException("The surface has no tangent plane at a seam station.");
    }

    private readonly record struct MatchStation(double Parameter, MatchJet Jet, Vector3d Normal)
    {
        internal double NormalCurvature(Vector3d direction)
        {
            var e = Jet.U.LengthSquared;
            var f = Jet.U.Dot(Jet.V);
            var g = Jet.V.LengthSquared;
            var determinant = e * g - f * f;
            if (!(determinant > SeamMatchZero))
                throw new ArgumentException("The target has no tangent plane at a seam station.");
            var wu = direction.Dot(Jet.U);
            var wv = direction.Dot(Jet.V);
            var a = (g * wu - f * wv) / determinant;
            var b = (e * wv - f * wu) / determinant;
            var first = e * a * a + 2 * f * a * b + g * b * b;
            if (!(first > SeamMatchZero))
                throw new ArgumentException("The surface has no direction across a seam station.");
            var second = Jet.UU.Dot(Normal) * a * a + 2 * Jet.UV.Dot(Normal) * a * b + Jet.VV.Dot(Normal) * b * b;
            return second / first;
        }
    }

    private readonly struct MatchTargetBoundary
    {
        private readonly BSplineSurface _surface;
        private readonly bool _fixedU;
        private readonly double _fixed;

        internal MatchTargetBoundary(BSplineSurface target, SurfaceBoundarySides side)
        {
            var domain = target.ActiveSurfaceBounds;
            _surface = target;
            _fixedU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
            _fixed = side switch
            {
                SurfaceBoundarySides.MinimumU => domain.Min.X,
                SurfaceBoundarySides.MaximumU => domain.Max.X,
                SurfaceBoundarySides.MinimumV => domain.Min.Y,
                SurfaceBoundarySides.MaximumV => domain.Max.Y,
                _ => throw new ArgumentOutOfRangeException(nameof(side), "Select one target boundary side."),
            };
            Along = _fixedU ? domain.V : domain.U;
        }

        internal ParameterInterval Along { get; }
        internal int Degree => _fixedU ? _surface.DegreeV : _surface.DegreeU;
        internal ReadOnlySpan<double> Knots => _fixedU ? _surface.KnotsV : _surface.KnotsU;

        internal bool RunsAgainst(BSplineSurface source)
        {
            var start = source.Evaluate(source.DomainU.Start, source.DomainV.Start);
            var end = source.Evaluate(source.DomainU.Start, source.DomainV.End);
            var a = Point(Along.Min);
            var b = Point(Along.Max);
            return start.OffsetFrom(b).Length + end.OffsetFrom(a).Length < start.OffsetFrom(a).Length + end.OffsetFrom(b).Length;
        }

        internal MatchJet ReadJet(double at) => _fixedU ? _surface.ReadMatchJet(_fixed, at) : _surface.ReadMatchJet(at, _fixed);
        private Point3d Point(double at) => _fixedU ? _surface.Evaluate(_fixed, at) : _surface.Evaluate(at, _fixed);
    }
}
