// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/plane/spline_section.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private const double TranslatedLoftClipParameterZero = 1e-12;

    private static SplinePlaneIntersection? TrySectionTranslatedLoft(BSplineSurface surface, Bounds2d domain,
        PlanarSurface3d plane, Bounds2d clip, double tolerance)
    {
        var fixedU = surface.DegreeU == 1 && surface.DegreeV > 1;
        if ((!fixedU && !(surface.DegreeV == 1 && surface.DegreeU > 1)) || surface.Weights.IndexOfAnyExcept(1d) >= 0)
            return null;

        try
        {
            var across = fixedU ? domain.U : domain.V;
            if (ReadTranslatedLoftStation(surface, plane, fixedU, across, tolerance) is not { } station)
                return null;
            var iso = fixedU ? surface.CreateIsoCurveAtU(station.Fixed) : surface.CreateIsoCurveAtV(station.Fixed);
            if (!iso.Weights.IsEmpty)
                iso = new(iso.Degree, iso.ControlPoints, iso.Knots);
            var isoBound = BoundTranslatedLoftIso(surface, fixedU, station, iso);
            if (!(isoBound <= tolerance))
                return null;

            var full = new ParameterInterval(iso.DomainStart, iso.DomainEnd);
            var window = fixedU ? domain.V : domain.U;
            var bounded = window == full ? iso : iso.Extract(window);
            var (projected, _) = ProjectSectionToPlane(plane, bounded, tolerance / 4);
            if (ReadTranslatedLoftClip(bounded, projected, plane, clip, tolerance) is not { } ranges)
                return null;

            var sections = new SplinePlaneIntersectionCurve[ranges.Count];
            for (var i = 0; i < sections.Length; i++)
            {
                var range = ranges[i];
                var spatial = range == window ? bounded : bounded.Extract(range);
                if (!HasTranslatedLoftSectionExtent(spatial, range, tolerance))
                    return null;
                var surfaceBound = ReferenceEquals(spatial, iso) ? isoBound : ((Interval)isoBound)
                    .TightAdd(iso.GetCertifiedHausdorffBound(spatial, range, range)).High;
                if (!(surfaceBound <= tolerance))
                    return null;

                var a = fixedU ? new Point3d(station.Fixed, range.Min, 0) : new(range.Min, station.Fixed, 0);
                var b = fixedU ? new Point3d(station.Fixed, range.Max, 0) : new(range.Max, station.Fixed, 0);
                var onSurface = new BSplineCurve(1, [a, b], [range.Min, range.Min, range.Max, range.Max]);
                var (onPlane, planeBound) = ProjectSectionToPlane(plane, spatial, tolerance / 4, clip);
                sections[i] = new(spatial, onSurface, onPlane, surfaceBound, planeBound, IsCoincidentBoundary: false);
            }
            return new(sections, [], [], topologyIsResolved: true);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private readonly record struct TranslatedLoftStation(int Row, double Fixed);

    private static TranslatedLoftStation? ReadTranslatedLoftStation(BSplineSurface surface, PlanarSurface3d plane,
        bool fixedU, ParameterInterval across, double tolerance)
    {
        var knots = fixedU ? surface.KnotsU : surface.KnotsV;
        var rowCount = fixedU ? surface.ControlPointCountU : surface.ControlPointCountV;
        var profile = fixedU ? surface.KnotsV : surface.KnotsU;
        var profileCount = fixedU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var degree = fixedU ? surface.DegreeV : surface.DegreeU;
        if (knots[0] != knots[1] || knots[^1] != knots[^2] || profile[0] != profile[degree] || profile[^1] != profile[profileCount] ||
            (rowCount > 2 && TranslatedLoftControl(surface, fixedU, 0, 0) != TranslatedLoftControl(surface, fixedU, 0, profileCount - 1)) ||
            !FloatingPointExpansion.TryCross(plane.AxisU, plane.AxisV, out var normal))
            return null;
        for (var i = 1; i <= rowCount - 1; i++)
            if (!(knots[i] < knots[i + 1]))
                return null;
        for (var i = degree + 1; i < profileCount; i++)
            if (profile[i] == profile[i + degree])
                return null;

        if (ReadTranslatedLoftHeight(TranslatedLoftControl(surface, fixedU, 0, 0), plane.Origin, normal) is not { } firstHeight)
            return null;
        for (var i = 1; i < profileCount; i++)
        {
            var height = ReadTranslatedLoftHeight(TranslatedLoftControl(surface, fixedU, 0, i), plane.Origin, normal);
            if (height is null || !FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(height, firstHeight)))
                return null;
        }

        var heights = new double[rowCount][];
        heights[0] = firstHeight;
        var order = 0;
        for (var row = 1; row < rowCount; row++)
        {
            var first = TranslatedLoftControl(surface, fixedU, row - 1, 0);
            var second = TranslatedLoftControl(surface, fixedU, row, 0);
            var shift = TranslatedLoftDisplacement(first, second);
            if (!shift.Rounded.IsFinite || !shift.Residual.IsFinite)
                return null;
            for (var i = 1; i < profileCount; i++)
                if (TranslatedLoftDisplacement(TranslatedLoftControl(surface, fixedU, row - 1, i),
                        TranslatedLoftControl(surface, fixedU, row, i)) != shift)
                    return null;

            if (ReadTranslatedLoftHeight(second, plane.Origin, normal) is not { } height)
                return null;
            heights[row] = height;
            var step = FloatingPointExpansion.Subtract(height, heights[row - 1]);
            if (!step.All(double.IsFinite))
                return null;
            var sign = FloatingPointExpansion.Sign(step);
            if (sign == 0 || (row > 1 && sign != order))
                return null;
            order = sign;
        }

        if (FloatingPointExpansion.Sign(firstHeight) * FloatingPointExpansion.Sign(heights[^1]) != -1)
            return null;
        for (var row = 0; row + 1 < rowCount; row++)
        {
            var a = heights[row];
            var b = heights[row + 1];
            var start = knots[row + 1];
            var end = knots[row + 2];
            var sign = FloatingPointExpansion.Sign(a);
            if (sign == 0)
                return across.Min < start && start < across.Max ? new(row, start) : null;
            if (sign == FloatingPointExpansion.Sign(b) || FloatingPointExpansion.IsZero(b))
                continue;

            var difference = FloatingPointExpansion.Subtract(a, b);
            if (!difference.All(double.IsFinite))
                return null;
            var fraction = FloatingPointExpansion.Estimate(a) / FloatingPointExpansion.Estimate(difference);
            var parameter = Math.FusedMultiplyAdd(end - start, fraction, start);
            var width = ((Interval)end).TightSubtract(start);
            var exactFraction = ReadExpansionInterval(a).TightDivide(ReadExpansionInterval(difference));
            var enclosed = exactFraction.TightMultiply(width).TightAdd(start);
            if (!(Math.Max(across.Min, start) < enclosed.Low && enclosed.High < Math.Min(across.Max, end) &&
                  Math.Max(across.Min, start) < parameter && parameter < Math.Min(across.Max, end)))
                return null;

            // The error along the plane can be much larger than its normal residual when the loft
            // clock has a large origin. Bound movement along the complete row translation before clipping.
            var usedFraction = ((Interval)parameter).TightSubtract(start).TightDivide(width);
            var shift = new RoundedVector3d(TranslatedLoftControl(surface, fixedU, row + 1, 0)) -
                new RoundedVector3d(TranslatedLoftControl(surface, fixedU, row, 0));
            var movement = (shift * exactFraction.TightSubtract(usedFraction)).ScaledLength().High;
            if (!(movement <= tolerance / 4))
                return null;
            return new(row, parameter);
        }
        return null;
    }

    private static (Point3d Rounded, Point3d Residual) TranslatedLoftDisplacement(Point3d a, Point3d b)
    {
        var x = FloatingPointExpansion.AddWithResidual(b.X, -a.X);
        var y = FloatingPointExpansion.AddWithResidual(b.Y, -a.Y);
        var z = FloatingPointExpansion.AddWithResidual(b.Z, -a.Z);
        return (new(x.Sum, y.Sum, z.Sum), new(x.Residual, y.Residual, z.Residual));
    }

    private static double[]? ReadTranslatedLoftHeight(Point3d point, Point3d origin, (double[] X, double[] Y, double[] Z) normal)
    {
        var (rounded, residual) = TranslatedLoftDisplacement(origin, point);
        var x = Component(normal.X, rounded.X, residual.X);
        var y = Component(normal.Y, rounded.Y, residual.Y);
        var z = Component(normal.Z, rounded.Z, residual.Z);
        if (x is null || y is null || z is null)
            return null;
        var height = FloatingPointExpansion.Add(FloatingPointExpansion.Add(x, y), z);
        return height.All(double.IsFinite) ? height : null;

        static double[]? Component(double[] axis, double value, double error)
        {
            if (!FloatingPointExpansion.TryScale(axis, value, out var main))
                return null;
            if (error == 0)
                return main;
            return FloatingPointExpansion.TryScale(axis, error, out var correction) ? FloatingPointExpansion.Add(main, correction) : null;
        }
    }

    private static Interval ReadExpansionInterval(double[] expansion)
    {
        Interval result = 0;
        foreach (var term in expansion)
            result = result.TightAdd(term);
        return result;
    }

    private static Point3d TranslatedLoftControl(BSplineSurface surface, bool fixedU, int row, int index) =>
        surface.ControlPoints[fixedU ? row * surface.ControlPointCountV + index : index * surface.ControlPointCountV + row];

    private static double BoundTranslatedLoftIso(BSplineSurface surface, bool fixedU, TranslatedLoftStation station, BSplineCurve iso)
    {
        var knots = fixedU ? surface.KnotsU : surface.KnotsV;
        var start = knots[station.Row + 1];
        var end = knots[station.Row + 2];
        var fraction = ((Interval)station.Fixed).TightSubtract(start).TightDivide(((Interval)end).TightSubtract(start));
        var bound = 0d;
        // Both curves have the profile's original nonnegative basis. The residual is bounded by its control hull.
        for (var i = 0; i < iso.ControlPoints.Length; i++)
        {
            var p = new RoundedVector3d(TranslatedLoftControl(surface, fixedU, station.Row, i));
            var q = new RoundedVector3d(TranslatedLoftControl(surface, fixedU, station.Row + 1, i));
            var residual = (p - new RoundedVector3d(iso.ControlPoints[i])) + (q - p) * fraction;
            bound = Math.Max(bound, residual.ScaledLength().High);
        }
        return bound;
    }

    private static bool HasTranslatedLoftSectionExtent(BSplineCurve curve, ParameterInterval range, double tolerance)
    {
        var start = curve.Evaluate(range.Min);
        return Far(curve.Evaluate(range.Midpoint)) || Far(curve.Evaluate(range.Max, SplineKnotSide.Left));

        bool Far(Point3d point) => start.TryGetDistance(point, out var distance) &&
            ((Interval)distance.Value).TightSubtract(distance.ErrorBound).Low > tolerance;
    }

    private static List<ParameterInterval>? ReadTranslatedLoftClip(BSplineCurve spatial, BSplineCurve projected, PlanarSurface3d plane,
        Bounds2d clip, double tolerance)
    {
        var full = new ParameterInterval(projected.DomainStart, projected.DomainEnd);
        var lengthU = plane.AxisU.Length;
        var lengthV = plane.AxisV.Length;
        if (!plane.AxisU.TryNormalizeDirection(out var unitU) || !plane.AxisV.TryNormalizeDirection(out var unitV))
            return null;
        var sine = unitU.Cross(unitV).Length;
        var heightU = sine * lengthU;
        var heightV = sine * lengthV;
        var marginU = 4 * tolerance / heightU;
        var marginV = 4 * tolerance / heightV;
        if (!(double.IsFinite(heightU) && double.IsFinite(heightV) && marginU > 0 && marginV > 0 &&
              marginU < clip.Width / 2 && marginV < clip.Height / 2))
            return null;
        if (AllInside(projected.ControlPoints, marginU, marginV))
            return [full];

        var (ranges, sites, uvResolution) = BSplineSurface.ClipUvCurveToRectangle(projected, clip);
        if (ranges.Count == 0)
            return null;
        var resolution = 8 * uvResolution;
        marginU = Math.Max(marginU, resolution);
        marginV = Math.Max(marginV, resolution);
        var previousEvent = full.Min;
        for (var i = 0; i < sites.Length; i++)
        {
            var t = sites[i];
            var uv = projected.Evaluate(t, t == full.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!IsClearOutside(uv) && !StrictlyInside(uv, marginU, marginV))
            {
                if (!IsProperCrossing(t, uv) || !HaveSeparatedEvents(previousEvent, t))
                    return null;
                previousEvent = t;
            }
            if (i != 0 && !ranges.Any(range => range.Contains(sites[i - 1]) && range.Contains(t)) &&
                !ProvesOutside(new(sites[i - 1], t)))
                return null;
        }
        if (previousEvent != full.Min && !(((Interval)full.Max).TightSubtract(previousEvent).Low > TranslatedLoftClipParameterZero))
            return null;

        foreach (var range in ranges)
        {
            var piece = range == full ? projected : projected.Extract(range);
            var points = piece.ControlPoints;
            if (!AllInside(points[1..^1], resolution, resolution) ||
                !clip.Contains(new(points[0].X, points[0].Y), resolution) ||
                !clip.Contains(new(points[^1].X, points[^1].Y), resolution))
                return null;
        }
        return ranges;

        bool StrictlyInside(Point3d point, double u, double v) =>
            clip.U.Min + u < point.X && point.X < clip.U.Max - u &&
            clip.V.Min + v < point.Y && point.Y < clip.V.Max - v;

        bool AllInside(ReadOnlySpan<Point3d> points, double u, double v)
        {
            foreach (var point in points)
                if (!StrictlyInside(point, u, v))
                    return false;
            return true;
        }

        bool IsClearOutside(Point3d uv) => uv.X < clip.U.Min - marginU || uv.X > clip.U.Max + marginU ||
            uv.Y < clip.V.Min - marginV || uv.Y > clip.V.Max + marginV;

        bool HaveSeparatedEvents(double first, double second)
        {
            // Native's short-time threshold is 10 * tolerance / max(1, speed).
            // Its speed-independent upper bound avoids accepting an unresolved close pair at a knot.
            var elapsed = ((Interval)second).TightSubtract(first).Low;
            if (elapsed > ((Interval)tolerance).TightMultiply(10).High)
                return true;
            return spatial.Evaluate(first).TryGetDistance(spatial.Evaluate(second), out var distance) &&
                ((Interval)distance.Value).TightSubtract(distance.ErrorBound).Low >= tolerance;
        }

        bool IsProperCrossing(double parameter, Point3d uv)
        {
            if (!(full.Min < parameter && parameter < full.Max) ||
                !ranges.Any(range => range.Min == parameter || range.Max == parameter))
                return false;
            var crossU = (Math.Abs(uv.X - clip.U.Min) <= resolution || Math.Abs(uv.X - clip.U.Max) <= resolution) &&
                clip.V.Min + marginV < uv.Y && uv.Y < clip.V.Max - marginV;
            var crossV = (Math.Abs(uv.Y - clip.V.Min) <= resolution || Math.Abs(uv.Y - clip.V.Max) <= resolution) &&
                clip.U.Min + marginU < uv.X && uv.X < clip.U.Max - marginU;
            if (!(crossU || crossV))
                return false;

            // Require opposite window membership on the two sides of the event and a transverse
            // one-sided tangent on each. A tangent contact or a corner belongs to the general search.
            var left = Transverse(projected.EvaluateWithDerivative(parameter, SplineKnotSide.Left).Derivative);
            var right = Transverse(projected.EvaluateWithDerivative(parameter, SplineKnotSide.Right).Derivative);
            var towardInterior = crossU ? uv.X <= clip.U.Midpoint : uv.Y <= clip.V.Midpoint;
            var enters = ranges.Any(range => range.Min == parameter);
            var exits = ranges.Any(range => range.Max == parameter);
            return enters != exits && left != 0 && left == right && (left > 0) == (towardInterior == enters);

            int Transverse(Vector3d tangent)
            {
                var world = plane.AxisU.Scale(tangent.X).Add(plane.AxisV.Scale(tangent.Y));
                var crossing = crossU ? tangent.X * heightU : tangent.Y * heightV;
                return Math.Abs(crossing) > 1e-8 * world.Length ? Math.Sign(crossing) : 0;
            }
        }

        bool ProvesOutside(ParameterInterval range)
        {
            var sample = projected.Evaluate(range.Midpoint);
            var hull = Bounds2d.Empty;
            foreach (var point in projected.Extract(range).ControlPoints)
                hull = hull.Include(new(point.X, point.Y));
            return (sample.X < clip.U.Min - marginU && hull.U.Max <= clip.U.Min + resolution) ||
                (sample.X > clip.U.Max + marginU && hull.U.Min >= clip.U.Max - resolution) ||
                (sample.Y < clip.V.Min - marginV && hull.V.Max <= clip.V.Min + resolution) ||
                (sample.Y > clip.V.Max + marginV && hull.V.Min >= clip.V.Max - resolution);
        }
    }
}
