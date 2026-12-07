// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/axial_section.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Tests whether a plane holds the axis of a cylinder, cone, or torus, or the center of a sphere.</summary>
    /// <param name="surface">The analytic support.</param>
    /// <param name="plane">The section plane. Its direction is normalized.</param>
    /// <param name="extent">Points delimiting the axial reach of the face. An empty span checks the axis origin.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the axis.</param>
    /// <returns>Whether this support has meridians in the section plane across the supplied extent.</returns>
    public static bool IsAxialSectionPlane(ISurface3d surface, Plane3d plane, ReadOnlySpan<Point3d> extent, double tolerance) =>
        TryReadAxialMeridians(surface, plane, extent, tolerance, out _);

    /// <summary>Clips the exact meridians of a revolved support to a face along a plane that holds its axis.</summary>
    /// <param name="surface">A cylinder, a sphere, a torus, or a cone's positive-radius nappe.</param>
    /// <param name="plane">The oriented section plane. Its direction is normalized.</param>
    /// <param name="extent">Points delimiting the axial reach of the face. An empty span checks the axis origin.</param>
    /// <param name="boundaryCrossings">The points where the face boundary meets the section plane.</param>
    /// <param name="contains">Tests membership at a point on a meridian between successive crossings.</param>
    /// <param name="pieces">The retained line segments, circular arcs, and whole circles on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the axis and duplicate crossings.</param>
    /// <returns>Whether the plane defines an axial section. A plane that misses the trimmed face can yield an empty array.</returns>
    /// <remarks>Arcs run counterclockwise about the plane normal. The caller supplies all cuts and the trim membership test.</remarks>
    public static bool TryGetAxialSection(ISurface3d surface, Plane3d plane, ReadOnlySpan<Point3d> extent,
        ReadOnlySpan<Point3d> boundaryCrossings, Func<Point3d, bool> contains,
        [NotNullWhen(true)] out ICurve3d[]? pieces, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(contains);
        pieces = null;
        if (!AllFinite(boundaryCrossings) || !TryReadAxialMeridians(surface, plane, extent, tolerance, out var meridians))
            return false;

        var cuts = Array.ConvertAll(meridians, _ => new List<double>());
        foreach (var crossing in boundaryCrossings)
        {
            var index = 0;
            var nearest = meridians[0].Project(crossing);
            for (var i = 1; i < meridians.Length; i++)
            {
                var projection = meridians[i].Project(crossing);
                if (projection.Distance < nearest.Distance)
                {
                    index = i;
                    nearest = projection;
                }
            }
            if (!double.IsFinite(nearest.Distance) || !double.IsFinite(nearest.Parameter))
                return false;
            cuts[index].Add(nearest.Parameter);
        }

        var retained = new List<ICurve3d>();
        for (var i = 0; i < meridians.Length; i++)
            TrimMeridian(meridians[i], cuts[i], contains, tolerance, retained);
        pieces = retained.ToArray();
        return true;
    }

    private readonly record struct AxialMeridian(Point3d Origin, Vector3d Direction, Circle3d? Circle = null, bool FromApex = false)
    {
        internal Point3d Evaluate(double parameter) => Circle?.Evaluate(parameter) ?? Origin.Along(Direction, parameter);

        internal (double Distance, double Parameter) Project(Point3d point)
        {
            var offset = point.OffsetFrom(Origin);
            if (Circle is { } circle)
            {
                var local = circle.Frame.ToLocal(point);
                var angle = Math.Atan2(local.Y, local.X);
                return (double.Hypot(double.Hypot(local.X, local.Y) - circle.Radius, local.Z), angle < 0 ? angle + Math.Tau : angle);
            }
            var parameter = offset.Dot(Direction);
            if (FromApex)
                parameter = Math.Max(0, parameter);
            return (Evaluate(parameter).OffsetFrom(point).Length, parameter);
        }

        internal double LengthBetween(double start, double end) => (end - start) * (Circle?.Radius ?? 1);
    }

    private static bool TryReadAxialMeridians(ISurface3d surface, Plane3d plane, ReadOnlySpan<Point3d> extent,
        double tolerance, [NotNullWhen(true)] out AxialMeridian[]? meridians)
    {
        meridians = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance) && plane.Origin.IsFinite && AllFinite(extent)) ||
            !plane.Normal.TryUnitize(out var normal))
            return false;

        switch (surface)
        {
            case SphereSurface3d sphere:
                var height = sphere.Frame.Origin.OffsetFrom(plane.Origin).Dot(normal);
                if (!(Math.Abs(height) <= tolerance) || !Frame3d.TryCreateAxes(normal, null, out _, out var x, out var y) ||
                    !Frame3d.TryReadOrthonormalAxes(sphere.Frame.Origin.Along(normal, -height), x, y, out var equator))
                    return false;
                meridians = [CircularMeridian(equator, sphere.Radius)];
                return true;
            case CylinderSurface3d cylinder:
                if (!TryProjectAxis(cylinder.Frame.Origin, cylinder.Frame.ZAxis, plane.Origin, normal, extent, tolerance,
                        out var axis, out var radial))
                    return false;
                meridians = [new(axis.Origin.Along(radial, cylinder.Radius), axis.Direction),
                    new(axis.Origin.Along(radial, -cylinder.Radius), axis.Direction)];
                return true;
            case ConeSurface3d cone:
                var apex = cone.Frame.Origin.Along(cone.Frame.ZAxis, -cone.RadiusAtOrigin / cone.Slope);
                var forward = cone.Frame.ZAxis.Scale(Math.Sign(cone.Slope));
                if (!TryProjectAxis(apex, forward, plane.Origin, normal, extent, tolerance, out var generator, out var outward))
                    return false;
                var (sin, cos) = Math.SinCos(Math.Abs(cone.HalfAngleRadians));
                var axial = generator.Direction.Scale(cos);
                meridians = [new(generator.Origin, axial.Add(outward.Scale(sin)), FromApex: true),
                    new(generator.Origin, axial.Add(outward.Scale(-sin)), FromApex: true)];
                return true;
            case TorusSurface3d ring:
                return TryReadTorusMeridians(ring.Frame, ring.MajorRadius, ring.MinorRadius, plane.Origin, normal,
                    extent, tolerance, out meridians);
            case ToroidalSurface3d torus:
                return TryReadTorusMeridians(torus.Frame, torus.MajorRadius, torus.MinorRadius, plane.Origin, normal,
                    extent, tolerance, out meridians);
            default:
                return false;
        }
    }

    private static AxialMeridian CircularMeridian(Frame3d frame, double radius) => new(frame.Origin, default, new Circle3d(frame, radius));

    private static bool TryReadTorusMeridians(Frame3d frame, double major, double minor, Point3d planeOrigin,
        Vector3d normal, ReadOnlySpan<Point3d> extent, double tolerance, [NotNullWhen(true)] out AxialMeridian[]? meridians)
    {
        meridians = null;
        if (!TryProjectAxis(frame.Origin, frame.ZAxis, planeOrigin, normal, extent, tolerance, out var axis, out var radial) ||
            !Frame3d.TryReadOrthonormalAxes(axis.Origin.Along(radial, major), axis.Direction, radial, out var firstRing) ||
            !Frame3d.TryReadOrthonormalAxes(axis.Origin.Along(radial, -major), axis.Direction, radial, out var secondRing))
            return false;
        meridians = [CircularMeridian(firstRing, minor), CircularMeridian(secondRing, minor)];
        return true;
    }

    private static bool TryProjectAxis(Point3d origin, Vector3d direction, Point3d planeOrigin, Vector3d normal,
        ReadOnlySpan<Point3d> extent, double tolerance, out Line3d axis, out Vector3d radial)
    {
        axis = default;
        radial = default;
        if (!origin.IsFinite || !direction.TryUnitize(out var unit))
            return false;
        var low = 0d;
        var high = 0d;
        if (!extent.IsEmpty)
        {
            low = double.PositiveInfinity;
            high = double.NegativeInfinity;
            foreach (var corner in extent)
            {
                var along = corner.OffsetFrom(origin).Dot(unit);
                low = Math.Min(low, along);
                high = Math.Max(high, along);
            }
        }
        var height = origin.OffsetFrom(planeOrigin).Dot(normal);
        var rate = unit.Dot(normal);
        if (!(Math.Abs(Math.FusedMultiplyAdd(low, rate, height)) <= tolerance &&
              Math.Abs(Math.FusedMultiplyAdd(high, rate, height)) <= tolerance) ||
            !unit.Subtract(normal.Scale(rate)).TryUnitize(out var projected))
            return false;
        axis = new(origin.Along(normal, -height), projected);
        radial = normal.Cross(projected);
        return true;
    }

    private static void TrimMeridian(AxialMeridian meridian, List<double> cuts, Func<Point3d, bool> contains,
        double tolerance, List<ICurve3d> pieces)
    {
        if (meridian.FromApex)
            cuts.Add(0);
        cuts.Sort();
        var count = 0;
        for (var i = 0; i < cuts.Count; i++)
        {
            var cut = cuts[i];
            if (count == 0 || meridian.LengthBetween(cuts[count - 1], cut) > tolerance)
                cuts[count++] = cut;
        }
        if (meridian.Circle.HasValue)
        {
            if (count == 0)
            {
                if (contains(meridian.Evaluate(Math.PI)))
                    pieces.Add(meridian.Circle.Value);
                return;
            }
            if (count > 1 && meridian.LengthBetween(cuts[count - 1], cuts[0] + Math.Tau) <= tolerance)
                count--;
        }

        var runs = new List<ParameterInterval>();
        var spans = meridian.Circle.HasValue ? count : count - 1;
        for (var i = 0; i < spans; i++)
        {
            var start = cuts[i];
            var end = i + 1 < count ? cuts[i + 1] : cuts[0] + Math.Tau;
            if (!contains(meridian.Evaluate(double.Lerp(start, end, .5))))
                continue;
            if (runs.Count > 0 && runs[^1].Max == start)
                runs[^1] = new(runs[^1].Min, end);
            else
                runs.Add(new(start, end));
        }
        if (meridian.Circle is { } circle)
        {
            if (runs.Count == 0)
                return;
            var endsMeet = runs[0].Min == cuts[0] && runs[^1].Max == cuts[0] + Math.Tau;
            if (endsMeet && runs.Count == 1)
            {
                pieces.Add(circle);
                return;
            }
            if (endsMeet)
            {
                runs[0] = new(runs[^1].Min - Math.Tau, runs[0].Max);
                runs.RemoveAt(runs.Count - 1);
            }
            foreach (var run in runs)
                pieces.Add(new CircularArc3d(circle, run.Min, run.Max));
        }
        else
            foreach (var run in runs)
                pieces.Add(new LineSegment3d(meridian.Evaluate(run.Min), meridian.Evaluate(run.Max)));
    }

    private static bool AllFinite(ReadOnlySpan<Point3d> points)
    {
        foreach (var point in points)
            if (!point.IsFinite)
                return false;
        return true;
    }
}
