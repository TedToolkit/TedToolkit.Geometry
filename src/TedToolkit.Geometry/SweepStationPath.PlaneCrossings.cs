// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Path::plane_crossings in sweep/stations.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class SweepStationPath
{
    /// <summary>Finds the arc-length fractions where the path crosses or touches a plane.</summary>
    /// <remarks>A junction on the plane is counted once. Tangencies are counted once per turn.</remarks>
    /// <exception cref="ArgumentException">The plane is invalid or one of the pieces lies in it.</exception>
    /// <exception cref="NotSupportedException">The path includes a helix.</exception>
    public ImmutableArray<double> GetPlaneCrossings(Plane3d plane, CancellationToken cancellationToken = default)
    {
        if (!plane.Origin.IsFinite)
            throw new ArgumentException("The plane origin must be finite.", nameof(plane));
        var normal = Unit(plane.Normal, "The plane normal must have finite, resolvable length.");
        var result = ImmutableArray.CreateBuilder<double>();
        var local = new List<double>();
        var previousEndOnPlane = false;
        foreach (var piece in _pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var geometry = piece.Geometry;
            if (geometry.Rise != 0)
                throw new NotSupportedException("Plane crossings of a helical path piece are unsupported.");
            var start = geometry.At(0).Point;
            var end = geometry.At(1).Point;
            var distanceStart = start.OffsetFrom(plane.Origin).Dot(normal);
            var distanceEnd = end.OffsetFrom(plane.Origin).Dot(normal);
            var startTolerance = PointTolerance(start);
            var endTolerance = PointTolerance(end);
            var onStart = Math.Abs(distanceStart) <= startTolerance;
            var onEnd = Math.Abs(distanceEnd) <= endTolerance;
            local.Clear();
            if (geometry.Angle == 0)
            {
                if (onStart && onEnd)
                    throw new ArgumentException("A path piece lies in the plane.", nameof(plane));
                if (!onStart && !onEnd && (distanceStart < 0) != (distanceEnd < 0))
                    local.Add(distanceStart / (distanceStart - distanceEnd));
            }
            else
            {
                AddArcCrossings(geometry, plane.Origin, normal, onStart, onEnd,
                    Math.Max(startTolerance, endTolerance), local);
            }

            if (onStart && !previousEndOnPlane)
                result.Add(piece.StartLength / Length);
            foreach (var fraction in local)
                result.Add((piece.StartLength + fraction * geometry.Length) / Length);
            if (onEnd)
                result.Add((piece.StartLength + geometry.Length) / Length);
            previousEndOnPlane = onEnd;
        }
        return result.ToImmutable();
    }

    internal Point3d GetPointAtFraction(double fraction) => Locate(SweepStationRequest.At(fraction)).Sample.Point;

    internal static double PointTolerance(Point3d point) => EndpointTolerance * (1 + point.OffsetFrom(default).Length);

    private static void AddArcCrossings(PieceGeometry arc, Point3d origin, Vector3d normal,
        bool onStart, bool onEnd, double tolerance, List<double> local)
    {
        var a = normal.Dot(arc.Offset);
        var b = normal.Dot(arc.Direction.Cross(arc.Offset));
        var c = arc.Origin.OffsetFrom(origin).Dot(normal);
        var reach = double.Hypot(a, b);
        var radius = arc.Offset.Length;
        if (reach <= EndpointTolerance * radius)
        {
            if (onStart)
                throw new ArgumentException("A path piece lies in the plane.");
            return;
        }
        if (Math.Abs(c) > reach)
            return;

        var middle = Math.Atan2(b, a);
        var near = tolerance / radius;
        if (reach - Math.Abs(c) <= tolerance)
        {
            AddRoots(middle + (c <= 0 ? 0 : Math.PI));
        }
        else
        {
            var half = Math.Acos(Math.Clamp(-c / reach, -1, 1));
            AddRoots(middle - half);
            AddRoots(middle + half);
            local.Sort();
        }

        void AddRoots(double angle)
        {
            var phi = angle % Math.Tau;
            if (phi < 0)
                phi += Math.Tau;
            for (; phi < arc.Angle; phi += Math.Tau)
                if (phi > 0 && !(onStart && phi <= near) && !(onEnd && arc.Angle - phi <= near))
                    local.Add(phi / arc.Angle);
        }
    }
}
