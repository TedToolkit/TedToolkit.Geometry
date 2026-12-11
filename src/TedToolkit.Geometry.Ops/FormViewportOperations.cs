// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable entry points in solidcore-ops/src/forms_view_queries.rs.

using System.Numerics;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Display-space picking queries that use portable coordinates for their world geometry.</summary>
public static class FormViewportOperations
{
    /// <summary>The maximum number of curve bounds in one projected index.</summary>
    public const int MaximumCurves = FormViewportBoundsIndex.MaximumCurves;

    /// <summary>Measures distance in display points.</summary>
    public static float PixelDistance(Vector2 first, Vector2 second) => FormViewportQueries.PixelDistance(first, second);

    /// <summary>Calculates signed screen displacement along a screen vector.</summary>
    public static float PixelComponent(Vector2 displacement, Vector2 direction) =>
        FormViewportQueries.PixelComponent(displacement, direction);

    /// <summary>Measures distance to a finite screen segment.</summary>
    public static float PixelSegmentDistance(Vector2 point, Vector2 start, Vector2 end) =>
        FormViewportQueries.PixelSegmentDistance(point, start, end);

    /// <summary>Returns the angle of a displacement in an oriented manipulator ring.</summary>
    public static double RingAngle(Coordinate3 displacement, Coordinate3 x, Coordinate3 y) =>
        FormViewportQueries.RingAngle(ReadVector(displacement), ReadVector(x), ReadVector(y));

    /// <summary>Finds the projected segment's squared screen distance and exact model point.</summary>
    public static (float DistanceSquared, Coordinate3 Point)? SegmentHit(FormViewportProjection projection, Vector2 pixel,
        Coordinate3 start, Coordinate3 end) =>
        FormViewportQueries.SegmentHit(projection, pixel, Read(start), Read(end)) is { } hit
            ? (hit.DistanceSquared, Write(hit.Point)) : null;

    /// <summary>Finds projected hits in distance order, keeping the source fraction and model point.</summary>
    public static IEnumerable<(float DistanceSquared, double Fraction, Coordinate3 Point)> CurveHits(
        FormViewportProjection projection, Vector2 pixel, float radius, Func<double, Coordinate3?> evaluate) =>
        FormViewportQueries.CurveHits(projection, pixel, radius, t => evaluate(t) is { } point ? Read(point) : null)
            .Select(hit => (hit.DistanceSquared, hit.Fraction, Write(hit.Point)));

    /// <summary>Builds a bounded projected curve index from ordered portable corners.</summary>
    public static FormViewportBoundsIndex? CreateBoundsIndex(IEnumerable<(Coordinate3 Min, Coordinate3 Max)> bounds)
    {
        var kernel = bounds.Take(MaximumCurves + 1)
            .Select(box => new Bounds3d(box.Min.X, box.Min.Y, box.Min.Z, box.Max.X, box.Max.Y, box.Max.Z))
            .ToArray();
        return FormViewportBoundsIndex.Create(kernel);
    }

    /// <summary>Builds a watertight pick ray from portable coordinates.</summary>
    public static Ray? CreateRay(Coordinate3 origin, Coordinate3 direction) =>
        FormViewportRay.Create(Read(origin), ReadVector(direction)) is { } ray ? new(ray) : null;

    /// <summary>Prepares visibility tests and the exact model point's context ray.</summary>
    public static Visibility? PrepareVisibility(Coordinate3 point, Coordinate3 origin, Coordinate3 direction,
        Coordinate3 nearbyOrigin, double fit, bool perspective) =>
        FormViewportQueries.Visibility(Read(point), Read(origin), ReadVector(direction), Read(nearbyOrigin), fit, perspective)
            is { } visibility ? new(visibility) : null;

    /// <summary>Tests whether a context hit precedes the point beyond arithmetic roundoff.</summary>
    public static bool Occludes(Coordinate3 origin, double depth, double hit) => FormViewportQueries.Occludes(Read(origin), depth, hit);

    /// <summary>Computes squared eye distance for comparing overlapping projected points.</summary>
    public static double DistanceSquared(Coordinate3 point, Coordinate3 eye) => FormViewportQueries.DistanceSquared(Read(point), Read(eye));

    /// <summary>A prepared ray that intersects triangles in portable coordinates.</summary>
    public sealed class Ray
    {
        private readonly FormViewportRay _kernel;

        internal Ray(FormViewportRay kernel) => _kernel = kernel;

        /// <summary>Returns the positive triangle hit parameter when one exists.</summary>
        public double? Hit(Coordinate3 first, Coordinate3 second, Coordinate3 third) => _kernel.Hit(Read(first), Read(second), Read(third));

        /// <summary>Returns the nearest hit and its buffer index. The first hit wins an exact tie.</summary>
        public (double Parameter, int Index)? Nearest(IEnumerable<(Coordinate3 First, Coordinate3 Second, Coordinate3 Third)?> triangles)
        {
            (double Parameter, int Index)? nearest = null;
            var index = 0;
            foreach (var triangle in triangles)
            {
                if (triangle is { } corners && Hit(corners.First, corners.Second, corners.Third) is { } parameter &&
                    (nearest is null || parameter < nearest.Value.Parameter))
                    nearest = (parameter, index);
                index++;
            }
            return nearest;
        }
    }

    /// <summary>Visibility of a portable source point against its own preview and the context geometry.</summary>
    public sealed class Visibility
    {
        private readonly FormViewportVisibility _kernel;

        internal Visibility(FormViewportVisibility kernel) => _kernel = kernel;

        /// <summary>Tests whether the point is visible against its own preview.</summary>
        public bool OwnSurfaceVisible(double? hit) => _kernel.OwnSurfaceVisible(hit);

        /// <summary>Returns the exact-point context ray and its target depth.</summary>
        public (Coordinate3 Origin, Coordinate3 Direction, double Depth) ContextRay =>
            (Write(_kernel.ContextOrigin), Write(_kernel.ContextDirection), _kernel.ContextDepth);
    }
}
