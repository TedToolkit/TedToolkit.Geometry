// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore prism/sheet.rs::parallel_faces and SolidCraft feature-cell-grid/src/route.rs::living_hinge_plate_outline.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A plate face parallel to the living-hinge sketch.</summary>
/// <param name="Regions">Oriented planar material with its holes in sketch coordinates.</param>
/// <param name="Level">Signed distance along the sketch normal in millimeters.</param>
/// <param name="Up">Whether the outward face side points along the sketch normal.</param>
/// <param name="InPlane">Whether the absolute level is within the plate reading tolerance.</param>
public sealed record LivingHingePlateFace(ImmutableArray<PlanarProfileRegion> Regions, double Level, bool Up, bool InPlane);

/// <summary>The projected material and face classification of a plate.</summary>
/// <param name="Regions">Union of all upward faces. A through hole remains open and a pocket floor fills its opening.</param>
/// <param name="Faces">Parallel planar faces in body order.</param>
/// <param name="Walls">Number of side faces running parallel to the sketch normal.</param>
/// <param name="Other">Number of remaining faces, such as chamfers.</param>
/// <param name="Tolerance">Reading and union tolerance in millimeters.</param>
public sealed record LivingHingePlate(ImmutableArray<PlanarProfileRegion> Regions, ImmutableArray<LivingHingePlateFace> Faces,
    int Walls, int Other, double Tolerance);

public sealed partial class Brep
{
    /// <summary>Reads the plate seen along the sketch normal for a living-hinge layout.</summary>
    /// <param name="sketch">Plane supplying the sketch axes, levels and viewing direction.</param>
    /// <param name="cancellationToken">Cancels face traversal, planar readback and profile union.</param>
    /// <returns>The projected material, parallel faces, wall count and count of other faces.
    /// A body without upward parallel faces gives an empty outline.</returns>
    /// <exception cref="ArgumentException">The sketch frame is invalid.</exception>
    /// <exception cref="InvalidOperationException">The edge vertices do not establish a finite body scale.</exception>
    /// <exception cref="NotSupportedException">An outward side, planar profile or material union is unresolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public LivingHingePlate ReadLivingHingePlate(Frame3d sketch, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!sketch.Origin.IsFinite || !sketch.IsValid())
            throw new ArgumentException("A finite orthonormal sketch frame is required.", nameof(sketch));
        // prism/read.rs::planar_edges_tolerance uses the edge endpoints and a
        // minimum diagonal of one. The authored edge interiors do not set the scale.
        var size = GetEdgeVertexBoxSize() ?? throw new InvalidOperationException("The plate has no finite edge extent.");
        var tolerance = Math.Max(size * 1e-7, 1e-9) * 10;
        var normal = sketch.ZAxis;
        var parallel = ImmutableArray.CreateBuilder<LivingHingePlateFace>();
        var walls = 0;
        var other = 0;
        for (var i = 0; i < Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = Faces[i];
            if (TryGetPrismPlane(face, out var plane, out _))
            {
                var facing = plane.ZAxis.Dot(normal);
                if (Math.Abs(facing) >= 1 - 1e-9)
                {
                    var regions = ReadPlanarSheetProfiles(sketch, tolerance, new HashSet<int> { i }, cancellationToken).Regions;
                    var level = plane.Origin.OffsetFrom(sketch.Origin).Dot(normal);
                    var up = (facing > 0) != ReadOutwardFaceUse(new(i)).IsReversed;
                    parallel.Add(new(regions, level, up, Math.Abs(level) <= tolerance));
                    continue;
                }
                if (Math.Abs(facing) <= 1e-9)
                {
                    walls++;
                    continue;
                }
            }
            else if (HasHingeWallGenerators(face.Surface, normal))
            {
                walls++;
                continue;
            }
            other++;
        }

        ImmutableArray<PlanarProfileRegion>? outline = null;
        foreach (var face in parallel)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Up)
                outline = outline is { } previous
                    ? PlanarProfileBoolean.Combine(previous.AsSpan(), face.Regions.AsSpan(), PlanarBooleanOperation.Union,
                        tolerance, cancellationToken)
                    : face.Regions;
        }
        return new(outline ?? [], parallel.ToImmutable(), walls, other, tolerance);
    }

    // nurbs/b_spline_surface/p1.rs::is_parallel_to_vector checks each control
    // column first, then each row. The first two points define the carrier.
    private static bool HasHingeWallGenerators(BSplineSurface support, Vector3d normal)
    {
        return Parallel(true) || Parallel(false);

        bool Parallel(bool constantU)
        {
            const double effectiveZero = 1e-12;
            var count = constantU ? support.ControlPointCountU : support.ControlPointCountV;
            var length = constantU ? support.ControlPointCountV : support.ControlPointCountU;
            var stride = constantU ? 1 : support.ControlPointCountV;
            var points = support.ControlPoints;
            for (var i = 0; i < count; i++)
            {
                var start = constantU ? i * support.ControlPointCountV : i;
                var first = points[start];
                var second = points[start + stride];
                var tolerance = effectiveZero * (1 + first.MaximumMagnitude + second.MaximumMagnitude);
                var delta = second.OffsetFrom(first);
                if (delta.LengthSquared < effectiveZero || !delta.TryUnitize(out var direction) ||
                    Math.Abs(direction.Dot(normal)) < 1 - tolerance)
                    return false;
                for (var j = 2; j < length; j++)
                {
                    var offset = points[start + j * stride].OffsetFrom(first);
                    if (offset.Subtract(direction.Scale(offset.Dot(direction))).Length > tolerance)
                        return false;
                }
            }
            return true;
        }
    }
}
