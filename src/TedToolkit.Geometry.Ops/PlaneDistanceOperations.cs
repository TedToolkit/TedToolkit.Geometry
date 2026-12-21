// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact B-rep branches of SolidCraft's measure_sel.rs plane measurements.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures perpendicular distances from an infinite plane to a portable B-rep.</summary>
public static class PlaneDistanceOperations
{
    /// <summary>Finds the nearest point on a body's actual surfaces to the plane.</summary>
    /// <param name="body">The portable B-rep, whose material regions are measured separately.</param>
    /// <param name="plane">The reference plane, with a finite nonzero normal.</param>
    /// <param name="gap">The gap and its two witnesses on success.</param>
    /// <returns>True when the exact surface search resolves a witness at the nearest level.</returns>
    /// <remarks>A crossing returns zero. Material regions on opposite sides that do not cross
    /// the plane retain their individual distances. The first region wins equal distances.</remarks>
    public static bool TryGetGap(BrepRecord body, Plane3d plane, out PlaneDistanceWitness gap) =>
        TryMeasure(body, plane, farthest: false, out gap);

    /// <summary>Finds the point on a body's actual surfaces farthest from the plane.</summary>
    /// <param name="body">The portable B-rep, whose material regions are measured separately.</param>
    /// <param name="plane">The reference plane, with a finite nonzero normal.</param>
    /// <param name="farthest">The distance and its two witnesses on success.</param>
    /// <returns>True when the exact surface search resolves a witness at the farthest level.</returns>
    /// <remarks>Both sides of the plane are eligible. Equal distances between material regions
    /// keep the first region.</remarks>
    public static bool TryGetFarthest(BrepRecord body, Plane3d plane, out PlaneDistanceWitness farthest) =>
        TryMeasure(body, plane, farthest: true, out farthest);

    private static bool TryMeasure(BrepRecord body, Plane3d plane, bool farthest, out PlaneDistanceWitness witness)
    {
        ArgumentNullException.ThrowIfNull(body);
        witness = default;
        if (!PlaneDistanceQueries.TryReadPlane(plane, out plane))
            return false;

        try
        {
            var (x, y) = SectionQueries.GetSquareAxes(plane.Normal);
            Brep? selected = null;
            SphereFaceLabel? selectedSphere = null;
            var best = 0d;
            ParameterInterval selectedLevels = default;
            foreach (var record in Pieces(body))
            {
                var piece = BrepConverter.ToKernel(record);
                var sphere = ReadWholeSphere(piece, plane);
                var levels = sphere is null
                    ? piece.GetLevelsAlong(plane.Origin, x, y)
                    : GetSphereLevels(sphere, plane);
                if (!PlaneDistanceQueries.HasFiniteLevels(levels))
                    return false;

                var distance = farthest
                    ? Math.Max(Math.Abs(levels.Min), Math.Abs(levels.Max))
                    : PlaneDistanceQueries.GetGapOfLevels(levels).Distance;
                if (selected is not null && (farthest ? distance <= best : distance >= best))
                    continue;
                selected = piece;
                selectedSphere = sphere;
                selectedLevels = levels;
                best = distance;
            }

            if (selected is null || selected.Faces.IsEmpty)
                return false;
            Brep selectedPiece = selected;
            var bounds = selectedSphere is { } sphereBoundary
                ? GetSphereBounds(sphereBoundary)
                : selectedPiece.GetBounds(BrepBoundsMode.Tight);
            Point3d? Closest(Point3d query) => selectedSphere is { } sphere
                ? ClosestOnSphere(sphere, query)
                : ClosestOnFaces(selectedPiece, query);
            return farthest
                ? PlaneDistanceQueries.TryGetFarthest(plane, bounds, selectedLevels, Closest, out witness)
                : PlaneDistanceQueries.TryGetGap(plane, bounds, selectedLevels, Closest, out witness);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static IEnumerable<BrepRecord> Pieces(BrepRecord body)
    {
        var regions = body.GetMaterialRegionIndices();
        if (regions.Length < 2)
        {
            yield return body;
            yield break;
        }
        foreach (var region in regions)
            yield return body.ExtractMaterialRegions([region]).Record;
    }

    // The complete canonical chart and its meridian prove a single spherical cover.
    // Face labels alone do not establish coverage, and free topology must still contribute to the levels.
    private static SphereFaceLabel? ReadWholeSphere(Brep piece, Plane3d plane)
    {
        if (piece.Faces.Length != 1 || piece.Edges.Length != 1 || piece.Vertices.Length != 2 ||
            piece.Loops.Length != 1 || piece.Faces[0].Loops.Length != 1 ||
            piece.Faces[0].SurfaceLabel is not SphereFaceLabel sphere ||
            !sphere.Frame.Origin.IsFinite || !(sphere.Radius > 1e-12 && double.IsFinite(sphere.Radius)))
            return null;
        foreach (var shell in piece.Shells)
            if (shell.Faces.IsEmpty || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
                return null;

        var face = piece.Faces[0];
        var surface = face.Surface;
        // Outside the ordinary tight-bound coordinate range, leave precision checks to the generic path.
        if (!(surface.GetControlNetBounds().MaximumMagnitude < 1e149 && plane.Origin.MaximumMagnitude < 1e149) ||
            !piece.HasClosedSphericalBoundary() ||
            CertifiedFaceTrims.TryCreate(piece, face)?.CoversRectangle(surface.ActiveSurfaceBounds) != true)
            return null;

        var canonical = SurfaceOfRevolution3d.CreateSphere(sphere.Frame, sphere.Radius).ToBSplineSurface();
        if (!SameSphereChart(surface, canonical) && !SameSphereChart(surface, canonical.ReverseV()))
            return null;

        var edge = piece.Edges[0];
        var meridian = surface.CreateIsoCurveAtU(surface.DomainU.Start);
        if (edge.Curve is not BSplineCurve curve || edge.Interval != new ParameterInterval(meridian.DomainStart, meridian.DomainEnd) ||
            curve.Degree != meridian.Degree || !curve.ControlPoints.SequenceEqual(meridian.ControlPoints) ||
            !curve.Knots.SequenceEqual(meridian.Knots) || !curve.Weights.SequenceEqual(meridian.Weights) ||
            edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
            piece.GetVertex(start).Point != meridian.ControlPoints[0] ||
            piece.GetVertex(end).Point != meridian.ControlPoints[^1])
            return null;

        return sphere;

        static bool SameSphereChart(BSplineSurface first, BSplineSurface second) =>
            first.DegreeU == second.DegreeU && first.DegreeV == second.DegreeV &&
            first.ControlPoints.SequenceEqual(second.ControlPoints) &&
            first.KnotsU.SequenceEqual(second.KnotsU) && first.KnotsV.SequenceEqual(second.KnotsV) &&
            first.Weights.SequenceEqual(second.Weights);
    }

    private static ParameterInterval GetSphereLevels(SphereFaceLabel sphere, Plane3d plane)
    {
        var centerHeight = plane.GetSignedDistanceTo(sphere.Frame.Origin);
        return new(centerHeight - sphere.Radius, centerHeight + sphere.Radius);
    }

    private static Bounds3d GetSphereBounds(SphereFaceLabel sphere)
    {
        var center = sphere.Frame.Origin;
        Vector3d diagonal = new(1, 1, 1);
        return new(center.Along(diagonal, -sphere.Radius), center.Along(diagonal, sphere.Radius));
    }

    private static Point3d? ClosestOnSphere(SphereFaceLabel sphere, Point3d query)
    {
        var center = sphere.Frame.Origin;
        var radial = query.OffsetFrom(center);
        if (!radial.IsFinite)
            return null;
        // Every point is equally near the center; use the sphere's zero-longitude direction.
        var direction = radial.TryNormalizeDirection(out var unit) ? unit : sphere.Frame.XAxis;
        var point = center.Along(direction, sphere.Radius);
        return point.IsFinite ? point : null;
    }

    private static Point3d? ClosestOnFaces(Brep piece, Point3d query)
    {
        try
        {
            BrepClosestPoint? best = null;
            for (var i = 0; i < piece.Faces.Length; i++)
            {
                if (piece.ClosestPointOnFace(new(i), query, 1e-8) is { } candidate &&
                    (best is null || candidate.Distance < best.Value.Distance))
                    best = candidate;
            }
            return best?.Point;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
