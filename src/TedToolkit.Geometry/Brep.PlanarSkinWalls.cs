// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts flat_walls_as_planes in sweep/skin_flat_walls.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Replaces selected planar spline faces with affine plane supports and rebuilds their UV trims.</summary>
    /// <param name="faces">The face IDs to consider in order. Repeated IDs are considered once.</param>
    /// <param name="cancellationToken">Cancels support classification and trim projection.</param>
    /// <returns>The resulting body and the face IDs promoted to planes.</returns>
    /// <remarks>The spline control net must fit the kernel's scaled planarity tolerance and supply a
    /// regular normal at its center. The plane keeps that orientation. The spatial edges, vertices and
    /// incidence are shared with the original body. A face is retained if its support has a retained
    /// definition, or its boundaries cannot be represented and validated in the plane.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is outside the body.</exception>
    public (Brep Body, ImmutableArray<BrepFaceId> PlanarFaces) PromotePlanarFaces(ReadOnlySpan<BrepFaceId> faces,
        CancellationToken cancellationToken = default) =>
        PromotePlanarFaces(faces, double.PositiveInfinity, out _, cancellationToken);

    private (Brep Body, ImmutableArray<BrepFaceId> PlanarFaces) PromotePlanarFaces(ReadOnlySpan<BrepFaceId> faces,
        double maximumSupportShift, out double supportShift, CancellationToken cancellationToken)
    {
        supportShift = 0;
        if (faces.IsEmpty)
            return (this, []);
        var loopOwners = new int[_loops.Length];
        foreach (var face in _faces)
            foreach (var loop in face.Loops)
                loopOwners[loop.Index]++;

        BrepFace[]? updatedFaces = null;
        BrepLoop[]? updatedLoops = null;
        var visited = new HashSet<BrepFaceId>();
        var promoted = ImmutableArray.CreateBuilder<BrepFaceId>();
        foreach (var id in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var original = RequireFaceForQuery(id);
            if (!visited.Add(id) || original.Plane is not null || original.SurfaceLabel is not null ||
                original.ProceduralBlend is not null || original.ProceduralSweep is not null)
                continue;

            try
            {
                if (!TryPreparePlanarWall(original, loopOwners, maximumSupportShift, cancellationToken,
                    out var replacement, out var trims, out var shift))
                    continue;
                updatedFaces ??= (BrepFace[])_faces.Clone();
                updatedLoops ??= (BrepLoop[])_loops.Clone();
                updatedFaces[id.Index] = replacement;
                for (var j = 0; j < trims.Length; j++)
                    updatedLoops[original.Loops[j].Index] = trims[j];

                if (trims.Length > 1 && !HasValidHoles(updatedFaces, updatedLoops, id, cancellationToken))
                {
                    updatedFaces[id.Index] = original;
                    foreach (var loop in original.Loops)
                        updatedLoops[loop.Index] = _loops[loop.Index];
                    continue;
                }
                promoted.Add(id);
                supportShift = Math.Max(supportShift, shift);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                // An unevaluable face leaves the original chart in place.
                if (updatedFaces is not null && updatedLoops is not null)
                {
                    updatedFaces[id.Index] = original;
                    foreach (var loop in original.Loops)
                        updatedLoops[loop.Index] = _loops[loop.Index];
                }
            }
        }
        return promoted.Count == 0 ? (this, []) :
            (new(_vertices, _edges, updatedLoops!, updatedFaces!, _shells, _regions, _authoredRadialUses, tolerance: Tolerance),
                promoted.ToImmutable());
    }

    // Skin builders emit wall faces first, then any caps.
    internal Brep PromotePlanarSkinWalls(int wallCount, CancellationToken cancellationToken = default) =>
        PromotePlanarSkinWalls(wallCount, double.PositiveInfinity, out _, cancellationToken);

    internal Brep PromotePlanarSkinWalls(int wallCount, double maximumSupportShift,
        out double supportShift, CancellationToken cancellationToken)
    {
        var faces = new BrepFaceId[wallCount];
        for (var i = 0; i < faces.Length; i++)
            faces[i] = new(i);
        return PromotePlanarFaces(faces, maximumSupportShift, out supportShift, cancellationToken).Body;
    }

    private bool TryPreparePlanarWall(BrepFace source, int[] loopOwners, double maximumSupportShift,
        CancellationToken cancellationToken, out BrepFace replacement, out BrepLoop[] loops, out double shift)
    {
        replacement = source;
        loops = [];
        shift = 0;
        if (source.Loops.IsEmpty || !TryReadPlanarWallSupport(source.Surface, out var plane, out var domain, out shift) ||
            shift > maximumSupportShift)
            return false;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var ownLoops = source.Loops;
        loops = new BrepLoop[ownLoops.Length];
        for (var i = 0; i < ownLoops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = ownLoops[i];
            if (loopOwners[id.Index] != 1)
                return false;
            var original = _loops[id.Index];
            if (original.Vertex is { } vertex)
            {
                if (!TryReadPlanarWallUv(_vertices[vertex.Index].Point, plane, domain, Tolerance, out _))
                    return false;
                loops[i] = original;
                continue;
            }
            var trims = new BrepTrim[original.TrimCount];
            for (var j = 0; j < trims.Length; j++)
            {
                var trim = original.GetTrim(j);
                if (!TryProjectPlanarWallTrim(trim, plane, domain, out var uv))
                    return false;
                trims[j] = trim with { ParameterCurve = uv };
            }
            var rebuilt = new BrepLoop(trims);
            var expected = i == 0 ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
            if (ReadLoopOrientation(rebuilt, resolution, cancellationToken, requireConnected: true, out _) != expected)
                return false;
            loops[i] = rebuilt;
        }
        replacement = new(plane, domain, ownLoops.ToArray(), source.FirstSideIsReversed, source.MassAttribute);
        return true;
    }

    private bool TryProjectPlanarWallTrim(BrepTrim trim, PlanarSurface3d plane, Bounds2d bounds, [NotNullWhen(true)] out ICurve3d? uv)
    {
        uv = null;
        if (trim.Edge is not { } id)
        {
            if (trim.SingularVertex is not { } point ||
                !TryReadPlanarWallUv(_vertices[point.Index].Point, plane, bounds, Tolerance, out var projected))
                return false;
            var source = trim.ParameterCurve;
            var range = source is null ? new ParameterInterval(0, 1) : new(source.DomainStart, source.DomainEnd);
            uv = new BSplineCurve(1, [projected, projected], [range.Min, range.Min, range.Max, range.Max]);
            return true;
        }
        var edge = _edges[id.Index];
        var interval = edge.Interval;
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, interval) is not { } spatial)
            return false;
        var control = new Point3d[spatial.ControlPoints.Length];
        var tolerance = Math.Max(Tolerance, edge.Tolerance);
        for (var i = 0; i < control.Length; i++)
            if (!TryReadPlanarWallUv(spatial.ControlPoints[i], plane, bounds, tolerance, out control[i]))
                return false;
        var projectedSpline = BSplineCurve.FromControlNet(spatial.Degree, control, spatial.Knots, spatial.Weights);
        uv = interval.HasSameBounds(projectedSpline.DomainStart, projectedSpline.DomainEnd)
            ? projectedSpline : projectedSpline.Reparameterize(interval);
        return true;
    }

    private static bool TryReadPlanarWallUv(Point3d point, PlanarSurface3d plane, Bounds2d bounds,
        double tolerance, out Point3d uv)
    {
        var parameters = plane.GetParameters(point);
        uv = new(parameters.X, parameters.Y, 0);
        return uv.IsFinite && bounds.Contains(parameters) &&
            plane.Evaluate(parameters.X, parameters.Y).OffsetFrom(point).Length <= tolerance;
    }

    private static bool TryReadPlanarWallSupport(BSplineSurface surface, out PlanarSurface3d plane, out Bounds2d bounds,
        out double shift)
    {
        plane = null!;
        bounds = default;
        shift = 0;
        var chart = surface.ActiveSurfaceBounds;
        if (!surface.IsPlanar(out var support, out var deviation) ||
            !surface.TryEvaluateNormal(chart.U.Evaluate(.5), chart.V.Evaluate(.5), out var normal,
                SplineKnotSide.Left, SplineKnotSide.Left) ||
            Math.Abs(support.Normal.Dot(normal)) < .5)
            return false;
        var (nx, ny, nz) = (Math.Abs(support.Normal.X), Math.Abs(support.Normal.Y), Math.Abs(support.Normal.Z));
        var reference = ny < nx && ny <= nz ? new Vector3d(0, 1, 0) :
            nz < nx ? new Vector3d(0, 0, 1) : new Vector3d(1, 0, 0);
        if (!support.Normal.Cross(reference).TryUnitize(out var x))
            return false;
        var z = support.Normal.Dot(normal) > 0 ? support.Normal : support.Normal.Scale(-1);
        var y = z.Cross(x);
        plane = new(support.Origin, x, y);
        var extent = Bounds2d.Empty;
        foreach (var point in surface.ControlPoints)
            extent = extent.Include(plane.GetParameters(point));
        var margin = .01 * Math.Max(extent.Width, extent.Height);
        if (!(margin > 0 && double.IsFinite(margin)))
            return false;
        bounds = new(extent.Min.X - margin, extent.Min.Y - margin, extent.Max.X + margin, extent.Max.Y + margin);
        // The positive-weight net bounds the signed displacement across the entire old chart.
        shift = Math.BitIncrement(deviation + Math.ScaleB(1 + Math.Max(extent.Width, extent.Height), -46));
        return bounds.IsValid && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height) && double.IsFinite(shift);
    }

    private bool HasValidHoles(BrepFace[] faces, BrepLoop[] loops, BrepFaceId face, CancellationToken cancellationToken) =>
        new Brep(_vertices, _edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance)
            .CheckFaceLoops(face, checkIntersections: true, cancellationToken).Length == 0;
}
