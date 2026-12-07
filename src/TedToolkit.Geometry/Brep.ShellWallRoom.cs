// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the witness search and clearance certificate in SolidCore's offset/wall_room.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The result of searching for a cavity after an inward wall offset.</summary>
public enum ShellWallRoomStatus
{
    /// <summary>The search did not certify a witness.</summary>
    NotShown,
    /// <summary>A point with the required clearance was found.</summary>
    Room,
    /// <summary>Every face is open and no wall is offset.</summary>
    NoWalls,
    /// <summary>A face has no support with a measurable distance bound.</summary>
    Unmeasurable,
}

/// <summary>Reports the cavity search outcome and any certified clearance witness.</summary>
/// <param name="Status">The outcome of the search.</param>
/// <param name="Center">The witness in model coordinates when room is shown.</param>
/// <param name="Clearance">A lower bound on the witness's distance to every retained wall face.</param>
/// <param name="EntryGap">An upper bound on the unproved initial path length at the source face.</param>
/// <param name="UnmeasurableFace">The first face whose support cannot be measured.</param>
public readonly record struct ShellWallRoomResult(ShellWallRoomStatus Status, Point3d? Center = null,
    double Clearance = 0, double EntryGap = 0, BrepFaceId? UnmeasurableFace = null);

public sealed partial class Brep
{
    /// <summary>Searches for a point that an inward wall offset leaves inside a closed solid.</summary>
    /// <param name="wall">The finite positive inward wall thickness in model units.</param>
    /// <param name="openFaces">Faces that will be opened and need no wall clearance.</param>
    /// <param name="cancellationToken">Cancels solid validation, witness search and certification.</param>
    /// <returns>The outcome and a witness when room is shown.</returns>
    /// <remarks>Open faces still constrain the witness's path into the solid. A failed search leaves cavity
    /// existence undecided. The entry gap records the part of the first normal step outside its proved ball.</remarks>
    /// <exception cref="ArgumentException">The body is not a valid outward manifold solid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The wall is invalid or an open face ID is outside the body.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ShellWallRoomResult CheckShellWallRoom(double wall, ReadOnlySpan<BrepFaceId> openFaces = default,
        CancellationToken cancellationToken = default)
    {
        if (!(wall > 0 && double.IsFinite(wall)))
            throw new ArgumentOutOfRangeException(nameof(wall));
        var open = new bool[_faces.Length];
        foreach (var face in openFaces)
        {
            if ((uint)face.Index >= open.Length)
                throw new ArgumentOutOfRangeException(nameof(openFaces));
            open[face.Index] = true;
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid)
            throw new ArgumentException("Wall clearance requires a closed manifold solid.");
        for (var i = 0; i < _faces.Length; i++)
        {
            var bounds = _faces[i].Surface.ActiveSurfaceBounds;
            if (!(bounds.IsBounded && bounds.Width > 0 && bounds.Height > 0 && double.IsFinite(bounds.MaximumLength)))
                return new(ShellWallRoomStatus.Unmeasurable, UnmeasurableFace: new(i));
        }
        var solid = CheckOutwardSolid(cancellationToken: cancellationToken);
        if (!solid.IsOutward && (solid.Status != BrepSolidCheckStatus.VolumeUnavailable || !HasOutwardWallShells(cancellationToken)))
            throw new ArgumentException("Wall clearance requires a valid outward solid.");

        var all = new WallFace[_faces.Length];
        var walls = new List<WallFace>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                var id = new BrepFaceId(i);
                all[i] = new(id, GetFaceBounds(id, modelTolerance: Tolerance));
                if (!open[i])
                    walls.Add(all[i]);
            }
            catch (ArithmeticException)
            {
                return default;
            }
        }
        if (walls.Count == 0)
            return new(ShellWallRoomStatus.NoWalls);
        var margin = Math.Max(10 * Tolerance, .001 * wall);
        var need = wall + margin;
        return double.IsFinite(need) ? new WallRoomSearch(this, all, walls, wall, need, cancellationToken)
            .Find(Math.Max(margin, 1000 * Tolerance)) : default;
    }

    private bool HasOutwardWallShells(CancellationToken cancellationToken)
    {
        // After the solid's structural and gap checks, a curved shell may still be outside
        // the polynomial volume enclosure's scope. Read its orientation from the shell flux.
        var checkedShell = false;
        foreach (var region in _regions)
        {
            if (!region.IsExterior)
                continue;
            foreach (var shell in region.Shells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    if (GetShellVolumeSign(shell) <= 0)
                        return false;
                }
                catch (ArithmeticException)
                {
                    return false;
                }
                checkedShell = true;
            }
        }
        return checkedShell;
    }

    private readonly record struct WallFace(BrepFaceId Id, Bounds3d Bounds);
    private readonly record struct WallSample(Point3d Point, Vector3d Inward);

    private sealed class WallRoomSearch(Brep body, WallFace[] all, List<WallFace> walls, double wall, double need,
        CancellationToken cancellationToken)
    {
        internal ShellWallRoomResult Find(double initialRadius)
        {
            var samples = ReadSamples();
            foreach (var sample in samples)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (TryStepInward(sample, need, out var center, out _) && Nearest(walls, center) is { Distance: var distance } &&
                    distance >= need && Certify(sample.Point, [center]) is { Status: ShellWallRoomStatus.Room } result)
                    return result;
            }
            foreach (var sample in samples)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryStepInward(sample, initialRadius, out var center, out var radius))
                    continue;
                var chain = new List<Point3d>(49) { center };
                for (var i = 0; i < 48; i++)
                {
                    if (Nearest(walls, center) is not { } nearest || !(nearest.Distance > 0))
                        break;
                    if (nearest.Distance >= need)
                    {
                        var result = Certify(sample.Point, chain);
                        if (result.Status == ShellWallRoomStatus.Room)
                            return result;
                        break;
                    }
                    var next = center.Along(center.OffsetFrom(nearest.Point), .9 * radius / nearest.Distance);
                    if (!next.IsFinite || Nearest(all, next) is not { Distance: > 0 } inside ||
                        Nearest(walls, next) is not { } nextWall || nextWall.Distance <= nearest.Distance * (1 + 1e-9))
                        break;
                    center = next;
                    radius = inside.Distance;
                    chain.Add(center);
                }
            }
            return default;
        }

        private List<WallSample> ReadSamples()
        {
            const int grid = 5;
            const int maximum = 2048;
            var samples = new List<WallSample>();
            var sides = body.ReadOutwardSides();
            foreach (var entry in walls)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (sides[entry.Id.Index] is not { } reverse)
                    continue;
                var face = body.GetFace(entry.Id);
                try
                {
                    var region = new FaceUvRegion(body, face);
                    var domain = face.Surface.ActiveSurfaceBounds;
                    for (var i = 0; i < grid; i++)
                    for (var j = 0; j < grid; j++)
                    {
                        if (samples.Count == maximum)
                            return samples;
                        var uv = new Point2d(domain.U.Evaluate((i + .5) / grid), domain.V.Evaluate((j + .5) / grid));
                        if (!region.IsInterior(uv) || !face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal,
                                SplineKnotSide.Left, SplineKnotSide.Left))
                            continue;
                        samples.Add(new(face.Surface.Evaluate(uv.X, uv.Y), normal.Scale(reverse ? 1 : -1)));
                    }
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    // Other faces may still supply a usable starting point.
                }
            }
            return samples;
        }

        private bool TryStepInward(WallSample sample, double length, out Point3d center, out double radius)
        {
            center = sample.Point.Along(sample.Inward, length);
            radius = 0;
            if (!center.IsFinite || Nearest(all, center) is not { } nearest)
                return false;
            radius = nearest.Distance;
            return radius >= length * (1 - 1e-9);
        }

        private BrepClosestPoint? Nearest(IReadOnlyList<WallFace> faces, Point3d target)
        {
            BrepClosestPoint? best = null;
            var pointBox = new Bounds3d(target);
            foreach (var face in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (best is { } known && face.Bounds.MinimumDistanceTo(pointBox) >= known.Distance)
                    continue;
                try
                {
                    if (body.ClosestPointOnFace(face.Id, target, tolerance: 0) is { } next &&
                        double.IsFinite(next.Distance) && (best is null || next.Distance < best.Value.Distance))
                        best = next;
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    // The complete face list is still used by the proof.
                }
            }
            return best;
        }

        private ShellWallRoomResult Certify(Point3d sample, IReadOnlyList<Point3d> path)
        {
            var step = UpperDistance(sample, path[0]);
            if (!double.IsFinite(step))
                return default;
            var entry = Least(all, path[0], step);
            var gap = Math.Max(0, ((Interval)step).TightSubtract(entry).High);
            for (var i = 1; i < path.Count; i++)
            {
                step = UpperDistance(path[i - 1], path[i]);
                var target = step * (1 + 1e-6);
                if (!double.IsFinite(target) || Least(all, path[i - 1], target) <= step)
                    return default;
            }
            var center = path[^1];
            var clearance = Least(walls, center, need);
            if (!(clearance > wall))
                return default;
            if (body.ClassifyPoint(center, includeBoundary: false).Region is not { } region || body.Regions[region.Index].IsVoid)
                return default;
            return new(ShellWallRoomStatus.Room, center, clearance, gap);
        }

        private double Least(IReadOnlyList<WallFace> faces, Point3d target, double requested)
        {
            var lower = double.PositiveInfinity;
            foreach (var face in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    lower = Math.Min(lower, body.GetFaceDistanceLowerBound(face.Id, target, requested));
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    return 0;
                }
                if (lower == 0)
                    break;
            }
            return lower;
        }

        private static double UpperDistance(Point3d a, Point3d b) => a.TryGetDistance(b, out var distance)
            ? Math.BitIncrement(distance.Value + distance.ErrorBound)
            : double.PositiveInfinity;
    }
}
