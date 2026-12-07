// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the milling accessibility analysis in SolidCore's eval/machinability.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A concave cylindrical wall approached along its axis.</summary>
/// <param name="Face">The supporting face.</param>
/// <param name="Radius">The inside radius.</param>
/// <param name="Axis">The cylinder's unit axis.</param>
/// <param name="Setup">The first setup aligned with the cylinder axis.</param>
/// <param name="Depth">The axial span of the wall.</param>
/// <param name="At">A representative point on its boundary.</param>
public readonly record struct MachinabilityRound(BrepFaceId Face, double Radius, Vector3d Axis, int Setup, double Depth, Point3d At);

/// <summary>A sharp inside edge between two planar walls.</summary>
/// <param name="Edge">The shared straight edge.</param>
/// <param name="FirstFace">The first incident wall.</param>
/// <param name="SecondFace">The second incident wall.</param>
/// <param name="Setup">The first setup along the edge.</param>
/// <param name="Length">The length of the edge.</param>
/// <param name="At">The edge midpoint.</param>
public readonly record struct MachinabilityCorner(BrepEdgeId Edge, BrepFaceId FirstFace, BrepFaceId SecondFace,
    int Setup, double Length, Point3d At);

/// <summary>A measured face that has no accessible setup.</summary>
/// <param name="Face">The unreachable face.</param>
/// <param name="At">A representative point on its boundary.</param>
public readonly record struct MachinabilityUndercut(BrepFaceId Face, Point3d At);

/// <summary>A pair of opposed planar faces whose overlapping wall is thinner than requested.</summary>
/// <param name="FirstFace">The first face of the wall.</param>
/// <param name="SecondFace">The opposing face.</param>
/// <param name="Thickness">The measured thickness along the face normals.</param>
/// <param name="At">A witness halfway between both faces.</param>
public readonly record struct MachinabilityThinWall(BrepFaceId FirstFace, BrepFaceId SecondFace, double Thickness, Point3d At);

/// <summary>Geometric accessibility and wall findings for a list of milling setup directions.</summary>
/// <param name="Setups">The unit directions in input order.</param>
/// <param name="ShadowsChecked">Whether the ray pass was enabled and the rays it tried were resolved.</param>
/// <param name="ThinWallsChecked">Whether the wall search completed within its geometric work limits.</param>
/// <param name="Rounds">The axial concave cylindrical walls, in face order.</param>
/// <param name="Corners">The sharp inside edges, in edge order.</param>
/// <param name="Undercuts">The unreachable supported faces, in face order.</param>
/// <param name="ThinWalls">The measured thin-wall pairs in face order.</param>
public sealed record MachinabilityReport(ImmutableArray<Vector3d> Setups, bool ShadowsChecked, bool ThinWallsChecked,
    ImmutableArray<MachinabilityRound> Rounds, ImmutableArray<MachinabilityCorner> Corners,
    ImmutableArray<MachinabilityUndercut> Undercuts, ImmutableArray<MachinabilityThinWall> ThinWalls);

public sealed partial class Brep
{
    private const double MachiningParallel = 1 - 1e-9;
    private const double MachiningBack = 1e-6;
    private const double MachiningSag = 1e-3;
    private const double MachiningLevel = 1e-6;
    private const double MachiningRayOffset = 1e-3;

    /// <summary>Measures geometric obstacles and minimum wall clearances for the supplied milling directions.</summary>
    /// <param name="setups">One to 64 finite, nonzero directions from the workpiece toward the cutter.</param>
    /// <param name="minimumWall">The finite wall-thickness threshold in model units, from zero through one million.</param>
    /// <param name="cancellationToken">Cancels edge sampling, ray searches and wall checks.</param>
    /// <returns>The findings and flags indicating the shadow and wall coverage.</returns>
    /// <remarks>Face orientation is judged on affine planes and named cylinders. A shadow ray must clear every
    /// required face before a cross-axis setup can remove an inside-corner finding. Unsupported face orientations
    /// are omitted from the findings.</remarks>
    /// <exception cref="ArgumentException">A direction has no finite unit vector.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The number of setups, number of faces or wall threshold exceeds the supported range.</exception>
    public MachinabilityReport AnalyzeMachinability(ReadOnlySpan<Vector3d> setups, double minimumWall,
        CancellationToken cancellationToken = default)
    {
        if (setups.Length is < 1 or > 64)
            throw new ArgumentOutOfRangeException(nameof(setups));
        if (!(minimumWall >= 0 && minimumWall <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(minimumWall));
        if (_faces.Length > 20_000)
            throw new ArgumentOutOfRangeException(nameof(Faces), "Machinability supports at most 20,000 faces.");

        cancellationToken.ThrowIfCancellationRequested();
        var units = new Vector3d[setups.Length];
        for (var i = 0; i < setups.Length; i++)
            if (!setups[i].TryNormalizeDirection(out units[i]))
                throw new ArgumentException("Every setup requires a finite, nonzero direction.", nameof(setups));

        var sample = new Point3d[_edges.Length][];
        var lowest = new double[units.Length];
        Array.Fill(lowest, double.PositiveInfinity);
        for (var i = 0; i < sample.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                sample[i] = SampleEdgeBySag(new(i), MachiningSag).Select(entry => entry.Point).ToArray();
            }
            catch (Exception failure) when (failure is ArithmeticException or NotSupportedException)
            {
                sample[i] = [];
            }

            foreach (var point in sample[i])
                for (var j = 0; j < units.Length; j++)
                    lowest[j] = Math.Min(lowest[j], point.GetSignedProjection(default, units[j]));
        }

        var searchShadows = (long)_faces.Length * _faces.Length * units.Length <= 2_000_000;
        var ray = searchShadows ? PrepareRayQueries() : null;
        var shadows = searchShadows;
        var outward = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        var faces = new MachiningFace?[_faces.Length];
        var rounds = ImmutableArray.CreateBuilder<MachinabilityRound>();
        var undercuts = ImmutableArray.CreateBuilder<MachinabilityUndercut>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (outward[i] is not { } reverse)
                continue;
            var points = ReadMachiningBoundary(_faces[i], sample);
            if (points.Length == 0)
                continue;

            var plane = ReadDogboneOutward(id, outward);
            var cylinder = plane.HasValue ? null : _faces[i].SurfaceLabel as CylinderFaceLabel;
            if (!plane.HasValue && (cylinder is null || !(cylinder.Radius > 0 && double.IsFinite(cylinder.Radius))))
                continue;
            var sight = ray is not null || cylinder is not null ? ReadMachiningSight(id, reverse) : null;
            var sign = 0;
            if (cylinder is not null)
            {
                var normalAt = sight?.Normal;
                var at = sight?.Point;
                if (!normalAt.HasValue || !at.HasValue)
                {
                    var middle = _faces[i].Surface.ActiveSurfaceBounds.Midpoint;
                    if (!TryGetFaceNormalAtUv(new(id, reverse), middle, out var certified))
                        continue;
                    normalAt = certified.Direction;
                    at = _faces[i].Surface.Evaluate(middle.X, middle.Y);
                }

                if (!TryRadial(cylinder.Frame, at.Value, out var radial))
                    continue;
                sign = radial.Dot(normalAt.Value) < 0 ? -1 : 1;
            }

            var least = new double[units.Length];
            Array.Fill(least, double.PositiveInfinity);
            foreach (var point in points)
            {
                Vector3d? normal = plane;
                if (cylinder is not null && TryRadial(cylinder.Frame, point, out var radial))
                    normal = radial.Scale(sign);
                if (normal is not { } n)
                    continue;
                for (var j = 0; j < units.Length; j++)
                    least[j] = Math.Min(least[j], n.Dot(units[j]));
            }
            if (least.Any(value => !double.IsFinite(value)))
                continue;

            var reach = new (bool Reached, bool Proven)[units.Length];
            for (var j = 0; j < units.Length; j++)
            {
                var direction = units[j];
                if (plane is { } n && n.Dot(direction) <= -MachiningParallel &&
                    points[0].GetSignedProjection(default, direction) <= lowest[j] + MachiningLevel)
                {
                    reach[j] = (true, true);
                    continue;
                }
                if (least[j] < -MachiningBack)
                    continue;
                reach[j] = (true, false);
                if (ray is null || sight is not { } view)
                    continue;
                try
                {
                    var clear = !ray.FindFaceHits(view.Point.Along(view.Normal, MachiningRayOffset), direction)
                        .Any(hit => hit.Distance >= MachiningLevel);
                    reach[j] = (clear, clear);
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    shadows = false;
                }
            }

            var representative = RepresentMachiningFace(points);
            faces[i] = new(points, plane, reach);
            if (!reach.Any(hit => hit.Reached))
                undercuts.Add(new(id, representative));
            if (cylinder is not null && sign < 0 && AlongMachiningSetup(cylinder.Frame.ZAxis, units) is { } setup &&
                !HasMachiningSeam(_faces[i]) && !MachiningSetupClears(cylinder.Frame.ZAxis, units, reach))
            {
                var levels = MachiningExtent(points, cylinder.Frame.ZAxis);
                var depth = levels.Length;
                if (depth > MachiningLevel)
                    rounds.Add(new(id, cylinder.Radius, cylinder.Frame.ZAxis, setup, depth, representative));
            }
        }

        var corners = ReadMachiningCorners(faces, outward, units, cancellationToken);
        var (thin, checkedWalls) = ReadMachiningThinWalls(faces, minimumWall, cancellationToken);
        return new(ImmutableArray.CreateRange(units), shadows, checkedWalls, rounds.ToImmutable(),
            corners, undercuts.ToImmutable(), thin);

        (Point3d Point, Vector3d Normal)? ReadMachiningSight(BrepFaceId face, bool reverse)
        {
            try
            {
                return TryGetFaceInteriorPoint(face, out var inside) &&
                    TryGetFaceNormalAtUv(new(face, reverse), inside.SurfaceParameters, out var normal)
                    ? (inside.Point, normal.Direction) : null;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }
    }

    private sealed record MachiningFace(Point3d[] Boundary, Vector3d? Plane, (bool Reached, bool Proven)[] Reach);

    private static bool TryRadial(Frame3d frame, Point3d point, out Vector3d radial)
    {
        var delta = point.OffsetFrom(frame.Origin);
        var axis = frame.ZAxis;
        return delta.Subtract(axis.Scale(delta.Dot(axis))).TryNormalizeDirection(out radial);
    }

    private Point3d[] ReadMachiningBoundary(BrepFace face, Point3d[][] samples)
    {
        var boundary = new List<Point3d>();
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            if (loop.Vertex is { } point)
                boundary.Add(GetVertex(point).Point);
            foreach (var trim in loop.Edges)
                boundary.AddRange(samples[trim.Edge.Index]);
        }
        return boundary.ToArray();
    }

    private bool HasMachiningSeam(BrepFace face)
    {
        var seen = new HashSet<BrepEdgeId>();
        foreach (var id in face.Loops)
            foreach (var use in GetLoop(id).Edges)
                if (!seen.Add(use.Edge))
                    return true;
        return false;
    }

    private static Point3d RepresentMachiningFace(Point3d[] samples)
    {
        var first = samples[0];
        Vector3d sum = default;
        foreach (var point in samples)
            sum = sum.Add(point.OffsetFrom(first).Scale(1d / samples.Length));
        var mean = first.Along(sum, 1);
        var best = first;
        var distance = best.OffsetFrom(mean).Length;
        foreach (var point in samples)
        {
            var at = point.OffsetFrom(mean).Length;
            if (at < distance)
                (best, distance) = (point, at);
        }
        return best;
    }

    private static ParameterInterval MachiningExtent(Point3d[] boundary, Vector3d axis)
    {
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var point in boundary)
        {
            var at = point.GetSignedProjection(default, axis);
            low = Math.Min(low, at);
            high = Math.Max(high, at);
        }
        return new(low, high);
    }

    private static int? AlongMachiningSetup(Vector3d direction, Vector3d[] setups)
    {
        for (var i = 0; i < setups.Length; i++)
            if (Math.Abs(direction.Dot(setups[i])) >= MachiningParallel)
                return i;
        return null;
    }

    private static bool MachiningSetupClears(Vector3d direction, Vector3d[] setups, (bool Reached, bool Proven)[] first,
        (bool Reached, bool Proven)[]? second = null)
    {
        for (var i = 0; i < setups.Length; i++)
            if (first[i].Proven && (second is null || second[i].Proven) && Math.Abs(direction.Dot(setups[i])) < MachiningParallel)
                return true;
        return false;
    }
}
