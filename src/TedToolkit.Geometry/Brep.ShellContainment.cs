// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts is_inner_shell_of in topology/shell.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of searching for a shell's direct container.</summary>
public enum BrepShellContainment
{
    /// <summary>No simple ray crossing sequence could decide the relationship.</summary>
    Undetermined,
    /// <summary>The supplied container is open or differs from the container found by the ray.</summary>
    Outside,
    /// <summary>The parent shell or exterior region directly contains this shell.</summary>
    DirectlyInside,
}

public sealed partial class Brep
{
    /// <summary>Determines whether a shell lies directly inside another shell or the exterior.</summary>
    /// <param name="inner">The shell to locate.</param>
    /// <param name="outer">A closed parent shell, or null for the exterior region.</param>
    /// <param name="cancellationToken">Cancels the sampling and crossing searches.</param>
    /// <returns>The direct containment decision from a simple ray crossing sequence.</returns>
    /// <remarks>The search samples trimmed face interiors, the first wire edge, or a shell vertex.
    /// A ray with a tangent, boundary, or coincident hit leaves that sample unresolved.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A shell ID is outside this body.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public BrepShellContainment ClassifyShellContainment(BrepShellId inner, BrepShellId? outer,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)inner.Index >= _shells.Length)
            throw new ArgumentOutOfRangeException(nameof(inner));
        if (outer is { } parent && (uint)parent.Index >= _shells.Length)
            throw new ArgumentOutOfRangeException(nameof(outer));
        return new ShellContainmentSearch(this, cancellationToken).Classify(inner, outer);
    }

    internal Brep AssignExteriorComponentsIn(HashSet<BrepRegionId> closedRegions)
    {
        var exterior = Array.FindIndex(_regions, region => region.IsExterior);
        if (exterior < 0)
            return this;
        var outside = _regions[exterior];
        ShellContainmentSearch? search = null;
        BrepShell[]? shells = null;
        var additions = new Dictionary<BrepRegionId, List<BrepShellId>>();
        var moved = new HashSet<BrepShellId>();
        foreach (var id in outside.Shells)
        {
            var shell = GetShell(id);
            if (!shell.Faces.IsEmpty)
                continue;
            search ??= new(this, CancellationToken.None);
            if (!search.TryFindContainer(id, out var container) || container is not { } boundary)
                continue;
            var region = GetShell(boundary).Region;
            if (!closedRegions.Contains(region))
                continue;
            shells ??= (BrepShell[])_shells.Clone();
            shells[id.Index] = new(region, [], shell.WireEdges.ToArray(), shell.Vertex);
            if (!additions.TryGetValue(region, out var members))
                additions.Add(region, members = []);
            members.Add(id);
            moved.Add(id);
        }
        if (shells is null)
            return this;
        var regions = (BrepRegion[])_regions.Clone();
        regions[exterior] = new(true, outside.Shells.ToArray().Where(id => !moved.Contains(id)).ToArray());
        foreach (var (id, members) in additions)
        {
            var region = _regions[id.Index];
            regions[id.Index] = new(region.IsExterior, [.. region.Shells, .. members], region.IsVoid);
        }
        return new(_vertices, _edges, _loops, _faces, shells, regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private sealed class ShellContainmentSearch(Brep body, CancellationToken cancellationToken)
    {
        private static readonly Vector3d[] PointDirections = [new(1, .31, .57), new(-.47, 1, .23), new(.37, -.53, -1)];
        private static readonly (double Station, double Offset)[] FaceSamples = [(.5, .45), (.27, .37), (.71, .64)];
        private readonly int[] _sideShells = body.ReadFaceSideShells();
        private readonly FaceUvRegion?[] _domains = new FaceUvRegion?[body._faces.Length];
        private Bounds3d? _bounds;

        internal BrepShellContainment Classify(BrepShellId inner, BrepShellId? outer)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (outer is { } parent && (parent == inner || !HasClosedBoundary(body.GetShell(parent))))
                return BrepShellContainment.Outside;
            return TryFindContainer(inner, out var container)
                ? container == outer ? BrepShellContainment.DirectlyInside : BrepShellContainment.Outside
                : BrepShellContainment.Undetermined;
        }

        internal bool TryFindContainer(BrepShellId inner, out BrepShellId? container)
        {
            cancellationToken.ThrowIfCancellationRequested();
            container = null;
            try
            {
                _bounds ??= ReadBounds();
                var shell = body.GetShell(inner);
                foreach (var use in shell.Faces)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var domain = GetDomain(use.Face.Index);
                    var surface = body.GetFace(use.Face).Surface;
                    foreach (var (station, offset) in FaceSamples)
                    {
                        var parameters = domain.FirstInteriorIsocurveSample(false, domain.Domain.V.Evaluate(station), offset, domain.Domain) ??
                            domain.FirstInteriorIsocurveSample(true, domain.Domain.U.Evaluate(station), offset, domain.Domain);
                        if (parameters is not { } uv || !surface.TryEvaluateNormal(uv.X, uv.Y, out var normal))
                            continue;
                        var point = surface.Evaluate(uv.X, uv.Y);
                        if (TryReadContainer(point, use.IsReversed ? normal.Scale(-1) : normal, use.Face, out container))
                            return true;
                    }
                    if (body.TryGetFaceInteriorPoint(use.Face, out var sample) &&
                        surface.TryEvaluateNormal(sample.SurfaceParameters.X, sample.SurfaceParameters.Y, out var fallback))
                    {
                        if (TryReadContainer(sample.Point, use.IsReversed ? fallback.Scale(-1) : fallback, use.Face, out container))
                            return true;
                    }
                }

                if (shell.Vertex is { } vertex)
                {
                    var point = body.GetVertex(vertex).Point;
                    foreach (var direction in PointDirections)
                        if (TryReadContainer(point, direction, null, out container))
                            return true;
                }
                else if (shell.Faces.IsEmpty && !shell.WireEdges.IsEmpty)
                {
                    var edge = body.GetEdge(shell.WireEdges[0]);
                    for (var i = 0; i < PointDirections.Length; i++)
                    {
                        var point = edge.Curve.Evaluate(edge.Interval.Evaluate((i + 1) / 4d));
                        if (TryReadContainer(point, PointDirections[i], null, out container))
                            return true;
                    }
                }
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return false;
            }
            return false;
        }

        internal bool HasClosedBoundary(BrepShell shell)
        {
            if (shell.Faces.IsEmpty)
                return false;
            var orientation = new Dictionary<BrepEdgeId, int>();
            var separates = false;
            foreach (var use in shell.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var side = 2 * use.Face.Index;
                if (_sideShells[side] == _sideShells[side + 1])
                    continue;
                separates = true;
                foreach (var loop in body.GetFace(use.Face).Loops)
                    foreach (var edge in body.GetLoop(loop).Edges)
                        orientation[edge.Edge] = orientation.GetValueOrDefault(edge.Edge) +
                            (edge.IsReversed == use.IsReversed ? 1 : -1);
            }
            return separates && orientation.Values.All(balance => balance == 0);
        }

        private Bounds3d ReadBounds()
        {
            var bounds = Bounds3d.Empty;
            foreach (var vertex in body._vertices)
                bounds = bounds.Include(vertex.Point);
            foreach (var face in body._faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var point in face.Surface.ControlPoints)
                    bounds = bounds.Include(point);
            }
            return bounds;
        }

        private FaceUvRegion GetDomain(int face) => _domains[face] ??= new FaceUvRegion(body, body._faces[face]);

        private bool TryReadContainer(Point3d origin, Vector3d direction, BrepFaceId? source, out BrepShellId? container)
        {
            container = null;
            if (!TryReadCrossings(origin, direction, source, null, out var crossings))
                return false;
            var stack = new List<int>();
            foreach (var (_, leaving, entering) in crossings)
            {
                Toggle(leaving);
                Toggle(entering);
            }
            if (stack.Count != 0)
                container = new(stack[0]);
            return true;

            void Toggle(int shell)
            {
                if (stack.Count != 0 && stack[^1] == shell)
                    stack.RemoveAt(stack.Count - 1);
                else
                    stack.Add(shell);
            }
        }

        internal bool TryReadBoundaryParity(Point3d origin, Vector3d direction, BrepFaceId? source,
            int[] boundaryFaces, out bool odd)
        {
            var found = TryReadCrossings(origin, direction, source, boundaryFaces, out var crossings);
            odd = found && crossings.Count % 2 != 0;
            return found;
        }

        private bool TryReadCrossings(Point3d origin, Vector3d direction, BrepFaceId? source, int[]? boundaryFaces,
            out List<(double Distance, int Leaving, int Entering)> crossings)
        {
            cancellationToken.ThrowIfCancellationRequested();
            crossings = [];
            if (!origin.IsFinite || !direction.TryNormalizeDirection(out var unit))
                return false;
            var bounds = _bounds ??= ReadBounds();
            // A ray leaving a supporting side of the control hull starts in the exterior.
            if (origin.X <= bounds.Min.X && unit.X < 0 || origin.X >= bounds.Max.X && unit.X > 0 ||
                origin.Y <= bounds.Min.Y && unit.Y < 0 || origin.Y >= bounds.Max.Y && unit.Y > 0 ||
                origin.Z <= bounds.Min.Z && unit.Z < 0 || origin.Z >= bounds.Max.Z && unit.Z > 0)
                return true;
            var ray = new Line3d(origin, unit);
            var tolerance = RayEffectiveZero * (1 + bounds.Size.Length) +
                16 * (Math.BitIncrement(1d) - 1d) * origin.MaximumMagnitude;
            if (!double.IsFinite(tolerance))
                return false;
            if (GetRaySearchLimit(ray, bounds, tolerance) is not { } distance || distance <= 0)
                return true;
            var range = new ParameterInterval(0, distance);
            for (var candidate = 0; candidate < (boundaryFaces?.Length ?? body._faces.Length); candidate++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var i = boundaryFaces is null ? candidate : boundaryFaces[candidate];
                var forward = _sideShells[2 * i];
                var reverse = _sideShells[2 * i + 1];
                if (forward < 0 || reverse < 0)
                    return false;
                if (forward == reverse && boundaryFaces is null)
                    continue;

                var region = GetDomain(i);
                var surface = body._faces[i].Surface;
                var hits = IntersectFace(surface, region, ray, tolerance, range, tolerance, region.Domain);
                if (hits.Overlaps.Length != 0)
                    return false;
                foreach (var hit in hits.Points)
                {
                    var station = ray.ClosestParameterTo(hit.SurfacePoint);
                    if (station <= tolerance && source?.Index == i)
                        continue;
                    var uv = hit.SurfaceParameters;
                    if (!(station > tolerance) || !region.IsInterior(uv) ||
                        !surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, hit.SurfaceUSide, hit.SurfaceVSide))
                        return false;
                    var dot = normal.Dot(unit);
                    if (Math.Abs(dot) <= RayAngularZero)
                        return false;
                    crossings.Add(dot < 0 ? (station, forward, reverse) : (station, reverse, forward));
                }
            }

            crossings.Sort((a, b) => a.Distance.CompareTo(b.Distance));
            var previous = 0d;
            foreach (var (station, _, _) in crossings)
            {
                if (station - previous <= tolerance)
                    return false;
                previous = station;
            }
            return true;
        }
    }
}
