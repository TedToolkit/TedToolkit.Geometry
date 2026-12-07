// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/enclosing.rs and the shell box walk in query/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const int MaximumEnclosingShellTests = 1 << 16;

    /// <summary>Measures an axis-aligned box of a face, wire, or vertex shell.</summary>
    /// <param name="shell">The shell in this snapshot.</param>
    /// <param name="mode">Whether to bound the support or compute trimmed extrema.</param>
    /// <param name="cancellationToken">Cancels the walk between entities.</param>
    /// <returns>The union of the shell's entity bounds.</returns>
    /// <remarks>For a loose face box with a linear parameter direction, edge and vertex tolerances expand their individual boxes.
    /// For a nonlinear support the body tolerance expands the support box.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The shell ID or bounds mode is invalid.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public Bounds3d GetShellBounds(BrepShellId shell, BrepBoundsMode mode = BrepBoundsMode.Loose,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)shell.Index >= _shells.Length)
            throw new ArgumentOutOfRangeException(nameof(shell));
        ValidateBoundsOptions(mode, Tolerance);

        var bounds = Bounds3d.Empty;
        var entity = GetShell(shell);
        if (entity.Vertex is { } point)
            return bounds.Include(GetVertex(point).Point);
        if (entity.Faces.IsEmpty)
        {
            foreach (var edge in entity.WireEdges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                bounds = bounds.Union(GetEdgeBounds(edge, mode));
            }
            return bounds;
        }

        foreach (var use in entity.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(use.Face);
            var tight = mode == BrepBoundsMode.Tight;
            if (tight || face.Surface.DegreeU != 1 && face.Surface.DegreeV != 1)
            {
                bounds = bounds.Union(GetFaceBounds(face, tight, Tolerance));
                continue;
            }
            var (vertices, edges) = GetFaceBoundary(face);
            foreach (var id in vertices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var vertex = GetVertex(id);
                bounds = bounds.Union(PadBounds(Bounds3d.Empty.Include(vertex.Point), vertex.Tolerance));
            }
            foreach (var edge in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                bounds = bounds.Union(PadBounds(GetEdgeBounds(edge, BrepBoundsMode.Tight), GetEdge(edge).Tolerance));
            }
        }
        return bounds;
    }

    /// <summary>Rotates each bounded region's shell list to start at a geometrically established enclosing shell.</summary>
    /// <param name="cancellationToken">Cancels bounding or containment classification.</param>
    /// <returns>The snapshot with enclosing shells first for the regions where every containment test passed.</returns>
    /// <remarks>Closed face shells are tried by decreasing box volume. Ties use the input order.
    /// Regions with no proven candidate keep their order. Topological entity IDs stay stable.</remarks>
    /// <exception cref="InvalidOperationException">The body needs more than 65,536 containment classifications.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public Brep OrderEnclosingShells(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var tests = 0;
        var regions = _regions;
        int[]? shellSides = null;
        ShellContainmentSearch? containment = null;
        for (var i = 0; i < _regions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = _regions[i];
            if (region.IsExterior || region.Shells.Length < 2)
                continue;

            shellSides ??= ReadFaceSideShells();
            var candidates = new List<(int Position, double Volume)>();
            for (var position = 0; position < region.Shells.Length; position++)
            {
                var id = region.Shells[position];
                if (!ReadMatedShells(id, shellSides).Any(mate => mate != id))
                    continue;
                try
                {
                    var box = GetShellBounds(id, cancellationToken: cancellationToken);
                    if (!box.IsInitial)
                    {
                        var size = box.Size;
                        candidates.Add((position, size.X * size.Y * size.Z));
                    }
                }
                catch (ArithmeticException)
                {
                    // A candidate without a usable box is omitted from the volume ranking.
                }
            }

            foreach (var (position, _) in candidates.OrderByDescending(candidate => candidate.Volume))
            {
                var candidate = region.Shells[position];
                var encloses = true;
                foreach (var other in region.Shells)
                {
                    if (candidate == other)
                        continue;
                    if (++tests > MaximumEnclosingShellTests)
                        throw new InvalidOperationException("Ordering the region shells exceeded the containment test limit.");
                    containment ??= new(this, cancellationToken);
                    if (containment.Classify(other, candidate) == BrepShellContainment.DirectlyInside)
                        continue;
                    encloses = false;
                    break;
                }
                if (!encloses)
                    continue;
                if (position > 0)
                {
                    if (ReferenceEquals(regions, _regions))
                        regions = (BrepRegion[])_regions.Clone();
                    regions[i] = new(region.IsExterior, [.. region.Shells[position..], .. region.Shells[..position]], region.IsVoid);
                }
                break;
            }
        }
        if (ReferenceEquals(regions, _regions))
            return this;

        var reordered = new Brep(_vertices, _edges, _loops, _faces, _shells, regions, _authoredRadialUses, tolerance: Tolerance);
        if (_authoredRadialUses is null)
            return reordered;
        var radial = (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
        var walked = reordered.WalkEdgeUses();
        for (var edge = 0; edge < radial.Length; edge++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (radial[edge] is not { Length: > 1 } cycle || walked[edge] is not { Count: > 0 } visits)
                continue;
            var primary = Array.IndexOf(cycle, visits[0]);
            if (primary > 0)
                radial[edge] = [.. cycle.AsSpan(primary), .. cycle.AsSpan(0, primary)];
        }
        return new(_vertices, _edges, _loops, _faces, _shells, regions, radial, tolerance: Tolerance);
    }
}
