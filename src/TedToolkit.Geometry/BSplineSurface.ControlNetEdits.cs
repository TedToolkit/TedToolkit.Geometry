// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts net_ties, move_cvs and move_net in SolidCore's b_spline_surface/net_ties.rs and solidcore-ops/src/surface_cvs.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A control point identified by its U and V indices.</summary>
public readonly record struct SurfaceControlPointIndex(int U, int V);

/// <summary>Replaces a surface control point with an absolute model-space position.</summary>
public readonly record struct SurfaceControlPointMove(SurfaceControlPointIndex Index, Point3d Position);

/// <summary>The influence of neighboring picks on a control point.</summary>
public enum SurfaceControlFalloffShape
{
    /// <summary>Decreases linearly with index distance.</summary>
    Linear,
    /// <summary>Uses a cubic smoothstep.</summary>
    Smooth,
}

/// <summary>Controls how many index steps around a selected point or line receive a displacement.</summary>
/// <param name="Radius">The maximum nonnegative index distance, with zero moving the selected points only.</param>
/// <param name="Shape">The falloff profile.</param>
public readonly record struct SurfaceControlFalloff(int Radius, SurfaceControlFalloffShape Shape = SurfaceControlFalloffShape.Linear);

public sealed partial class BSplineSurface
{
    /// <summary>Finds groups of control points that move together to preserve identified seams and poles.</summary>
    /// <param name="tolerance">The finite nonnegative distance between matching controls.</param>
    /// <returns>Groups ordered by their first member, with each group's points in control grid order.</returns>
    /// <remarks>Clamped opposite boundaries with pairwise matching positions tie their counterparts. A clamped
    /// boundary whose positions coincide ties the whole line. A point shared by several groups joins those groups.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public ImmutableArray<ImmutableArray<SurfaceControlPointIndex>> GetTiedControlPoints(double tolerance = 1e-5)
    {
        ValidateTieTolerance(tolerance);
        var parent = ReadControlPointTies(tolerance);
        var grouped = new SortedDictionary<int, ImmutableArray<SurfaceControlPointIndex>.Builder>();
        for (var i = 0; i < parent.Length; i++)
        {
            var root = FindControlRoot(parent, i);
            if (root == i)
                continue;
            if (!grouped.TryGetValue(root, out var group))
            {
                group = ImmutableArray.CreateBuilder<SurfaceControlPointIndex>();
                group.Add(Index(root));
                grouped.Add(root, group);
            }
            group.Add(Index(i));
        }
        return [.. grouped.Values.Select(group => group.ToImmutable())];

        SurfaceControlPointIndex Index(int flat) => new(flat / ControlPointCountV, flat % ControlPointCountV);
    }

    /// <summary>Sets selected control points and their tied groups to absolute positions.</summary>
    /// <param name="moves">Control point replacements in application order. The last move of a tied group wins.</param>
    /// <param name="tieTolerance">The finite nonnegative distance for reading ties on the input net.</param>
    /// <returns>The edited surface with the same knots, degrees and rational weights.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A point index or the tie tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">A replacement position is nonfinite.</exception>
    public BSplineSurface WithControlPointMoves(ReadOnlySpan<SurfaceControlPointMove> moves, double tieTolerance = 1e-5)
    {
        ValidateTieTolerance(tieTolerance);
        if (moves.IsEmpty)
            return this;
        var parent = ReadControlPointTies(tieTolerance);
        var target = new Dictionary<int, Point3d>();
        foreach (var move in moves)
        {
            var index = RequireControlIndex(move.Index, nameof(moves));
            if (!move.Position.IsFinite)
                throw new ArgumentException("Each replacement must be finite.", nameof(moves));
            target[FindControlRoot(parent, index)] = move.Position;
        }
        var points = (Point3d[])_controlPoints.Clone();
        for (var i = 0; i < points.Length; i++)
            if (target.TryGetValue(FindControlRoot(parent, i), out var replacement))
                points[i] = replacement;
        return CreateUnclamped(DegreeU, DegreeV, points, KnotsU, KnotsV, Weights);
    }

    /// <summary>Computes the influence of selected control points in U-major grid order, before applying seam and pole ties.</summary>
    /// <param name="selected">One or more control point indices.</param>
    /// <param name="falloff">The radius and shape measured by the larger of the U and V index differences.</param>
    /// <exception cref="ArgumentException">The selection is empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A point index or the falloff is invalid.</exception>
    public double[] GetControlPointInfluences(ReadOnlySpan<SurfaceControlPointIndex> selected, SurfaceControlFalloff falloff = default)
    {
        ValidateControlFalloff(falloff);
        if (selected.IsEmpty)
            throw new ArgumentException("Select at least one control point.", nameof(selected));
        var distance = new int[_controlPoints.Length];
        Array.Fill(distance, int.MaxValue);
        var queue = new Queue<int>();
        foreach (var pick in selected)
        {
            var index = RequireControlIndex(pick, nameof(selected));
            if (distance[index] == 0)
                continue;
            distance[index] = 0;
            queue.Enqueue(index);
        }
        var nv = ControlPointCountV;
        while (queue.TryDequeue(out var index) && distance[index] < falloff.Radius)
        {
            var u = index / nv;
            var v = index % nv;
            var next = distance[index] + 1;
            for (var i = Math.Max(0, u - 1); i <= Math.Min(ControlPointCountU - 1, u + 1); i++)
                for (var j = Math.Max(0, v - 1); j <= Math.Min(nv - 1, v + 1); j++)
                {
                    var neighbor = i * nv + j;
                    if (distance[neighbor] != int.MaxValue)
                        continue;
                    distance[neighbor] = next;
                    queue.Enqueue(neighbor);
                }
        }
        return Array.ConvertAll(distance, d => ControlInfluence(d, falloff));
    }

    /// <summary>Computes the influence of selected control lines in U-major grid order, before applying ties.</summary>
    /// <param name="fixedAxis">U selects rows and V selects columns.</param>
    /// <param name="selected">One or more indices along the fixed axis.</param>
    /// <param name="falloff">The radius and shape measured along the fixed index axis.</param>
    /// <exception cref="ArgumentException">The selection is empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis, an index or the falloff is invalid.</exception>
    public double[] GetControlLineInfluences(SurfaceParameterAxis fixedAxis, ReadOnlySpan<int> selected, SurfaceControlFalloff falloff = default)
    {
        ValidateControlFalloff(falloff);
        if (fixedAxis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(fixedAxis));
        if (selected.IsEmpty)
            throw new ArgumentException("Select at least one control line.", nameof(selected));
        var alongU = fixedAxis == SurfaceParameterAxis.U;
        var length = alongU ? ControlPointCountU : ControlPointCountV;
        var distance = new int[length];
        Array.Fill(distance, int.MaxValue);
        foreach (var index in selected)
        {
            if ((uint)index >= length)
                throw new ArgumentOutOfRangeException(nameof(selected));
            distance[index] = 0;
        }
        var nearest = length;
        for (var i = 0; i < length; i++)
            distance[i] = nearest = Math.Min(distance[i], Math.Min(nearest + 1, length));
        nearest = length;
        for (var i = length - 1; i >= 0; i--)
            distance[i] = nearest = Math.Min(distance[i], Math.Min(nearest + 1, length));
        var influences = Array.ConvertAll(distance, d => ControlInfluence(d, falloff));
        var result = new double[_controlPoints.Length];
        for (var i = 0; i < ControlPointCountU; i++)
            for (var j = 0; j < ControlPointCountV; j++)
                result[i * ControlPointCountV + j] = influences[alongU ? i : j];
        return result;
    }

    /// <summary>Displaces selected control points and their neighbors while preserving tied groups.</summary>
    /// <param name="selected">The selected control points.</param>
    /// <param name="displacement">The finite displacement of a fully selected control point.</param>
    /// <param name="falloff">The influence of the selection on nearby indices.</param>
    /// <param name="tieTolerance">The finite nonnegative distance for reading ties on the input net.</param>
    /// <returns>The edited surface. Tied points receive the greatest influence in their group.</returns>
    public BSplineSurface MoveControlPoints(ReadOnlySpan<SurfaceControlPointIndex> selected, Vector3d displacement,
        SurfaceControlFalloff falloff = default, double tieTolerance = 1e-5) =>
        DisplaceControlNet(GetControlPointInfluences(selected, falloff), displacement, tieTolerance);

    /// <summary>Displaces selected control lines and their neighbors while preserving tied groups.</summary>
    /// <param name="fixedAxis">U selects rows and V selects columns.</param>
    /// <param name="selected">The selected line indices.</param>
    /// <param name="displacement">The finite displacement of a fully selected line.</param>
    /// <param name="falloff">The influence across neighboring lines.</param>
    /// <param name="tieTolerance">The finite nonnegative distance for reading ties on the input net.</param>
    /// <returns>The edited surface. Tied points receive the greatest influence in their group.</returns>
    public BSplineSurface MoveControlLines(SurfaceParameterAxis fixedAxis, ReadOnlySpan<int> selected, Vector3d displacement,
        SurfaceControlFalloff falloff = default, double tieTolerance = 1e-5) =>
        DisplaceControlNet(GetControlLineInfluences(fixedAxis, selected, falloff), displacement, tieTolerance);

    internal BSplineSurface DisplaceControlNet(double[] influences, Vector3d displacement, double tolerance)
    {
        ValidateTieTolerance(tolerance);
        if (!displacement.IsFinite)
            throw new ArgumentException("The displacement must be finite.", nameof(displacement));
        var parent = ReadControlPointTies(tolerance);
        for (var i = 0; i < influences.Length; i++)
        {
            var root = FindControlRoot(parent, i);
            influences[root] = Math.Max(influences[root], influences[i]);
        }
        var points = (Point3d[])_controlPoints.Clone();
        for (var i = 0; i < points.Length; i++)
        {
            var influence = influences[parent[i]];
            if (influence == 0)
                continue;
            points[i] = points[i].Along(displacement, influence);
            if (!points[i].IsFinite)
                throw new ArithmeticException("The displaced control point exceeds the finite coordinate range.");
        }
        return CreateUnclamped(DegreeU, DegreeV, points, KnotsU, KnotsV, Weights);
    }

    private int[] ReadControlPointTies(double tolerance)
    {
        var parent = Enumerable.Range(0, _controlPoints.Length).ToArray();
        var (nu, nv) = (ControlPointCountU, ControlPointCountV);
        if (IsClamped(KnotsU, DegreeU, nu))
            TieBoundaries((nu - 1) * nv, nv, 1);
        if (IsClamped(KnotsV, DegreeV, nv))
            TieBoundaries(nv - 1, nu, nv);
        return parent;

        void TieBoundaries(int far, int length, int step)
        {
            var seam = true;
            var firstPole = true;
            var lastPole = true;
            for (var i = 0; i < length; i++)
            {
                var index = i * step;
                seam = seam && Same(index, far + index);
                firstPole = firstPole && Same(0, index);
                lastPole = lastPole && Same(far, far + index);
            }
            for (var i = 0; i < length; i++)
            {
                var index = i * step;
                if (seam)
                    Union(index, far + index);
                if (firstPole)
                    Union(0, index);
                if (lastPole)
                    Union(far, far + index);
            }
        }

        bool Same(int a, int b) => _controlPoints[a].OffsetFrom(_controlPoints[b]).Length <= tolerance;

        void Union(int a, int b)
        {
            var first = FindControlRoot(parent, a);
            var second = FindControlRoot(parent, b);
            parent[Math.Max(first, second)] = Math.Min(first, second);
        }
    }

    private static bool IsClamped(ReadOnlySpan<double> knots, int degree, int count) => knots[0] == knots[degree] && knots[^1] == knots[count];

    private static int FindControlRoot(int[] parent, int index)
    {
        var root = index;
        while (parent[root] != root)
            root = parent[root];
        while (parent[index] != index)
        {
            var next = parent[index];
            parent[index] = root;
            index = next;
        }
        return root;
    }

    private int RequireControlIndex(SurfaceControlPointIndex index, string name) =>
        (uint)index.U < ControlPointCountU && (uint)index.V < ControlPointCountV ? index.U * ControlPointCountV + index.V :
            throw new ArgumentOutOfRangeException(name, "A control point index is outside the grid.");

    private static void ValidateTieTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static void ValidateControlFalloff(SurfaceControlFalloff falloff)
    {
        if (falloff.Radius < 0 || falloff.Shape is not (SurfaceControlFalloffShape.Linear or SurfaceControlFalloffShape.Smooth))
            throw new ArgumentOutOfRangeException(nameof(falloff));
    }

    private static double ControlInfluence(int distance, SurfaceControlFalloff falloff)
    {
        if (distance == int.MaxValue || distance > falloff.Radius)
            return 0;
        var fraction = distance / (falloff.Radius + 1d);
        return falloff.Shape == SurfaceControlFalloffShape.Linear ? 1 - fraction : 1 - fraction * fraction * (3 - 2 * fraction);
    }
}
