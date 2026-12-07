// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts weld_vertices and faceted_shell in step-export/src/lib.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>Controls closure checks for STEP faceted geometry.</summary>
public enum StepFacetedMode
{
    /// <summary>Requires one declared closed shell and two polygon uses for every welded edge.</summary>
    RequireClosedShell,

    /// <summary>Writes the supplied polygons and combines their shells into one faceted representation, including open boundaries.</summary>
    AllowOpenShells,
}

public sealed partial class StepGeometryWriter
{
    /// <summary>The model-space vertex welding distance for a faceted body, in millimeters.</summary>
    public const double FacetedWeldToleranceMillimeters = 1e-6;

    /// <summary>Adds a faceted B-rep whose polygon loops share welded Cartesian points.</summary>
    /// <param name="body">The indexed polygonal body in millimeters.</param>
    /// <param name="mode">Whether open boundaries and multiple input shells are permitted.</param>
    /// <returns>The faceted representation item and polygon face IDs.</returns>
    /// <remarks>In both modes the item has one <c>CLOSED_SHELL</c>, as required by <c>FACETED_BREP</c>.
    /// With <see cref="StepFacetedMode.AllowOpenShells"/>, the polygons may still describe open geometry.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">A vertex, index, bound or shell is invalid for the chosen mode.</exception>
    public StepBrepItems AddFacetedBody(StepFacetedBody body, StepFacetedMode mode = StepFacetedMode.RequireClosedShell)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (mode is not (StepFacetedMode.RequireClosedShell or StepFacetedMode.AllowOpenShells))
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (body.Name is null || body.Vertices.IsDefaultOrEmpty || body.Shells.IsDefaultOrEmpty)
            throw new ArgumentException("A faceted body requires a name, positions, and at least one shell.", nameof(body));
        var strict = mode == StepFacetedMode.RequireClosedShell;
        if (strict && (body.Shells.Length != 1 || body.Shells[0] is not { IsClosed: true }))
            throw new ArgumentException("A faceted solid requires one declared closed shell.", nameof(body));

        var (points, remap) = WeldFacetVertices(body.Vertices.AsSpan());
        var faces = new List<ImmutableArray<StepFacetedBound>>();
        var uses = strict ? new SortedDictionary<(int First, int Last), int>() : null;
        foreach (var shell in body.Shells)
        {
            if (shell is null || shell.Faces.IsDefaultOrEmpty)
                throw new ArgumentException("Each faceted shell requires faces.", nameof(body));
            foreach (var face in shell.Faces)
            {
                if (face is null || face.Bounds.IsDefaultOrEmpty || face.Bounds.Count(bound => bound is { IsOuter: true }) != 1)
                    throw new ArgumentException("A faceted face requires one outer polygon bound.", nameof(body));
                var bounds = ImmutableArray.CreateBuilder<StepFacetedBound>(face.Bounds.Length);
                foreach (var bound in face.Bounds)
                {
                    var welded = WeldFacetBound(bound, remap);
                    bounds.Add(welded);
                    if (uses is not null)
                        CountFacetEdges(welded.Vertices.AsSpan(), uses);
                }
                faces.Add(bounds.MoveToImmutable());
            }
        }
        if (uses is not null)
            foreach (var (edge, count) in uses)
                if (count != 2)
                    throw new ArgumentException($"Faceted edge ({edge.First}, {edge.Last}) has {count} uses after welding. Expected two.", nameof(body));

        var pointIds = new ulong[points.Count];
        for (var i = 0; i < points.Count; i++)
        {
            var point = points[i];
            pointIds[i] = _writer.AddDistinct("CARTESIAN_POINT", Unnamed, Reals([point.X, point.Y, point.Z]));
        }
        var faceIds = ImmutableArray.CreateBuilder<ulong>(faces.Count);
        foreach (var bounds in faces)
        {
            var boundIds = ImmutableArray.CreateBuilder<StepParameter>(bounds.Length);
            foreach (var bound in bounds)
            {
                var loop = _writer.AddDistinct("POLY_LOOP", Unnamed, new List([..bound.Vertices.Select(i => (StepParameter)new Reference(pointIds[i]))]));
                var id = _writer.AddDistinct(bound.IsOuter ? "FACE_OUTER_BOUND" : "FACE_BOUND", Unnamed, new Reference(loop), Flag(bound.IsForward));
                boundIds.Add(new Reference(id));
            }
            faceIds.Add(_writer.AddDistinct("FACE", Unnamed, new List(boundIds.MoveToImmutable())));
        }
        var shellId = _writer.AddDistinct("CLOSED_SHELL", Unnamed, new List([..faceIds.Select(id => (StepParameter)new Reference(id))]));
        var bodyId = _writer.AddDistinct("FACETED_BREP", new Text(body.Name), new Reference(shellId));
        return new([bodyId], null, faceIds.MoveToImmutable());
    }

    private static StepFacetedBound WeldFacetBound(StepFacetedBound bound, ReadOnlySpan<int> remap)
    {
        if (bound is null || bound.Vertices.IsDefaultOrEmpty)
            throw new ArgumentException("A polygon bound requires vertex indices.");
        var indices = ImmutableArray.CreateBuilder<int>(bound.Vertices.Length);
        foreach (var i in bound.Vertices)
        {
            if ((uint)i >= (uint)remap.Length)
                throw new ArgumentException($"A faceted bound references missing vertex {i}.");
            var index = remap[i];
            if (indices.Count == 0 || indices[^1] != index)
                indices.Add(index);
        }
        if (indices.Count > 1 && indices[0] == indices[^1])
            indices.RemoveAt(indices.Count - 1);
        if (indices.Count < 3 || !indices.Any(index => index != indices[0] && index != indices[1]))
            throw new ArgumentException("A faceted bound requires at least three distinct vertices after welding.");
        return bound with { Vertices = indices.ToImmutable() };
    }

    private static void CountFacetEdges(ReadOnlySpan<int> loop, SortedDictionary<(int, int), int> uses)
    {
        var a = loop[^1];
        foreach (var b in loop)
        {
            var edge = a < b ? (a, b) : (b, a);
            uses[edge] = uses.GetValueOrDefault(edge) + 1;
            a = b;
        }
    }

    private static (List<Coordinate3> Points, int[] Remap) WeldFacetVertices(ReadOnlySpan<Coordinate3> vertices)
    {
        var points = new List<Coordinate3>();
        var remap = new int[vertices.Length];
        var cells = new Dictionary<(long X, long Y, long Z), List<int>>();
        for (var i = 0; i < vertices.Length; i++)
        {
            var point = vertices[i];
            if (!point.IsFinite)
                throw new ArgumentException($"Faceted vertex {i} must have finite coordinates.");
            var cell = (FacetCell(point.X), FacetCell(point.Y), FacetCell(point.Z));
            var neighbor = FacetRepresentative(point, cell, cells, points);
            if (neighbor < 0)
            {
                neighbor = points.Count;
                points.Add(point);
                if (!cells.TryGetValue(cell, out var indices))
                    cells.Add(cell, indices = []);
                indices.Add(neighbor);
            }
            remap[i] = neighbor;
        }
        return (points, remap);
    }

    private static long FacetCell(double coordinate) =>
        long.CreateSaturating(Math.Floor(coordinate / FacetedWeldToleranceMillimeters));

    private static int FacetRepresentative(Coordinate3 point, (long X, long Y, long Z) cell,
        Dictionary<(long, long, long), List<int>> cells, List<Coordinate3> points)
    {
        const double squaredTolerance = FacetedWeldToleranceMillimeters * FacetedWeldToleranceMillimeters;
        for (var x = -1; x <= 1; x++)
        for (var y = -1; y <= 1; y++)
        for (var z = -1; z <= 1; z++)
        {
            if (!cells.TryGetValue((Neighbor(cell.X, x), Neighbor(cell.Y, y), Neighbor(cell.Z, z)), out var indices))
                continue;
            foreach (var index in indices)
            {
                var candidate = points[index];
                var dx = point.X - candidate.X;
                var dy = point.Y - candidate.Y;
                var dz = point.Z - candidate.Z;
                if (dx * dx + dy * dy + dz * dz <= squaredTolerance)
                    return index;
            }
        }
        return -1;

        static long Neighbor(long cell, int offset) =>
            cell == long.MinValue && offset < 0 || cell == long.MaxValue && offset > 0 ? cell : cell + offset;
    }
}
