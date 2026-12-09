// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the export incidence mapping in step-export/src/brep_to_model.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>An oriented edge occurrence and its authored trim in a STEP export loop.</summary>
public readonly record struct StepBrepExportEdgeUse(int EdgeIndex, bool IsForward, TrimRecord Trim);

/// <summary>A face bound in its written traversal, or an isolated vertex bound.</summary>
public sealed record StepBrepExportBound(bool IsOuter, int? VertexIndex, ImmutableArray<StepBrepExportEdgeUse> Edges);

/// <summary>An occurrence of a source face on the selected side of an export shell.</summary>
/// <param name="FaceIndex">The index in the source face table.</param>
/// <param name="IsReversed">Whether to reverse the authored face normal and bound traversal.</param>
/// <param name="Bounds">The outer and inner bounds in source order.</param>
public sealed record StepBrepExportFace(int FaceIndex, bool IsReversed, ImmutableArray<StepBrepExportBound> Bounds);

/// <summary>A single exported shell, with its independent orientation as a body boundary.</summary>
/// <param name="ShellIndex">The index in the source shell table.</param>
/// <param name="IsClosed">Whether the shell encloses a region.</param>
/// <param name="IsForward">The shell use orientation. A void boundary uses false.</param>
/// <param name="Faces">The selected face occurrences and their bounds. An open shell carries both sides of each face.</param>
public sealed record StepBrepExportShell(int ShellIndex, bool IsClosed, bool IsForward, ImmutableArray<StepBrepExportFace> Faces);

/// <summary>A material region or open sheet prepared for STEP export.</summary>
public sealed record StepBrepExportBody(StepTopologyBodyKind Kind, ImmutableArray<StepBrepExportShell> Shells);

/// <summary>Shared B-rep geometry and the oriented incidence prepared for STEP output.</summary>
public sealed class StepBrepExportModel
{
    private StepBrepExportModel(BrepRecord geometry, ImmutableArray<StepBrepExportBody> bodies) =>
        (Geometry, Bodies) = (geometry, bodies);

    /// <summary>The original geometry tables. All indices in the export bounds refer to these tables.</summary>
    public BrepRecord Geometry { get; }

    /// <summary>Material bodies in region order, then open face shells in source order.</summary>
    public ImmutableArray<StepBrepExportBody> Bodies { get; }

    /// <summary>Maps a portable B-rep to STEP body, shell, face, and loop incidence.</summary>
    /// <param name="geometry">A complete B-rep in millimeters.</param>
    /// <exception cref="ArgumentNullException">The geometry is null.</exception>
    /// <exception cref="ArgumentException">The source B-rep topology or geometry records are invalid.</exception>
    /// <exception cref="NotSupportedException">The source has no faces, contains lower-dimensional shells, or shares a shell between material regions.</exception>
    public static StepBrepExportModel Create(BrepRecord geometry) => CreateCore(geometry, allowAttachedWires: false);

    // The caller writes wire members separately. Keep their ownership while mapping the face uses.
    internal static StepBrepExportModel CreateFaceLayoutWithAttachedWires(BrepRecord geometry) =>
        CreateCore(geometry, allowAttachedWires: true);

    private static StepBrepExportModel CreateCore(BrepRecord geometry, bool allowAttachedWires)
    {
        ArgumentNullException.ThrowIfNull(geometry);
        geometry.ValidateTopology();
        if (geometry.Faces.IsEmpty || geometry.Shells.Any(shell => shell.Faces.IsEmpty || !allowAttachedWires && !shell.WireEdges.IsEmpty))
            throw new NotSupportedException("STEP B-rep output requires shells composed of faces.");

        var owners = new RegionRecord?[geometry.Shells.Length];
        var occurrences = new ShellUseRecord[geometry.Shells.Length];
        foreach (var region in geometry.Regions)
        {
            if (!region.IsExterior)
                owners[region.Shells[0].Shell] = region;
            foreach (var use in region.Shells)
                occurrences[use.Shell] = use;
        }

        var bodies = ImmutableArray.CreateBuilder<StepBrepExportBody>();
        foreach (var region in geometry.Regions)
        {
            if (region.IsExterior || region.IsVoid)
                continue;
            var shells = ImmutableArray.CreateBuilder<StepBrepExportShell>();
            shells.Add(MapShell(region.Shells[0], closed: true, forward: true));
            foreach (var use in region.Shells.Skip(1))
                if (owners[use.Shell] is { } owner)
                {
                    if (!owner.IsVoid)
                        throw new NotSupportedException("STEP B-rep output does not support a shell shared by two material regions.");
                    shells.Add(MapShell(use, closed: true, forward: false));
                }
            bodies.Add(new(shells.Count == 1 ? StepTopologyBodyKind.ManifoldSolid : StepTopologyBodyKind.SolidWithVoids, shells.ToImmutable()));
        }
        for (var i = 0; i < owners.Length; i++)
            if (owners[i] is null)
                bodies.Add(new(StepTopologyBodyKind.ShellModel, [MapShell(occurrences[i], closed: false, forward: true)]));
        return new(geometry, bodies.ToImmutable());

        StepBrepExportShell MapShell(ShellUseRecord use, bool closed, bool forward)
        {
            var source = geometry.Shells[use.Shell].Faces;
            var faces = ImmutableArray.CreateBuilder<StepBrepExportFace>(source.Length);
            var sheetSides = closed ? null : source.ToHashSet();
            foreach (var face in source)
            {
                var reversed = face.IsReversed ^ use.IsReversed ^ (closed && forward);
                faces.Add(MapFace(geometry, face.Face, reversed));
                if (sheetSides?.Contains(face with { IsReversed = !face.IsReversed }) == false)
                    faces.Add(MapFace(geometry, face.Face, !reversed));
            }
            return new(use.Shell, closed, forward, faces.ToImmutable());
        }
    }

    private static StepBrepExportFace MapFace(BrepRecord geometry, int index, bool reversed)
    {
        var face = geometry.Faces[index];
        var bounds = ImmutableArray.CreateBuilder<StepBrepExportBound>(face.Loops.Length);
        for (var i = 0; i < face.Loops.Length; i++)
        {
            var loop = geometry.Loops[face.Loops[i]];
            var edges = ImmutableArray.CreateBuilder<StepBrepExportEdgeUse>();
            for (var j = 0; j < loop.Trims.Length; j++)
            {
                var trim = loop.Trims[reversed ? loop.Trims.Length - 1 - j : j];
                if (trim.Edge is int edge)
                    edges.Add(new(edge, trim.IsReversed == reversed, trim));
            }
            var vertex = edges.Count == 0 ? loop.Vertex ?? loop.Trims[0].SingularVertex : null;
            bounds.Add(new(i == 0, vertex, edges.ToImmutable()));
        }
        return new(index, reversed, bounds.MoveToImmutable());
    }
}
