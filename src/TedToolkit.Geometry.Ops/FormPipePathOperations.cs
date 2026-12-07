// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the network preprocessing entries in SolidCore's solidcore-ops/src/form_pipe.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Constructs portable form-pipe network geometry from sampled paths and ordered branch rings.</summary>
public static class FormPipePathOperations
{
    /// <summary>Canonicalizes portable endpoint positions without changing the order of the source paths.</summary>
    public static bool TryPrepareNetwork(ReadOnlySpan<ImmutableArray<Coordinate3>> paths,
        [NotNullWhen(true)] out FormPipeNetworkRecord? network)
    {
        network = null;
        if (paths.Length is < 1 or > FormPipePaths3d.MaximumPaths)
            return false;
        var total = 0;
        foreach (var path in paths)
        {
            if (path.IsDefault || path.Length < 2 || path.Length > FormPipePaths3d.MaximumPathSamples - total)
                return false;
            total += path.Length;
        }
        var input = new ReadOnlyMemory<Point3d>[paths.Length];
        for (var i = 0; i < paths.Length; i++)
            input[i] = Read(paths[i]);
        if (!FormPipePaths3d.TryPrepareNetwork(input, out var result))
            return false;
        var pathsBuilder = ImmutableArray.CreateBuilder<ImmutableArray<Coordinate3>>(result.Paths.Length);
        foreach (var path in result.Paths)
            pathsBuilder.Add(Write(path.AsSpan()));
        network = new(pathsBuilder.MoveToImmutable(), Write(result.Nodes.AsSpan()),
            [.. result.EndpointNodes.Select(pair => new FormPipeEndpointRecord(pair.Start, pair.End))]);
        return true;
    }

    /// <summary>Constructs a portable quad sweep and returns both ordered rings.</summary>
    /// <param name="path">The sampled path in traversal order.</param>
    /// <param name="radius">The finite tube radius.</param>
    /// <param name="sectionDensity">The shared ring density.</param>
    /// <param name="sweep">The portable cage and ring data on success.</param>
    /// <param name="closed">Whether the last point closes the path to its first.</param>
    /// <param name="capStart">Whether to cap the start of an open sweep.</param>
    /// <param name="capEnd">Whether to cap the end of an open sweep.</param>
    public static bool TrySweep(ReadOnlySpan<Coordinate3> path, double radius, int sectionDensity,
        [NotNullWhen(true)] out FormPipeSweepRecord? sweep, bool closed = false, bool capStart = true, bool capEnd = true)
    {
        sweep = null;
        if (path.Length is < 2 or > 4096)
            return false;
        var points = new Point3d[path.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = Read(path[i]);
        if (!FormPipeCage3d.TrySweep(points, radius, sectionDensity, out var result, closed, capStart, capEnd))
            return false;
        sweep = new(FormCageConverter.ToRecord(result.Cage), result.StartRing, result.EndRing,
            Write(result.StartTangent), Write(result.EndTangent));
        return true;
    }

    /// <summary>Constructs the portable controls and faces appended by a junction.</summary>
    /// <param name="controls">The original branch controls.</param>
    /// <param name="faceCount">The number of original branch faces.</param>
    /// <param name="center">The junction center.</param>
    /// <param name="ports">The original portable collars and outward directions.</param>
    /// <param name="sectionDensity">The shared ring density.</param>
    /// <param name="patch">The added geometry on success. Its face indices address the combined cage.</param>
    public static bool TryBuildJunction(ReadOnlySpan<Coordinate3> controls, int faceCount, Coordinate3 center,
        ReadOnlySpan<FormPipeJunctionPortRecord> ports, int sectionDensity, [NotNullWhen(true)] out FormPipeJunctionPatchRecord? patch)
    {
        patch = null;
        if (controls.Length > FormControlCage3d.MaximumControls || ports.Length is < 3 or > 6)
            return false;
        var points = new Point3d[controls.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = Read(controls[i]);
        var kernelPorts = new FormPipeJunctionPort3d[ports.Length];
        for (var i = 0; i < ports.Length; i++)
        {
            var port = ports[i];
            kernelPorts[i] = new(ReadVector(port.Direction), port.Ring, port.Radius, port.ReverseRing);
        }
        if (!FormPipeCage3d.TryBuildJunction(points, faceCount, Read(center), kernelPorts, sectionDensity, out var result))
            return false;
        patch = new(Write(result.AddedControls.AsSpan()), [.. result.AddedFaces.Select(face =>
            new FormCageQuadRecord(face.A, face.B, face.C, face.D))]);
        return true;
    }
}
