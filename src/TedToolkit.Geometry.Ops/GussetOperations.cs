// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts split-face material reconstruction and contact qualification in SolidCore's solidcore-ops/src/frame_gusset.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>The geometry outcome and, for a refused contact, its zero-based support index.</summary>
public readonly record struct GussetResult(GussetError Error, int? SupportIndex = null)
{
    /// <summary>Gets whether the request produced a supported plate.</summary>
    public bool Succeeded => Error == GussetError.None;
}

/// <summary>Prepares an exact plate outline on two finite planar supports.</summary>
public static class GussetOperations
{
    private const int MaximumFaces = 4096;
    private const int MaximumLoops = 4096;
    private const int MaximumPieces = 65_536;

    /// <summary>Retains the first face's plane if all selected faces share it.</summary>
    public static GussetError SelectSupportPlane(FrameRecord? first, FrameRecord candidate, double size, double tolerance, out FrameRecord plane)
    {
        plane = default;
        if (!GussetConverter.TryReadFrame(candidate, out var other))
            return GussetError.InvalidFrames;
        if (first is not { } original)
        {
            plane = candidate;
            return GussetError.None;
        }
        if (!GussetConverter.TryReadFrame(original, out var frame))
            return GussetError.InvalidFrames;
        if (!GussetGeometry3d.ShareSupportPlane(frame, other, size, tolerance))
            return GussetError.NonCoplanarFaces;
        plane = original;
        return GussetError.None;
    }

    /// <summary>Reconstructs each split face's trimmed material, subtracts holes and unions the faces.</summary>
    public static GussetError CreateSupport(GussetSupportFramesRecord frames, ReadOnlySpan<GussetSupportFaceRecord> faces,
        out GussetSupportRecord? support, CancellationToken cancellationToken = default)
    {
        support = null;
        if (!GussetConverter.TryReadFrames(frames, out var placed))
            return GussetError.InvalidFrames;
        if (faces.Length > MaximumFaces)
            return GussetError.LimitExceeded;
        ImmutableArray<PlanarProfileRegion> material = [];
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var error = ReadFace(face, placed.Tolerance, out var outer, out var holes);
            if (error != GussetError.None)
                return error;
            try
            {
                ImmutableArray<PlanarProfileRegion> region = holes.IsEmpty
                    ? [outer!]
                    : PlanarProfileBoolean.Combine([outer!], holes.AsSpan(), PlanarBooleanOperation.Difference, placed.Tolerance, cancellationToken);
                material = material.IsEmpty
                    ? region
                    : PlanarProfileBoolean.Combine(material.AsSpan(), region.AsSpan(), PlanarBooleanOperation.Union,
                        placed.Tolerance, cancellationToken);
            }
            catch (Exception failure) when (failure is ArgumentException or NotSupportedException or ArithmeticException)
            {
                return GussetError.PlanarBoolean;
            }
        }
        var created = GussetSupport3d.Create(placed, material, out var result);
        if (created == GussetError.None)
            support = GussetConverter.ToRecord(result!);
        return created;
    }

    /// <summary>Builds the plate and checks both strips against the exact trimmed support material.</summary>
    public static GussetResult Prepare(GussetSupportRecord first, GussetSupportRecord second, GussetDimensionsRecord dimensions,
        GussetPlacementRecord placement, out PreparedGussetRecord? plate, CancellationToken cancellationToken = default)
    {
        plate = null;
        var error = GussetConverter.ToKernel(first, out var a);
        if (error != GussetError.None)
            return new(error, 0);
        error = GussetConverter.ToKernel(second, out var b);
        if (error != GussetError.None)
            return new(error, 1);
        var d = new GussetDimensions(dimensions.FirstLeg, dimensions.SecondLeg, dimensions.Thickness,
            dimensions.Relief, dimensions.Clip, dimensions.JointOffset);
        error = GussetGeometry3d.GetPlan(a!, b!, d, (GussetPlacement)placement, out var plan);
        if (error != GussetError.None)
            return new(error);
        var result = plan!;
        error = TestContact(a!, result.FirstContact, cancellationToken);
        if (error != GussetError.None)
            return new(error, 0);
        error = TestContact(b!, result.SecondContact, cancellationToken);
        if (error != GussetError.None)
            return new(error, 1);
        plate = GussetConverter.ToRecord(result);
        return default;
    }

    /// <summary>Projects the captured pick point onto the current exact plane.</summary>
    public static Coordinate3 ProjectSupportPoint(FrameRecord plane, Coordinate3 point)
    {
        if (!GussetConverter.TryReadFrame(plane, out var frame))
            throw new ArgumentException("The support requires an orthonormal frame.", nameof(plane));
        return Write(GussetGeometry3d.ProjectSupportPoint(frame, Read(point)));
    }

    private static GussetError ReadFace(GussetSupportFaceRecord face, double tolerance, out PlanarProfileRegion? material,
        out ImmutableArray<PlanarProfileRegion> holes)
    {
        material = null;
        holes = [];
        if (face is null || face.Loops.IsDefaultOrEmpty)
            return GussetError.InvalidBoundary;
        if (face.Loops.Length > MaximumLoops)
            return GussetError.LimitExceeded;
        var loops = new List<PlanarProfileLoop>(face.Loops.Length);
        var outer = 0;
        var area = double.NegativeInfinity;
        try
        {
            foreach (var input in face.Loops)
            {
                if (input is null)
                    return GussetError.InvalidBoundary;
                if (!input.Segments.IsDefault && input.Segments.Length > MaximumPieces)
                    return GussetError.LimitExceeded;
                var source = PlanarProfileConverter.ToKernel(input);
                if (!GussetGeometry3d.TryChain(source.Segments.AsSpan(), tolerance, out var joined))
                    return GussetError.InvalidBoundary;
                var oriented = GussetGeometry3d.AsCounterClockwise(joined);
                var size = oriented.GetSignedArea().Value;
                if (size >= area)
                {
                    outer = loops.Count;
                    area = size;
                }
                loops.Add(oriented);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return GussetError.InvalidBoundary;
        }
        material = new(loops[outer], []);
        loops[outer] = loops[^1];
        loops.RemoveAt(loops.Count - 1);
        holes = [.. loops.Select(loop => new PlanarProfileRegion(loop, []))];
        return GussetError.None;
    }

    private static GussetError TestContact(GussetSupport3d support, GussetContactStrip strip, CancellationToken cancel)
    {
        try
        {
            var left = PlanarProfileBoolean.Combine([strip.Region], support.Regions.AsSpan(), PlanarBooleanOperation.Difference,
                support.Frames.Tolerance, cancel);
            var uncovered = GussetGeometry3d.GetMaterialArea(left.AsSpan());
            return double.IsFinite(uncovered) && uncovered <= strip.MaximumUncoveredArea
                ? GussetError.None : GussetError.UncoveredContact;
        }
        catch (Exception error) when (error is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return GussetError.PlanarBoolean;
        }
    }
}
