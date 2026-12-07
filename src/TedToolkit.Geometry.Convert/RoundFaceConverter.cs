// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/src/round_face.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps round-face observations and their seat between records and kernel geometry.</summary>
public static class RoundFaceConverter
{
    /// <summary>Reads a cylindrical wall, preserving the axis orientation and order of the end stations.</summary>
    public static CylindricalFace ToKernel(CylindricalFaceRecord face) =>
        new(new(Read(face.AxisPoint), ReadVector(face.AxisDirection)), face.Radius, face.Start, face.End);

    /// <summary>Writes a cylindrical wall's axis, radius, and signed end stations.</summary>
    public static CylindricalFaceRecord ToRecord(CylindricalFace face) =>
        new(Write(face.Axis.Origin), Write(face.Axis.Direction), face.Radius, face.Start, face.End);

    /// <summary>Writes an axis gap observation.</summary>
    public static RoundFaceAxisGapRecord ToRecord(RoundFaceAxisGap gap) => new(gap.Lean, gap.Distance);

    /// <summary>Writes a chord gap observation.</summary>
    public static RoundFaceChordGapRecord ToRecord(RoundFaceChordGap gap) => new(gap.Length, gap.Lean);

    /// <summary>Reads the seat's authored axes and inward sign.</summary>
    public static RoundFaceSeat ToKernel(RoundFaceSeatRecord seat) => new(Read(seat.Frame.Origin), ReadVector(seat.Frame.XAxis),
        ReadVector(seat.Frame.YAxis), seat.Inward, seat.Room, Read(seat.ReferencePoint));

    /// <summary>Writes the authored seat placement.</summary>
    public static RoundFaceSeatRecord ToRecord(RoundFaceSeat seat) => new(new(Write(seat.Origin), Write(seat.XAxis), Write(seat.YAxis)),
        seat.Inward, seat.Room, Write(seat.ReferencePoint));

    /// <summary>Reads the measured end geometry.</summary>
    public static RoundFaceEnd ToKernel(RoundFaceEndRecord end) => new(end.Free, end.Open, end.CanRunOut, end.Through,
        end.Step, end.NeckRadius, end.EndLength, end.RimRadius, end.IsConical);

    /// <summary>Writes the measured end geometry.</summary>
    public static RoundFaceEndRecord ToRecord(RoundFaceEnd end) => new(end.Free, end.Open, end.CanRunOut, end.Through,
        end.Step, end.NeckRadius, end.EndLength, end.RimRadius, end.IsConical);

    /// <summary>Writes a measured seat extent.</summary>
    public static RoundFaceExtentRecord ToRecord(RoundFaceExtent extent) => new(extent.Low, extent.High, extent.Across);

    /// <summary>Writes the placement and levels of a grow slab.</summary>
    public static RoundFaceGrowBlockRecord ToRecord(RoundFaceGrowBlock block) =>
        new(new(Write(block.Frame.Origin), Write(block.Frame.XAxis), Write(block.Frame.YAxis)), block.Radius, block.From, block.To);

    internal static ImmutableArray<RoundFaceBand> ReadBands(BrepRecord record, int sampleCount, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(record);
        record.ValidateStructure();
        var bands = ImmutableArray.CreateBuilder<RoundFaceBand>();
        var edges = new Dictionary<int, RoundFaceBandEdge>();
        foreach (var face in record.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadCylinder(face) is not { } cylinder)
                continue;
            var boundary = ImmutableArray.CreateBuilder<RoundFaceBandEdge>();
            foreach (var i in face.Loops)
                foreach (var trim in record.Loops[i].Trims)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (trim.Edge is not { } index)
                        continue;
                    if (!edges.TryGetValue(index, out var edge))
                        edges.Add(index, edge = ReadEdge(record, record.Edges[index], sampleCount));
                    boundary.Add(edge);
                }
            bands.Add(new(cylinder, boundary.ToImmutable()));
        }
        return bands.ToImmutable();
    }

    private static RoundFaceSupport? ReadCylinder(FaceRecord face)
    {
        if (face.SurfaceLabel is CylinderSurfaceRecord authored)
        {
            var axes = authored.Frame;
            return new(Read(axes.Origin), ReadVector(axes.XAxis), ReadVector(axes.YAxis), authored.Radius);
        }
        if (face.SurfaceLabel is null && face.Surface is { } spline &&
            SurfaceConverter.ReadSpline(spline).RecognizeAnalyticSupport(0) is CylinderSurface3d cylinder)
            return new(cylinder.Frame.Origin, cylinder.Frame.XAxis, cylinder.Frame.YAxis, cylinder.Radius);
        return null;
    }

    private static RoundFaceBandEdge ReadEdge(BrepRecord record, EdgeRecord edge, int sampleCount)
    {
        (Point3d, Point3d)? endpoints = edge.StartVertex is { } start && edge.EndVertex is { } end
            ? (Read(record.Vertices[start].Point), Read(record.Vertices[end].Point)) : null;
        if (edge.Curve is CircleRecord circle)
            return new(new(Read(circle.Center), ReadVector(circle.XAxis), ReadVector(circle.YAxis), circle.Radius), false, endpoints);
        if (edge.Curve is SegmentRecord)
            return new(null, true, endpoints);
        var curve = CurveConverter.ToKernel(edge.Curve);
        var samples = ImmutableArray.CreateBuilder<Point3d>(sampleCount);
        for (var i = 1; i <= sampleCount; i++)
        {
            var parameter = double.Lerp(edge.Start, edge.End, i / (double)(sampleCount + 1));
            var point = curve.Evaluate(parameter);
            if (!point.IsFinite)
                throw new ArgumentException("A band boundary has a nonfinite sample.", nameof(record));
            samples.Add(point);
        }
        return new(null, false, endpoints, samples.MoveToImmutable());
    }
}
