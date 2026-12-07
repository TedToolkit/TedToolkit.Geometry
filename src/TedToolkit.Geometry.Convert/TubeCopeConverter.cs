// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Keeps the record conversions in solidcore-ops/src/tube_cope.rs at the managed Convert boundary.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Copies tube cut definitions and results across the portable record boundary.</summary>
public static class TubeCopeConverter
{
    /// <summary>Copies the portable terminal to the kernel.</summary>
    public static TubeCopeTerminal ToKernel(TubeCopeTerminalRecord end) =>
        new(ReadPoint(end.Origin), ReadVector(end.Axis), ReadVector(end.SectionX), ReadVector(end.SectionY), end.Length);

    /// <summary>Copies the kernel terminal to a record.</summary>
    public static TubeCopeTerminalRecord ToRecord(TubeCopeTerminal end) =>
        new(Write(end.Origin), Write(end.Axis), Write(end.SectionX), Write(end.SectionY), end.Length);

    /// <summary>Copies the portable mating cylinder to the kernel.</summary>
    public static TubeCopeMate ToKernel(TubeCopeMateRecord mate) =>
        new(ReadPoint(mate.Origin), ReadVector(mate.Axis), mate.Radius, mate.Length, mate.CopedStart, mate.CopedEnd);

    /// <summary>Copies the mating cylinder to a record.</summary>
    public static TubeCopeMateRecord ToRecord(TubeCopeMate mate) =>
        new(Write(mate.Origin), Write(mate.Axis), mate.Radius, mate.Length, mate.CopedStart, mate.CopedEnd);

    /// <summary>Copies the encoded bounds without reordering their endpoints.</summary>
    public static Bounds3d ToKernel(TubeCopeBoundsRecord box) => new(box.Min.X, box.Min.Y, box.Min.Z, box.Max.X, box.Max.Y, box.Max.Z);

    /// <summary>Copies the bounds to a portable record.</summary>
    public static TubeCopeBoundsRecord ToRecord(Bounds3d box) => new(Write(box.Min), Write(box.Max));

    /// <summary>Copies the fitted support to a portable record.</summary>
    public static TubeCopeFitRecord ToRecord(TubeCopeFit fit) => new(Write(fit.SnappedOrigin), fit.Depth);

    /// <summary>Copies the fitted support to the kernel.</summary>
    public static TubeCopeFit ToKernel(TubeCopeFitRecord fit) => new(ReadPoint(fit.SnappedOrigin), fit.Depth);

    /// <summary>Copies a retained cut and its mate supports to the kernel.</summary>
    public static TubeCopeDefinition ToKernel(TubeCopeDefinitionRecord cope)
    {
        ArgumentNullException.ThrowIfNull(cope);
        return new(ToKernel(cope.End), cope.Radius, cope.Mates.IsDefaultOrEmpty ? [] :
            [.. cope.Mates.Select(mate => new TubeCopeSupport(ReadVector(mate.Axis), mate.Radius))], cope.Depth);
    }

    /// <summary>Copies a retained cut and its mate supports to a portable record.</summary>
    public static TubeCopeDefinitionRecord ToRecord(TubeCopeDefinition cope)
    {
        ArgumentNullException.ThrowIfNull(cope);
        return new(ToRecord(cope.End), cope.Radius, cope.Mates.IsDefaultOrEmpty ? [] :
            [.. cope.Mates.Select(mate => new TubeCopeSupportRecord(Write(mate.Axis), mate.Radius))], cope.Depth);
    }

    /// <summary>Copies the sampled development, preserving its two seam copies.</summary>
    public static TubeCopeTemplateRecord ToRecord(TubeCopeTemplate result)
    {
        ArgumentNullException.ThrowIfNull(result);
        return new(result.Points.IsDefaultOrEmpty ? [] : [.. result.Points.Select(p => new Coordinate2(p.X, p.Y))],
            Write(result.SeamDirection), result.Circumference, result.OuterDiameter);
    }

    /// <summary>Copies the sampled development to the kernel.</summary>
    public static TubeCopeTemplate ToKernel(TubeCopeTemplateRecord result)
    {
        ArgumentNullException.ThrowIfNull(result);
        return new(result.Points.IsDefaultOrEmpty ? [] : [.. result.Points.Select(p => new Point2d(p.X, p.Y))],
            ReadVector(result.SeamDirection), result.Circumference, result.OuterDiameter);
    }

    private static Point3d ReadPoint(Coordinate3 p) => new(p.X, p.Y, p.Z);
    private static Vector3d ReadVector(Coordinate3 p) => new(p.X, p.Y, p.Z);
    private static Coordinate3 Write(Point3d p) => new(p.X, p.Y, p.Z);
    private static Coordinate3 Write(Vector3d p) => new(p.X, p.Y, p.Z);
}
