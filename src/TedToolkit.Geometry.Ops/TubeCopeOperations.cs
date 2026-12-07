// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/tube_cope.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Fits and develops portable tube cut geometry.</summary>
public static class TubeCopeOperations
{
    /// <summary>The largest centerline miss that can be snapped to the terminal origin.</summary>
    public const double AxisSnap = TubeCopeGeometry.AxisSnap;
    /// <summary>The smallest joint sine accepted for a cut.</summary>
    public const double MinimumSine = TubeCopeGeometry.MinimumSine;

    /// <summary>Constructs a portable end from its oriented section plane and straight length.</summary>
    /// <inheritdoc cref="TubeCopeGeometry.CreateTerminal" path="/exception"/>
    public static TubeCopeTerminalRecord CreateTerminal(SketchPlaneRecord plane, double length, bool atEnd) => TubeCopeConverter.ToRecord(
        TubeCopeGeometry.CreateTerminal(ReadPoint(plane.Origin), ReadVector(plane.XAxis), ReadVector(plane.YAxis), length, atEnd));

    /// <summary>Checks the portable end's axes, position, and straight length.</summary>
    public static bool IsValidTerminal(TubeCopeTerminalRecord terminal) => TubeCopeGeometry.IsValidTerminal(TubeCopeConverter.ToKernel(terminal));

    /// <summary>Checks the portable mating cylinder.</summary>
    public static bool IsValidMate(TubeCopeMateRecord mate) => TubeCopeGeometry.IsValidMate(TubeCopeConverter.ToKernel(mate));

    /// <summary>Encloses a straight swept piece and its radial padding.</summary>
    public static TubeCopeBoundsRecord GetLineBounds(Coordinate3 start, Coordinate3 end, double padding) =>
        TubeCopeConverter.ToRecord(TubeCopeGeometry.GetLineBounds(new(ReadPoint(start), ReadPoint(end)), padding));

    /// <summary>Encloses a circular bend with radial padding.</summary>
    public static TubeCopeBoundsRecord GetArcBounds(Coordinate3 through, Coordinate3 center, double padding) =>
        TubeCopeConverter.ToRecord(TubeCopeGeometry.GetArcBounds(ReadPoint(through), ReadPoint(center), padding));

    /// <inheritdoc cref="TubeCopeGeometry.TryFit"/>
    public static bool TryFit(TubeCopeTerminalRecord end, double radius, TubeCopeMateRecord mate, ReadOnlySpan<TubeCopeBoundsRecord> otherPieces,
        out TubeCopeFitRecord fit, out TubeCopeRefusal refusal)
    {
        var boxes = new Bounds3d[otherPieces.Length];
        for (var i = 0; i < boxes.Length; i++)
            boxes[i] = TubeCopeConverter.ToKernel(otherPieces[i]);
        var success = TubeCopeGeometry.TryFit(TubeCopeConverter.ToKernel(end), radius, TubeCopeConverter.ToKernel(mate), boxes,
            out var result, out refusal);
        fit = success ? TubeCopeConverter.ToRecord(result) : default;
        return success;
    }

    /// <inheritdoc cref="TubeCopeGeometry.TryBuildTemplate"/>
    public static bool TryBuildTemplate(TubeCopeDefinitionRecord cope, double seamRadians, double tolerance, int maximumSegments,
        [NotNullWhen(true)] out TubeCopeTemplateRecord? template, out TubeCopeTemplateRefusal refusal, CancellationToken cancellationToken = default)
    {
        if (TubeCopeGeometry.TryBuildTemplate(TubeCopeConverter.ToKernel(cope), seamRadians, tolerance, maximumSegments,
            out var result, out refusal, cancellationToken))
        {
            template = TubeCopeConverter.ToRecord(result);
            return true;
        }
        template = null;
        return false;
    }

    /// <inheritdoc cref="TubeCopeGeometry.EndsCross"/>
    public static bool EndsCross(double startDepth, double endDepth, double length) => TubeCopeGeometry.EndsCross(startDepth, endDepth, length);

    private static Point3d ReadPoint(Coordinate3 p) => new(p.X, p.Y, p.Z);
    private static Vector3d ReadVector(Coordinate3 p) => new(p.X, p.Y, p.Z);
}
