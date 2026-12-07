// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the output mapping in solidcore-ops/src/hole_stacks.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps hole-stack tolerances and results between the portable and kernel models.</summary>
public static class HoleStackConverter
{
    /// <summary>Reads the comparison tolerances from a portable query.</summary>
    public static HoleStackTolerances ToKernel(HoleStackOptionsRecord options) => new(options.TouchingTolerance, options.AxisTolerance);

    /// <summary>Writes measured stacks and remaining bores to portable data in query order.</summary>
    /// <exception cref="ArgumentNullException">The result is null.</exception>
    public static HoleStackResultRecord ToRecord(HoleStackResult source)
    {
        ArgumentNullException.ThrowIfNull(source);
        return new(
            [.. source.Stacks.Select(stack => new HoleStackRecord(Write(stack.Axis), Write(stack.Start), Write(stack.End), stack.Grip,
                [.. stack.Layers.Select(layer => new HoleStackLayerRecord(layer.Body, layer.Diameter,
                    new(layer.AxialSpan.Min, layer.AxialSpan.Max), Write(layer.Slot)))]))],
            [.. source.Unstacked.Select(bore => new UnstackedBoreRecord(bore.Body, Write(bore.Entry), Write(bore.Axis), bore.Diameter,
                bore.Depth, Write(bore.Slot)))]);
    }

    private static HoleStackSlotRecord? Write(HoleStackSlot? slot) =>
        slot is { } shape ? new(shape.Length, Write(shape.Along)) : null;
    private static Coordinate3 Write(Point3d p) => new(p.X, p.Y, p.Z);
    private static Coordinate3 Write(Vector3d p) => new(p.X, p.Y, p.Z);
}
