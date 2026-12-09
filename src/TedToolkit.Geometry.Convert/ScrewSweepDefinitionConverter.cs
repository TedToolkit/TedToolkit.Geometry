// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/src/sweep.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static class ScrewSweepDefinitionConverter
{
    internal static ScrewSweepFaceDefinitionRecord? Write(BrepSweepSurface3d? sweep)
    {
        if (sweep?.ScrewDefinition is not { } wall)
            return null;

        var definition = wall.Definition;
        var (u, v, swapped, placement) = sweep.ScrewDefinitionChart;
        var record = new ScrewSweepFaceDefinitionRecord((SplineCurveRecord)CurveConverter.ToRecord(definition.Profile),
            CoordinateConversion.Write(definition.AxisOrigin), CoordinateConversion.Write(definition.AxisDirection),
            definition.Pitch, ImmutableArray.Create(wall.Stations), Write(u), Write(v), swapped, sweep.FormDeviationBound)
        {
            CertifyAuthoredFormWithinBound = sweep.CertifyAuthoredFormWithinBound,
        };
        if (!wall.HalfAngles.IsEmpty)
            record = record with { HalfAngles = ImmutableArray.Create(wall.HalfAngles) };
        if (definition.RadialLaw is { } radial)
        {
            var offsets = ImmutableArray.CreateBuilder<ScrewSweepOffsetRecord>(radial.Angles.Length);
            for (var i = 0; i < radial.Angles.Length; i++)
                offsets.Add(new(radial.Angles[i], radial.Offsets[i]));
            record = record with { RadialDirection = CoordinateConversion.Write(radial.Direction), RadialOffsets = offsets.MoveToImmutable() };
        }
        if (placement != Transform3d.Identity)
        {
            Span<double> matrix = stackalloc double[16];
            placement.CopyRowVectorMatrixTo(matrix);
            record = record with { Placement = ImmutableArray.Create<double>(matrix) };
        }
        return record;
    }

    internal static BrepFace Adopt(BrepFace face, ScrewSweepFaceDefinitionRecord record)
    {
        try
        {
            var radial = record.RadialDirection is { } direction
                ? new RadialSweepLaw(CoordinateConversion.ReadVector(direction),
                    record.RadialOffsets.Select(offset => (offset.Angle, offset.Offset)).ToArray())
                : null;
            var domain = new ParameterInterval(record.Stations[0], record.Stations[^1]);
            var definition = new ScrewSweepSurface3d((BSplineCurve)CurveConverter.ToKernel(record.Profile),
                CoordinateConversion.Read(record.Origin), CoordinateConversion.ReadVector(record.Axis), record.Pitch, domain, radial);
            var placement = record.Placement.IsDefaultOrEmpty ? Transform3d.Identity : Transform3d.FromRowVectorMatrix(record.Placement.AsSpan());
            var stations = record.Stations.AsSpan();
            var certified = record.HalfAngles.IsDefault
                ? definition.TryRebuildNurbsForm(stations, out var rebuilt)
                : definition.TryRebuildNurbsForm(stations, record.HalfAngles.AsSpan(), out rebuilt);
            return certified && rebuilt is not null &&
                BrepSweepSurface3d.TryAdoptScrewDefinition(rebuilt, face.Surface, Read(record.U), Read(record.V), record.Swapped,
                    placement, record.FormDeviationBound, out var sweep, record.CertifyAuthoredFormWithinBound)
                ? face.WithScrewSweepDefinition(sweep) : face;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException)
        {
            // A label only applies to a net its definition can rebuild and certify.
            return face;
        }
    }

    private static ScrewSweepChartAxisRecord Write(BrepSweepSurface3d.ChartAxis axis) =>
        new(axis.From, axis.To, axis.SourceFrom, axis.SourceTo);

    private static BrepSweepSurface3d.ChartAxis Read(ScrewSweepChartAxisRecord axis) =>
        new(axis.From, axis.To, axis.SourceFrom, axis.SourceTo);
}
