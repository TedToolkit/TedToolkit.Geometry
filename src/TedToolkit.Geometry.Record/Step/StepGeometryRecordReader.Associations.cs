// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STEP association, sweep, and offset readers in solidcore-record/src/step/read.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepGeometryRecordReader
{
    /// <summary>Reads the referenced surface, curve, and chart unit factors of a STEP parameter curve.</summary>
    /// <remarks>The linked curve can be read with the returned parameter factors.</remarks>
    /// <exception cref="StepGeometryDataException">A reference, chart, or definitional representation is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface type has no supported chart units.</exception>
    public StepParameterCurveRecord ReadParameterCurve(ulong id)
    {
        var entity = Entity(id, "PCURVE");
        var surfaceId = ReferenceAt(entity, 1, "parameter curve surface");
        var definition = Entity(ReferenceAt(entity, 2, "parameter curve representation"), "DEFINITIONAL_REPRESENTATION");
        var items = ReadList(definition.Id, definition.Parameters.ElementAtOrDefault(1), "parameter curve representation items");
        if (items.Length != 1)
            throw new StepGeometryDataException(definition.Id, "A parameter curve representation must hold exactly one curve.");
        var curveId = Reference(definition.Id, items[0], "parameter curve");
        _ = Entity(curveId);
        return new(surfaceId, curveId, ReadSurfaceParameterUnits(surfaceId));
    }

    /// <summary>Reads an authored spatial curve reference and its ordered surface associations.</summary>
    /// <param name="id">The surface curve instance ID.</param>
    /// <returns>The spatial curve reference and ordered associations on surfaces with supported chart units.</returns>
    /// <exception cref="StepGeometryDataException">The spatial or associated geometry references are invalid.</exception>
    /// <exception cref="NotSupportedException">The curve kind or a surface association's chart kind is unsupported.</exception>
    public StepSurfaceCurveRecord ReadSurfaceCurve(ulong id)
    {
        var entity = Entity(id);
        var kind = entity.Name switch
        {
            "SURFACE_CURVE" => StepAssociatedCurveKind.Surface,
            "SEAM_CURVE" => StepAssociatedCurveKind.Seam,
            "INTERSECTION_CURVE" => StepAssociatedCurveKind.Intersection,
            "BOUNDED_SURFACE_CURVE" => StepAssociatedCurveKind.BoundedSurface,
            _ => throw Unsupported(entity, "surface curve"),
        };
        var spatial = ReferencedGeometry(entity, 1, "spatial curve");
        var items = ReadList(id, entity.Parameters.ElementAtOrDefault(2), "associated geometry");
        if (items.Length > 2)
            throw new StepGeometryDataException(id, "A surface curve can have at most two associated geometry items.");
        var associated = ImmutableArray.CreateBuilder<StepSurfaceAssociationRecord>(items.Length);
        foreach (var item in items)
        {
            var related = Entity(Reference(id, item, "associated geometry"));
            if (related.Name == "PCURVE")
            {
                associated.Add(new StepSurfaceAssociationRecord.ParameterCurve(ReadParameterCurve(related.Id)));
                continue;
            }
            _ = ReadSurfaceParameterUnits(related.Id);
            associated.Add(new StepSurfaceAssociationRecord.Surface(related.Id));
        }
        var preference = EnumName(entity.Parameters.ElementAtOrDefault(3)) switch
        {
            "PCURVE_S1" => StepPreferredCurveRepresentation.FirstParameterCurve,
            "PCURVE_S2" => StepPreferredCurveRepresentation.SecondParameterCurve,
            _ => StepPreferredCurveRepresentation.Curve3d,
        };
        return new(spatial, kind, preference, associated.MoveToImmutable());
    }

    /// <summary>Reads a revolution's profile reference and authored axis.</summary>
    /// <exception cref="StepGeometryDataException">The entity, profile reference, or axis placement is invalid.</exception>
    public StepRevolutionRecord ReadRevolution(ulong id)
    {
        var entity = Entity(id, "SURFACE_OF_REVOLUTION");
        var profile = ReferencedGeometry(entity, 1, "revolution profile");
        var axis = ReferenceAt(entity, 2, "revolution axis");
        return new(profile, axis, ReadAxis(axis));
    }

    /// <summary>Reads an extrusion's profile reference and authored translation vector.</summary>
    /// <exception cref="StepGeometryDataException">The entity, profile reference, or vector definition is invalid.</exception>
    public StepExtrusionRecord ReadExtrusion(ulong id)
    {
        var entity = Entity(id, "SURFACE_OF_LINEAR_EXTRUSION");
        var profile = ReferencedGeometry(entity, 1, "extrusion profile");
        var vector = ReferenceAt(entity, 2, "extrusion vector");
        return new(profile, vector, ReadVector(vector));
    }

    /// <summary>Reads the basis reference, signed distance, and flag of a STEP offset surface.</summary>
    /// <exception cref="StepGeometryDataException">The entity, basis reference, distance, or logical flag is invalid.</exception>
    public StepOffsetSurfaceRecord ReadOffsetSurface(ulong id)
    {
        var entity = Entity(id, "OFFSET_SURFACE");
        return new(ReferencedGeometry(entity, 1, "offset surface basis"),
            ReadScaled(entity, 2, MillimetersPerLengthUnit, "offset distance"), ReadRequiredLogical(entity, 3));
    }

    /// <summary>Reads the definition of a STEP offset curve with its authored direction ratios.</summary>
    /// <exception cref="StepGeometryDataException">The entity, basis reference, distance, logical flag, or direction is invalid.</exception>
    public StepOffsetCurveRecord ReadOffsetCurve(ulong id)
    {
        var entity = Entity(id, "OFFSET_CURVE_3D");
        var basis = ReferencedGeometry(entity, 1, "offset curve basis");
        var distance = ReadScaled(entity, 2, MillimetersPerLengthUnit, "offset distance");
        var flag = ReadRequiredLogical(entity, 3);
        var direction = ReferenceAt(entity, 4, "offset reference direction");
        return new(basis, distance, flag, direction, ReadDirection(direction));
    }

    private ulong ReferencedGeometry(StepEntity entity, int index, string role) => Entity(ReferenceAt(entity, index, role)).Id;

    private static StepLogical ReadRequiredLogical(StepEntity entity, int index) =>
        EnumName(entity.Parameters.ElementAtOrDefault(index)) switch
        {
            "T" => StepLogical.True,
            "F" => StepLogical.False,
            "U" => StepLogical.Unknown,
            _ => throw new StepGeometryDataException(entity.Id, "Expected a STEP logical flag."),
        };
}
