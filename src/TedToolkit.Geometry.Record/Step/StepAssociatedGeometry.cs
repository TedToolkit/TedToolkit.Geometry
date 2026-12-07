// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts authored STEP associations and dependent definitions in solidcore-record/src/step/geom.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>The authored kind of a STEP curve associated with one or more surfaces.</summary>
public enum StepAssociatedCurveKind { Surface, Seam, Intersection, BoundedSurface }

/// <summary>The author's preferred representation of a curve on a surface.</summary>
public enum StepPreferredCurveRepresentation { Curve3d, FirstParameterCurve, SecondParameterCurve }

/// <summary>A STEP parameter curve linking one curve to an authored surface chart.</summary>
/// <param name="SurfaceId">The surface supplying the chart.</param>
/// <param name="CurveId">The single curve in the definitional representation.</param>
/// <param name="ParameterUnits">The two chart factors for decoding the parameter curve.</param>
public sealed record StepParameterCurveRecord(ulong SurfaceId, ulong CurveId, Coordinate2 ParameterUnits);

/// <summary>A direct surface reference or an authored parameter curve on a surface.</summary>
public abstract record StepSurfaceAssociationRecord
{
    private StepSurfaceAssociationRecord() { }

    /// <summary>A surface listed directly as associated geometry.</summary>
    public sealed record Surface(ulong SurfaceId) : StepSurfaceAssociationRecord;

    /// <summary>A referenced STEP parameter curve.</summary>
    public sealed record ParameterCurve(StepParameterCurveRecord Definition) : StepSurfaceAssociationRecord;
}

/// <summary>An authored spatial curve, its ordered surface associations, and the preferred representation.</summary>
/// <param name="SpatialCurveId">The authored spatial curve instance.</param>
/// <param name="Kind">The STEP type of the association.</param>
/// <param name="Preference">The representation selected by the author.</param>
/// <param name="Associations">The references or parameter curves in file order.</param>
public sealed record StepSurfaceCurveRecord(ulong SpatialCurveId, StepAssociatedCurveKind Kind,
    StepPreferredCurveRepresentation Preference, ImmutableArray<StepSurfaceAssociationRecord> Associations);

/// <summary>An authored revolution surface and its axis placement.</summary>
/// <param name="ProfileId">The profile curve instance.</param>
/// <param name="AxisId">The axis-one placement instance.</param>
/// <param name="Axis">The authored axis in model space.</param>
public sealed record StepRevolutionRecord(ulong ProfileId, ulong AxisId, StepAxisRecord Axis);

/// <summary>An authored linear extrusion surface and its translation definition.</summary>
/// <param name="ProfileId">The profile curve instance.</param>
/// <param name="VectorId">The vector instance.</param>
/// <param name="Vector">The authored orientation, magnitude, and factors of the translation.</param>
public sealed record StepExtrusionRecord(ulong ProfileId, ulong VectorId, StepVectorRecord Vector);

/// <summary>An authored signed offset of a surface.</summary>
/// <param name="BasisId">The basis surface instance.</param>
/// <param name="Distance">The offset in millimeters.</param>
/// <param name="SelfIntersecting">The authored self-intersection flag.</param>
public sealed record StepOffsetSurfaceRecord(ulong BasisId, double Distance, StepLogical SelfIntersecting);

/// <summary>An authored signed offset of a spatial curve.</summary>
/// <param name="BasisId">The basis curve instance.</param>
/// <param name="Distance">The offset in millimeters.</param>
/// <param name="SelfIntersecting">The authored self-intersection flag.</param>
/// <param name="DirectionId">The reference direction instance.</param>
/// <param name="ReferenceDirection">The unnormalized reference direction ratios.</param>
public sealed record StepOffsetCurveRecord(ulong BasisId, double Distance, StepLogical SelfIntersecting, ulong DirectionId,
    Coordinate3 ReferenceDirection);
