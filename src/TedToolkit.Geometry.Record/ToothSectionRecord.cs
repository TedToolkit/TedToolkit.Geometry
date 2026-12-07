// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tool profile records in solidcore-record/src/shaft_spline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The floor of a tooth space from the following tooth corner to the preceding one.</summary>
public sealed record ToothSpaceSectionRecord(ImmutableArray<ToothOutlinePieceRecord> Floor, Coordinate2 StartCorner,
    Coordinate2 EndCorner, bool ClearsNeighbours, double Tolerance);

/// <summary>The segment range and angular features of an original tooth piece in the full loop.</summary>
public readonly record struct ToothProfileLoopPieceRecord(bool IsTop, ToothOutlineRoleRecord Role, double MiddleAngleRadians,
    double? CornerAngleRadians, int FirstSegment, int SegmentCount);

/// <summary>The directed profile segments of the whole outline and their mapping to the original pieces.</summary>
public sealed record ToothProfileLoopRecord(ImmutableArray<ProfileSegmentRecord> Segments, ImmutableArray<Coordinate2> Joints,
    ImmutableArray<ToothProfileLoopPieceRecord> Pieces);

/// <summary>A tooth-space floor closed by a radial arc and two radial sides.</summary>
public sealed record ToothRadialSectionRecord(ImmutableArray<ProfileSegmentRecord> Segments, ImmutableArray<int> FloorSpans,
    ImmutableArray<Coordinate2> Joints);

/// <summary>A tooth-space cutter's floor, closure, local corners and in-plane cutter axis.</summary>
public sealed record ToothCutterSectionRecord(ImmutableArray<ProfileSegmentRecord> Segments, ImmutableArray<int> FloorSpans,
    ImmutableArray<Coordinate2> Joints, double MiddleAngleRadians, Coordinate2 LocalBefore, Coordinate2 LocalAfter,
    Coordinate2 AxisOrigin, Coordinate2 AxisDirection);

/// <summary>The dimensions of an end chamfer on a cylindrical face or bore.</summary>
public readonly record struct EndChamferRecord(double Radius, double RadialSetback, double AxialSetback, double BeyondFaceEnd,
    double? FlushRadius = null);

/// <summary>A portable end chamfer polygon and the index of its sloped edge.</summary>
public sealed record EndChamferSectionRecord(ImmutableArray<Coordinate2> Corners, int SlopeIndex);

/// <summary>A refusal to construct an end chamfer.</summary>
public enum EndChamferRefusalRecord
{
    /// <summary>The section can be made.</summary>
    None,
    /// <summary>A number required to construct the section is nonfinite.</summary>
    Nonfinite,
    /// <summary>The face or one of the chamfer setbacks has no positive size.</summary>
    NoSize,
    /// <summary>A step leaves no exposed corner to chamfer.</summary>
    NoCorner,
    /// <summary>The chamfer reaches the axis or goes past it.</summary>
    ReachesAxis,
}

/// <summary>The kind of check that refused a portable shaft spline request or derivative profile.</summary>
public enum ShaftSplineRefusalKindRecord
{
    /// <summary>A value required for the selected form is missing.</summary>
    Required,
    /// <summary>A supplied value is nonfinite.</summary>
    Nonfinite,
    /// <summary>A value is outside the accepted range.</summary>
    OutOfRange,
    /// <summary>A hub diameter was given for a shaft-only request.</summary>
    HubDiameterWithoutHub,
    /// <summary>The requested hub requires an outside diameter.</summary>
    HubDiameterRequired,
    /// <summary>The chosen hub diameter leaves too little rim.</summary>
    InsufficientHubRim,
    /// <summary>A master spline angle has no selected form.</summary>
    MasterAngleWithoutForm,
    /// <summary>The cutter diameter exceeds the accepted range.</summary>
    InvalidCutterDiameter,
    /// <summary>The cutter does not reach beyond the tooth-space depth.</summary>
    CutterTooSmall,
    /// <summary>A chamfer shape has no axial setback.</summary>
    ChamferShapeWithoutSize,
    /// <summary>A chamfer shape includes both a radial setback and an angle.</summary>
    ConflictingChamferShape,
    /// <summary>The tooth profile has no root corner for an omitted master tooth.</summary>
    NoMasterToothCorner,
    /// <summary>The tooth profile has no tip corner for a wide master tooth.</summary>
    NoMasterSpaceCorner,
    /// <summary>The supplied dimensions or shape cannot define the requested geometry.</summary>
    InvalidGeometry,
    /// <summary>A required geometry bound could not be proved.</summary>
    GeometryUnproved,
    /// <summary>An outline must be fitted before converting its sampled curves to an exact profile.</summary>
    CurveNotFitted,
    /// <summary>A polynomial spline definition is invalid for the requested output.</summary>
    InvalidSpline,
    /// <summary>The requested tolerance is too small for the scale of the data.</summary>
    ToleranceTooFine,
    /// <summary>The corners of a tooth space lie at the same angle.</summary>
    CoincidentCornerAngles,
}

/// <summary>A portable spline refusal with its parameter name, optional limits and underlying check.</summary>
public sealed record ShaftSplineRefusalRecord(ShaftSplineRefusalKindRecord Kind, string? ParameterName = null, double? Value = null,
    double? Minimum = null, double? Maximum = null, string? RequiredUnit = null, string? Detail = null);
