// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable shaft spline conversion in solidcore-convert/src/shaft_spline.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Copies portable shaft spline data while preserving authored dimensions, directed pieces and tool positions.</summary>
public static class ShaftSplineConverter
{
    /// <summary>Copies the portable planning inputs into the geometry kernel.</summary>
    public static ShaftSplineParameters ToKernel(ShaftSplineParametersRecord input)
    {
        ArgumentNullException.ThrowIfNull(input);
        return new()
        {
            Form = input.Form switch
            {
                ShaftSplineFormRecord.Involute => ShaftSplineForm.Involute,
                ShaftSplineFormRecord.Straight => ShaftSplineForm.Straight,
                ShaftSplineFormRecord.Serration => ShaftSplineForm.Serration,
                _ => throw new ArgumentOutOfRangeException(nameof(input.Form)),
            },
            Target = input.Target switch
            {
                ShaftSplineTargetRecord.Shaft => ShaftSplineTarget.Shaft,
                ShaftSplineTargetRecord.Hub => ShaftSplineTarget.Hub,
                ShaftSplineTargetRecord.Both => ShaftSplineTarget.Both,
                _ => throw new ArgumentOutOfRangeException(nameof(input.Target)),
            },
            ToothCount = input.ToothCount, Length = input.Length, Module = input.Module,
            PressureAngleDegrees = input.PressureAngleDegrees, Addendum = input.Addendum, Dedendum = input.Dedendum,
            RootFillet = input.RootFillet, ProfileShift = input.ProfileShift, Thinning = input.Thinning,
            HubAddendum = input.HubAddendum, TipClearance = input.TipClearance, FormClearance = input.FormClearance,
            MajorDiameter = input.MajorDiameter, MinorDiameter = input.MinorDiameter, ToothWidth = input.ToothWidth,
            FlankAngleDegrees = input.FlankAngleDegrees, RootRound = input.RootRound,
            TipTreatment = input.TipTreatment switch
            {
                ShaftSplineTipRecord.Plain => ToothTipFinish.Treatment.Plain,
                ShaftSplineTipRecord.Chamfer => ToothTipFinish.Treatment.Chamfer,
                ShaftSplineTipRecord.Round => ToothTipFinish.Treatment.Round,
                _ => throw new ArgumentOutOfRangeException(nameof(input.TipTreatment)),
            },
            TipSize = input.TipSize, MajorClearance = input.MajorClearance, MinorClearance = input.MinorClearance,
            HubTipRound = input.HubTipRound, SideClearance = input.SideClearance, HubRootRound = input.HubRootRound,
            HubDiameter = input.HubDiameter,
            Master = input.Master switch
            {
                null => null,
                MasterSplineFormRecord.ToothLeftOut => MasterSplineForm.ToothLeftOut,
                MasterSplineFormRecord.WideTooth => MasterSplineForm.WideTooth,
                _ => throw new ArgumentOutOfRangeException(nameof(input.Master)),
            },
            MasterAngleDegrees = input.MasterAngleDegrees, CutterDiameter = input.CutterDiameter,
            EndChamfer = new(input.EndChamfer.AxialSetback, input.EndChamfer.RadialSetback, input.EndChamfer.AngleDegrees),
            EntryChamfer = new(input.EntryChamfer.AxialSetback, input.EntryChamfer.RadialSetback, input.EntryChamfer.AngleDegrees),
        };
    }

    /// <summary>Copies the planned pair, relative phase and tool positions to a portable plan.</summary>
    public static ShaftSplinePlanRecord ToRecord(ShaftSplinePlan plan)
    {
        ArgumentNullException.ThrowIfNull(plan);
        var dimensions = plan.Dimensions;
        var made = new ShaftSplineDimensionsRecord(dimensions.ToothCount, dimensions.ShaftMajorDiameter, dimensions.ShaftMinorDiameter,
            dimensions.HubMajorDiameter, dimensions.HubMinorDiameter, dimensions.PitchDiameter, dimensions.BaseDiameter, dimensions.FormDiameter,
            dimensions.IsUndercut, dimensions.SharpTipDiameter, dimensions.SideClearanceEach, dimensions.TipGap, dimensions.RootGap, dimensions.FormGap,
            dimensions.TurningPlayDegrees, dimensions.AssemblyPositions, dimensions.MasterToothIndex, dimensions.MasterTurnDegrees, dimensions.FlankTolerance);
        var master = plan.Master is { } keyed ? new MasterSplinePlacementRecord(keyed.Placement.ToothIndex, keyed.Placement.RotationRadians,
            keyed.MiddleRadians, ToRecord(keyed.ShaftArc), ToRecord(keyed.HubArc), ToRecord(plan.HubArcOnShaft ?? keyed.HubArc)) : null;
        return new(ToRecord(plan.Pair.First.Outline), ToRecord(plan.Pair.Second.Outline), plan.Pair.SecondStartAngle, made, master,
            plan.ToothPitchRadians, plan.ReferenceToothAngleRadians, ToRecord(plan.EndChamfer), ToRecord(plan.EntryChamfer),
            plan.ShaftSeamRadians, plan.HubSeamRadians, [.. plan.SpacedTeeth.Select(t => new ShaftSplineSpacedToothRecord(t.ToothIndex, t.AngleRadians))]);
    }

    /// <summary>Stores the outline's authored tooth pieces, radial bounds and pitch.</summary>
    public static ToothOutlineRecord ToRecord(ToothOutline outline)
    {
        ArgumentNullException.ThrowIfNull(outline);
        return new(outline.ToothCount, outline.PitchAngle, [.. outline.ToothPieces.Select(ToRecord)], outline.Tolerance,
            outline.MinimumRadius, outline.MaximumRadius);
    }

    /// <summary>Builds a checked geometric outline from its repeat count, pieces and chord tolerance.</summary>
    /// <remarks>The checked outline computes its own pitch and radial bounds.</remarks>
    public static ToothOutline ToKernel(ToothOutlineRecord outline)
    {
        ArgumentNullException.ThrowIfNull(outline);
        return ToothOutline.Create(outline.ToothCount, ReadOutlinePieces(outline.Pieces).AsSpan(), outline.Tolerance);
    }

    /// <summary>Copies the directed pieces for tooth-outline queries.</summary>
    public static ImmutableArray<ToothOutlinePiece> ReadOutlinePieces(ImmutableArray<ToothOutlinePieceRecord> pieces) =>
        pieces.IsDefaultOrEmpty ? [] : [.. pieces.Select(ReadOutlinePiece)];

    /// <summary>Copies directed pieces for profile conversion, including section splines up to the kernel's degree limit.</summary>
    public static ImmutableArray<ToothSectionPiece> ReadSectionPieces(ImmutableArray<ToothOutlinePieceRecord> pieces) =>
        pieces.IsDefaultOrEmpty ? [] : [.. pieces.Select(ReadSectionPiece)];

    /// <summary>Stores a section's original floor and corners in their traversal order.</summary>
    public static ToothSpaceSectionRecord ToRecord(ToothSpaceSection section, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(section);
        return new([.. section.Floor.Select(ToRecord)], Write(section.StartCorner), Write(section.EndCorner), section.ClearsNeighbours, tolerance);
    }

    /// <summary>Stores the profile segments, joint positions and authored piece mapping of the loop.</summary>
    public static ToothProfileLoopRecord ToRecord(ToothProfileLoop loop)
    {
        ArgumentNullException.ThrowIfNull(loop);
        return new([.. loop.Segments.Select(PlanarProfileConverter.ToRecord)], [.. loop.Joints.Select(Write)],
            [.. loop.Pieces.Select(piece => new ToothProfileLoopPieceRecord(piece.IsTop, Write(piece.Role), piece.MiddleAngleRadians,
                piece.CornerAngleRadians, piece.FirstSegment, piece.SegmentCount))]);
    }

    /// <summary>Stores a tooth-space closure with its floor spans and joints.</summary>
    public static ToothRadialSectionRecord ToRecord(ToothRadialSection section)
    {
        ArgumentNullException.ThrowIfNull(section);
        return new([.. section.Segments.Select(PlanarProfileConverter.ToRecord)], section.FloorSpans, [.. section.Joints.Select(Write)]);
    }

    /// <summary>Stores the cutter section, including the axis origin and direction.</summary>
    public static ToothCutterSectionRecord ToRecord(ToothCutterSection section)
    {
        ArgumentNullException.ThrowIfNull(section);
        return new([.. section.Segments.Select(PlanarProfileConverter.ToRecord)], section.FloorSpans, [.. section.Joints.Select(Write)],
            section.MiddleAngleRadians, Write(section.LocalBefore), Write(section.LocalAfter), Write(section.AxisOrigin),
            new(section.AxisDirection.X, section.AxisDirection.Y));
    }

    /// <summary>Copies the request for an end chamfer without using a part or coordinate frame.</summary>
    public static EndChamfer ToKernel(EndChamferRecord chamfer) =>
        new(chamfer.Radius, chamfer.RadialSetback, chamfer.AxialSetback, chamfer.BeyondFaceEnd, chamfer.FlushRadius);

    /// <summary>Copies the resulting end chamfer polygon and slope index.</summary>
    public static EndChamferSectionRecord ToRecord(EndChamferSection section)
    {
        ArgumentNullException.ThrowIfNull(section);
        return new([.. section.Corners.Select(Write)], section.SlopeIndex);
    }

    /// <summary>Copies the end chamfer's refusal to the corresponding portable reason.</summary>
    public static EndChamferRefusalRecord ToRecord(EndChamferRefusal refusal) => refusal switch
    {
        EndChamferRefusal.None => EndChamferRefusalRecord.None,
        EndChamferRefusal.Nonfinite => EndChamferRefusalRecord.Nonfinite,
        EndChamferRefusal.NoSize => EndChamferRefusalRecord.NoSize,
        EndChamferRefusal.NoCorner => EndChamferRefusalRecord.NoCorner,
        EndChamferRefusal.ReachesAxis => EndChamferRefusalRecord.ReachesAxis,
        _ => throw new ArgumentOutOfRangeException(nameof(refusal)),
    };

    /// <summary>Copies a planning failure and its named parameter. Nonfinite diagnostic numbers become absent.</summary>
    public static ShaftSplineRefusalRecord ToRecord(ShaftSplinePlanException refusal)
    {
        ArgumentNullException.ThrowIfNull(refusal);
        var kind = refusal.Reason switch
        {
            ShaftSplinePlanRefusal.Required => ShaftSplineRefusalKindRecord.Required,
            ShaftSplinePlanRefusal.Nonfinite => ShaftSplineRefusalKindRecord.Nonfinite,
            ShaftSplinePlanRefusal.OutOfRange => ShaftSplineRefusalKindRecord.OutOfRange,
            ShaftSplinePlanRefusal.HubDiameterWithoutHub => ShaftSplineRefusalKindRecord.HubDiameterWithoutHub,
            ShaftSplinePlanRefusal.HubDiameterRequired => ShaftSplineRefusalKindRecord.HubDiameterRequired,
            ShaftSplinePlanRefusal.InsufficientHubRim => ShaftSplineRefusalKindRecord.InsufficientHubRim,
            ShaftSplinePlanRefusal.MasterAngleWithoutForm => ShaftSplineRefusalKindRecord.MasterAngleWithoutForm,
            ShaftSplinePlanRefusal.InvalidCutterDiameter => ShaftSplineRefusalKindRecord.InvalidCutterDiameter,
            ShaftSplinePlanRefusal.CutterTooSmall => ShaftSplineRefusalKindRecord.CutterTooSmall,
            ShaftSplinePlanRefusal.ChamferShapeWithoutSize => ShaftSplineRefusalKindRecord.ChamferShapeWithoutSize,
            ShaftSplinePlanRefusal.ConflictingChamferShape => ShaftSplineRefusalKindRecord.ConflictingChamferShape,
            ShaftSplinePlanRefusal.NoMasterToothCorner => ShaftSplineRefusalKindRecord.NoMasterToothCorner,
            ShaftSplinePlanRefusal.NoMasterSpaceCorner => ShaftSplineRefusalKindRecord.NoMasterSpaceCorner,
            ShaftSplinePlanRefusal.InvalidGeometry => ShaftSplineRefusalKindRecord.InvalidGeometry,
            ShaftSplinePlanRefusal.GeometryUnproved => ShaftSplineRefusalKindRecord.GeometryUnproved,
            _ => throw new ArgumentOutOfRangeException(nameof(refusal)),
        };
        return new(kind, refusal.ParameterName, Finite(refusal.Value), Finite(refusal.Minimum), Finite(refusal.Maximum),
            refusal.RequiredUnit, refusal.Detail);
    }

    /// <summary>Copies a tool profile failure and any finite distance bound.</summary>
    public static ShaftSplineRefusalRecord ToRecord(ToothSectionException refusal)
    {
        ArgumentNullException.ThrowIfNull(refusal);
        var kind = refusal.Reason switch
        {
            ToothSectionRefusal.CurveNotFitted => ShaftSplineRefusalKindRecord.CurveNotFitted,
            ToothSectionRefusal.InvalidSpline => ShaftSplineRefusalKindRecord.InvalidSpline,
            ToothSectionRefusal.ToleranceTooFine => ShaftSplineRefusalKindRecord.ToleranceTooFine,
            ToothSectionRefusal.UnprovedSpline => ShaftSplineRefusalKindRecord.GeometryUnproved,
            ToothSectionRefusal.NonfiniteCorner => ShaftSplineRefusalKindRecord.Nonfinite,
            ToothSectionRefusal.CoincidentCornerAngles => ShaftSplineRefusalKindRecord.CoincidentCornerAngles,
            _ => throw new ArgumentOutOfRangeException(nameof(refusal)),
        };
        return new(kind, Value: Finite(refusal.ReachedBound), Detail: refusal.Reason.ToString());
    }

    private static ToothSectionPiece ReadSectionPiece(ToothOutlinePieceRecord piece) => piece is ToothOutlinePieceRecord.Spline spline
        ? new(new BSplineCurve2d(spline.Degree, spline.Controls.IsDefaultOrEmpty ? [] : [.. spline.Controls.Select(Read)], spline.Knots.AsSpan()), Read(spline.Role))
        : new(ReadOutlinePiece(piece));

    private static ToothOutlinePiece ReadOutlinePiece(ToothOutlinePieceRecord piece) => piece switch
    {
        ToothOutlinePieceRecord.Line line => new ToothOutlinePiece.Line(Read(line.Start), Read(line.End), Read(line.Role)),
        ToothOutlinePieceRecord.Arc arc => new ToothOutlinePiece.Arc(Read(arc.Center), arc.Radius, arc.StartAngleRadians, arc.SweepRadians, Read(arc.Role)),
        ToothOutlinePieceRecord.Polyline curve => new ToothOutlinePiece.Polyline(curve.Points.IsDefaultOrEmpty ? [] : [.. curve.Points.Select(Read)], Read(curve.Role)),
        ToothOutlinePieceRecord.Spline spline => new ToothOutlinePiece.Spline(new ToothSplineCurve(spline.Degree,
            spline.Controls.IsDefaultOrEmpty ? [] : [.. spline.Controls.Select(Read)], spline.Knots.AsSpan()), Read(spline.Role)),
        _ => throw new ArgumentException("The portable tooth piece is invalid.", nameof(piece)),
    };

    private static ToothOutlinePieceRecord ToRecord(ToothOutlinePiece piece) => piece switch
    {
        ToothOutlinePiece.Line line => new ToothOutlinePieceRecord.Line(Write(line.Start), Write(line.End), Write(line.Role)),
        ToothOutlinePiece.Arc arc => new ToothOutlinePieceRecord.Arc(Write(arc.Center), arc.Radius, arc.StartAngle, arc.Sweep, Write(arc.Role)),
        ToothOutlinePiece.Polyline curve => new ToothOutlinePieceRecord.Polyline(curve.Points.IsDefaultOrEmpty ? [] : [.. curve.Points.Select(Write)], Write(curve.Role)),
        ToothOutlinePiece.Spline spline => new ToothOutlinePieceRecord.Spline(spline.Curve.Degree, [.. spline.Curve.Knots],
            [.. spline.Curve.ControlPoints.ToArray().Select(Write)], Write(spline.Role)),
        _ => throw new ArgumentException("The tooth piece is unsupported.", nameof(piece)),
    };

    private static ToothOutlineRole Read(ToothOutlineRoleRecord role) => role switch
    {
        ToothOutlineRoleRecord.Flank => ToothOutlineRole.Flank,
        ToothOutlineRoleRecord.Fillet => ToothOutlineRole.Fillet,
        ToothOutlineRoleRecord.Tip => ToothOutlineRole.Tip,
        ToothOutlineRoleRecord.Root => ToothOutlineRole.Root,
        _ => throw new ArgumentOutOfRangeException(nameof(role)),
    };

    private static ToothOutlineRoleRecord Write(ToothOutlineRole role) => role switch
    {
        ToothOutlineRole.Flank => ToothOutlineRoleRecord.Flank,
        ToothOutlineRole.Fillet => ToothOutlineRoleRecord.Fillet,
        ToothOutlineRole.Tip => ToothOutlineRoleRecord.Tip,
        ToothOutlineRole.Root => ToothOutlineRoleRecord.Root,
        _ => throw new ArgumentOutOfRangeException(nameof(role)),
    };

    private static MasterSplineArcRecord ToRecord(MasterSplineArc arc) => new(arc.Radius, arc.StartAngle, arc.EndAngle);
    private static ShaftSplineChamferSizeRecord? ToRecord(ShaftSplineChamferSize? size) =>
        size is { } value ? new(value.AxialSetback, value.RadialSetback) : null;
    private static double? Finite(double? value) => value is { } number && double.IsFinite(number) ? number : null;
    private static Point2d Read(Coordinate2 point) => new(point.X, point.Y);
    private static Coordinate2 Write(Point2d point) => new(point.X, point.Y);
}
