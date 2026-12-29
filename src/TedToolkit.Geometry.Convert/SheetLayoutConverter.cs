using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts portable sheet layouts and their geometry.</summary>
public static class SheetLayoutConverter
{
    /// <summary>Copies the portable sheet into kernel charts and joint geometry.</summary>
    public static SheetDefinition ToKernel(SheetDefinitionRecord sheet)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        return new(sheet.Thickness, sheet.KFactor,
            [.. sheet.Panels.Select(panel => new SheetPanel(panel.Name, SheetPanelConverter.ToKernel(panel.Surface),
                PlanarProfileConverter.ToKernel(panel.Region)))],
            [.. sheet.Joints.Select(joint => new SheetJoint(Read(joint.First), Read(joint.Second), Read(joint.Connection)))],
            [.. sheet.Cuts.Select(cut => new SheetPanelCut(cut.Panel, PlanarProfileConverter.ToKernel(cut.Region)))])
        {
            Corners = [.. OrEmpty(sheet.Corners).Select(corner => new SheetCornerRelief(corner.FirstJoint, corner.SecondJoint,
                (SheetCornerReliefKind)corner.Kind, corner.Size))],
        };
    }

    /// <summary>Converts a portable position of a neutral panel chart.</summary>
    public static SheetPanelPlacement ToKernel(SheetPanelPlacementRecord placement) => new(placement.Panel, ToKernel(placement.Transform));

    /// <summary>Reads a finite planar rigid transform from its unit rotation and translation.</summary>
    public static RigidTransform2d ToKernel(RigidTransform2dRecord transform) => RigidTransform2d.Read(transform.Cosine, transform.Sine,
        new(transform.Translation.X, transform.Translation.Y));

    /// <summary>Copies a rigid transform into its portable form.</summary>
    public static RigidTransform2dRecord ToRecord(RigidTransform2d transform) =>
        new(transform.Cosine, transform.Sine, new(transform.Translation.X, transform.Translation.Y));

    /// <summary>Reads the sheet edge cutback rule from its portable form.</summary>
    public static SheetRipLap ToKernel(SheetRipLapRecord lap) => lap switch
    {
        SheetRipLapRecord.Miter miter => new SheetRipLap.Miter(miter.Gap),
        SheetRipLapRecord.Fixed fixedLap => new SheetRipLap.Fixed(fixedLap.FirstDistance, fixedLap.SecondDistance),
        _ => throw new ArgumentException("The portable sheet rip lap is unsupported.", nameof(lap)),
    };

    /// <summary>Writes the sheet edge cutback rule to its portable form.</summary>
    public static SheetRipLapRecord ToRecord(SheetRipLap lap) => lap switch
    {
        SheetRipLap.Miter miter => new SheetRipLapRecord.Miter(miter.Gap),
        SheetRipLap.Fixed fixedLap => new SheetRipLapRecord.Fixed(fixedLap.FirstDistance, fixedLap.SecondDistance),
        _ => throw new ArgumentException("The sheet rip lap is unsupported.", nameof(lap)),
    };

    /// <summary>Copies the developed sheet, preserving panel slots and component order.</summary>
    public static SheetDevelopmentRecord ToRecord(SheetDevelopment development)
    {
        ArgumentNullException.ThrowIfNull(development);
        return new([.. development.Placements.Select(ToRecord)],
            [.. development.Panels.Select(panel => panel is null ? null : SheetPanelConverter.ToRecord(panel))],
            development.Pieces,
            [.. development.Bends.Select(bend => new DevelopedSheetBendRecord(bend.Joint, bend.FirstPanel, bend.SecondPanel,
                PlanarProfileConverter.ToRecord(bend.Region), Write(bend.Near), Write(bend.Far)))],
            [.. development.Trims.Select(trim => new DevelopedSheetTrimRecord(trim.Panel, trim.Joint,
                PlanarProfileConverter.ToRecord(trim.Region), Write(trim.Tangent)))],
            [.. development.LoopMismatches.Select(loop => new SheetJointMismatchRecord(loop.Joint, loop.Distance, loop.AngleRadians))],
            [.. development.Cuts.Select(PlanarProfileConverter.ToRecord)])
        {
            Unrelieved = [.. OrEmpty(development.Unrelieved).Select(end => new UnrelievedSheetEndRecord(end.Joint, end.Panel, end.Along))],
        };
    }

    /// <summary>Reads a portable developed sheet, retaining its geometry and panel order.</summary>
    public static SheetDevelopment ToKernel(SheetDevelopmentRecord development)
    {
        ArgumentNullException.ThrowIfNull(development);
        return new([.. OrEmpty(development.Placements).Select(ToKernel)],
            [.. OrEmpty(development.Panels).Select(panel => panel is null ? null : SheetPanelConverter.ToKernel(panel))],
            OrEmpty(development.Pieces),
            [.. OrEmpty(development.Bends).Select(bend => new DevelopedSheetBend(bend.Joint, bend.FirstPanel, bend.SecondPanel,
                PlanarProfileConverter.ToKernel(bend.Region), Read(bend.Near), Read(bend.Far)))],
            [.. OrEmpty(development.Trims).Select(trim => new DevelopedSheetTrim(trim.Panel, trim.Joint,
                PlanarProfileConverter.ToKernel(trim.Region), Read(trim.Tangent)))],
            [.. OrEmpty(development.LoopMismatches).Select(loop => new SheetJointMismatch(loop.Joint, loop.Distance, loop.AngleRadians))],
            [.. OrEmpty(development.Cuts).Select(PlanarProfileConverter.ToKernel)])
        {
            Unrelieved = [.. OrEmpty(development.Unrelieved).Select(end => new UnrelievedSheetEnd(end.Joint, end.Panel, end.Along))],
        };
    }

    private static ImmutableArray<T> OrEmpty<T>(ImmutableArray<T> values) => values.IsDefault ? [] : values;

    private static SheetJointAnchor Read(SheetJointAnchorRecord anchor) =>
        new(anchor.Panel, new(anchor.Origin.X, anchor.Origin.Y), new(anchor.Direction.X, anchor.Direction.Y));

    private static SheetConnection Read(SheetConnectionRecord connection) => connection switch
    {
        SheetConnectionRecord.Seam => new SheetConnection.Seam(),
        SheetConnectionRecord.Rip rip => new SheetConnection.Rip(
            [.. OrEmpty(rip.FirstEdge).Select(p => new Point2d(p.X, p.Y))],
            [.. OrEmpty(rip.SecondEdge).Select(p => new Point2d(p.X, p.Y))],
            OrEmpty(rip.TurnsRadians), ToKernel(rip.Lap))
        {
            FirstCurves = [.. OrEmpty(rip.FirstCurves).Select(PlanarProfileConverter.ToKernel)],
            SecondCurves = [.. OrEmpty(rip.SecondCurves).Select(PlanarProfileConverter.ToKernel)],
        },
        SheetConnectionRecord.Bend bend => new SheetConnection.Bend(bend.AngleRadians, bend.InsideRadius, bend.TowardMaterial,
            (SheetBendDatum)bend.Datum, new(bend.Near.Start, bend.Near.End), new(bend.Far.Start, bend.Far.End))
        {
            FirstTail = bend.TrimFirstTail ? SheetBendTail.Trim : SheetBendTail.Keep,
            SecondTail = bend.TrimSecondTail ? SheetBendTail.Trim : SheetBendTail.Keep,
            StartRelief = Read(bend.StartRelief),
            EndRelief = Read(bend.EndRelief),
        },
        _ => throw new ArgumentException("The portable sheet connection is unsupported.", nameof(connection)),
    };

    private static SheetBendRelief? Read(SheetBendReliefRecord? relief) => relief switch
    {
        null => null,
        SheetBendReliefRecord.Notch => new SheetBendRelief.Notch(),
        SheetBendReliefRecord.Outline => new SheetBendRelief.Outline(),
        SheetBendReliefRecord.Slot slot => new SheetBendRelief.Slot(slot.Width, slot.Depth),
        SheetBendReliefRecord.Obround obround => new SheetBendRelief.Obround(obround.Width, obround.Depth),
        SheetBendReliefRecord.Tear tear => new SheetBendRelief.Tear(new(tear.Normal.X, tear.Normal.Y, tear.Normal.Z), tear.Offset),
        _ => throw new ArgumentException("The portable bend relief is unsupported.", nameof(relief)),
    };

    private static ProfileLineRecord Write(ProfileLine line) => new(new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y));

    private static ProfileLine Read(ProfileLineRecord line) => (ProfileLine)PlanarProfileConverter.ToKernel(line);
}
