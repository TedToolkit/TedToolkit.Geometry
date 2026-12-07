// Adapts the exact-class conversion in SolidCore's solidcore-convert/src/blend.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static ExactRoundSurfaceRecord WriteExactRound(ExactRoundFaceLabel round) =>
        new((ExactRoundClassRecord)round.Class, WriteContact(round.First), WriteContact(round.Second),
            round.Radius, round.SectionOrder, Write(round.ClassificationCenter), round.ClassificationTolerance,
            round.BallOnCollapsedSupport, round.RadiiCanChange, round.Leader is { } leader ? WriteCurve(leader) : null,
            new(round.LeaderMap.Offset, round.LeaderMap.Scale, round.LeaderMap.Axis == SurfaceParameterAxis.V),
            (ExactRoundNetKindRecord)round.NetKind, round.Chamfer is { } chamfer ? WriteChamfer(chamfer) : null)
        {
            Sagitta = round.Sagitta,
        };

    internal static ExactRoundFaceLabel ReadExactRound(ExactRoundSurfaceRecord round) =>
        new((ExactRoundClass)round.Class, ReadContact(round.First), ReadContact(round.Second),
            round.Radius, Read(round.ClassificationCenter), round.ClassificationTolerance,
            round.BallOnCollapsedSupport, round.RadiiCanChange, round.Leader is { } leader ? ReadCurve(leader) : null,
            new(round.LeaderMap.Offset, round.LeaderMap.Scale, round.LeaderMap.AlongV ? SurfaceParameterAxis.V : SurfaceParameterAxis.U),
            (ExactRoundNetKind)round.NetKind, round.Chamfer is { } chamfer ? ReadChamfer(chamfer) : null)
        {
            Sagitta = round.Sagitta,
        };

    internal static ExactChamferRecord WriteChamfer(ExactChamfer chamfer) => chamfer switch
    {
        SetbackChamfer sizes => new SetbackChamferRecord(sizes.FirstDistance, sizes.SecondDistance, sizes.WedgeAngleRadians),
        AngledChamfer sizes => new AngledChamferRecord(sizes.Distance, sizes.AngleRadians, sizes.WedgeAngleRadians),
        ChordChamfer size => new ChordChamferRecord(size.Length, size.WedgeAngleRadians),
        _ => throw new NotSupportedException("Unsupported chamfer sizes."),
    };

    internal static ExactChamfer ReadChamfer(ExactChamferRecord chamfer) => chamfer switch
    {
        SetbackChamferRecord sizes => new SetbackChamfer(sizes.FirstDistance, sizes.SecondDistance, sizes.WedgeAngleRadians),
        AngledChamferRecord sizes => new AngledChamfer(sizes.Distance, sizes.AngleRadians, sizes.WedgeAngleRadians),
        ChordChamferRecord size => new ChordChamfer(size.Length, size.WedgeAngleRadians),
        _ => throw new NotSupportedException("Unsupported chamfer sizes."),
    };

    private static ExactRoundContactRecord WriteContact(ExactRoundContact contact) =>
        new((BlendSupportKindRecord)contact.Kind, SurfaceConverter.ToRecord(contact.Form),
            new(contact.Parameters.X, contact.Parameters.Y), contact.CenterOffset);

    private static ExactRoundContact ReadContact(ExactRoundContactRecord contact) =>
        new((BlendSupportKind)contact.Kind, SurfaceConverter.ToKernel(contact.Form),
            new(contact.Parameters.X, contact.Parameters.Y), contact.CenterOffset);
}
