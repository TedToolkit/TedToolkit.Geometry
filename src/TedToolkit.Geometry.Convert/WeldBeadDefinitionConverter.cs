using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps rebuildable weld section face definitions to and from portable geometry records.</summary>
public static class WeldBeadDefinitionConverter
{
    /// <summary>Copies a section face definition to its portable form.</summary>
    /// <param name="definition">The original weld face definition.</param>
    /// <returns>The input geometry and rigid motion history of the face.</returns>
    public static WeldBeadSectionDefinitionRecord ToRecord(WeldBeadSectionDefinition definition)
    {
        ArgumentNullException.ThrowIfNull(definition);
        var curve = definition.Leader is CircularArc3d arc ? (ICurve3d)arc.Circle : definition.Leader;
        var leader = CurveConverter.ToRecord(curve);
        return new(leader, WriteSupport(definition.FirstSupport), WriteSupport(definition.SecondSupport),
            definition.Span.Min, definition.Span.Max, definition.FirstLeg, definition.SecondLeg, definition.Sagitta,
            definition.Tolerance, definition.Ramp is { } end
                ? new(end.TipParameter, end.FullSectionParameter, end.Shape == WeldBeadEnd.Round) : null,
            [.. definition.Placements.Select(FrameConverter.ToRecord)]);
    }

    /// <summary>Validates a portable definition and reconstructs the data needed to rebuild its section face.</summary>
    /// <param name="record">The portable weld face data.</param>
    /// <returns>The original geometry, sizes, end law and placement history.</returns>
    /// <exception cref="ArgumentException">The interval, sizes, tolerance, end zone or placement are invalid.</exception>
    public static WeldBeadSectionDefinition ToKernel(WeldBeadSectionDefinitionRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        record.ValidateStructure();
        var span = new ParameterInterval(record.Start, record.End);
        ICurve3d leader;
        if (record.Leader is CircleRecord circle)
        {
            if (!CurveConverter.TryToCircularArc(circle, span.Min, span.Max, out var arc))
                throw new ArgumentException("The weld face does not have a valid circular leader.", nameof(record));
            leader = arc;
        }
        else
        {
            leader = CurveConverter.ToKernel(record.Leader);
        }
        if (!(span.Min >= leader.DomainStart && span.Max <= leader.DomainEnd))
            throw new ArgumentException("The span is outside the leader's domain.", nameof(record));
        WeldBeadEndRamp? ramp = null;
        if (record.Ramp is { } end)
            ramp = new(end.Tip, end.FullSection, end.Rounded ? WeldBeadEnd.Round : WeldBeadEnd.Taper);
        ImmutableArray<Frame3d> placements = record.Placements.IsDefault ? [] :
            [.. record.Placements.Select(FrameConverter.ToKernel)];
        return new(leader, ReadSupport(record.FirstSupport), ReadSupport(record.SecondSupport), span, record.FirstLeg,
            record.SecondLeg, record.Sagitta, record.Tolerance, ramp, placements);
    }

    private static WeldBeadSupportRecord WriteSupport(WeldBeadFootSolver support) =>
        new(SurfaceConverter.ToRecord(support.Support), support.ReverseSide);

    private static WeldBeadFootSolver ReadSupport(WeldBeadSupportRecord support) =>
        new(SurfaceConverter.ToKernel(support.Surface), support.ReverseSide);
}
