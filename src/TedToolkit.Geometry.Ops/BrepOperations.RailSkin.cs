using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A section plane and its ordered portable curve inputs.</summary>
/// <param name="Origin">A point on the section plane.</param>
/// <param name="Normal">The section plane normal.</param>
/// <param name="Curves">The curves in section order.</param>
public sealed record RailLoftSectionRecord(Coordinate3 Origin, Coordinate3 Normal, ImmutableArray<CurveRecord> Curves);

/// <summary>The portable plane in which a guide crosses an authored loft section.</summary>
public sealed record RailSectionPlaneRecord(Coordinate3 Origin, Coordinate3 Normal);

/// <summary>A portable spatial loft profile and its optional crossing plane.</summary>
/// <param name="Curves">The ordered profile curves.</param>
/// <param name="Plane">The guide crossing plane, or null to locate anchors in space.</param>
public sealed record SpatialRailLoftSectionRecord(ImmutableArray<CurveRecord> Curves, RailSectionPlaneRecord? Plane = null);

/// <summary>The portable body and its rail certificate diagnostics.</summary>
/// <param name="Body">The sewn geometry and topology.</param>
/// <param name="WireCount">The number of authored and inserted wires in the final skin.</param>
/// <param name="RailBounds">Model-space upper bounds in input rail order.</param>
public sealed record RailSkinRecordResult(BrepRecord Body, int WireCount, ImmutableArray<double> RailBounds);

public static partial class BrepOperations
{
    /// <summary>Builds a certified rail-guided loft from portable sections and rails.</summary>
    /// <param name="sections">The ordered section inputs.</param>
    /// <param name="rails">One to sixteen guides crossing every section plane.</param>
    /// <param name="options">The fit, end conditions, tolerance and wire budget.</param>
    /// <param name="cancellationToken">Cancels construction and certification.</param>
    /// <returns>The resulting B-rep record and the per-rail upper bounds.</returns>
    /// <seealso cref="BrepPrimitives.CreateRailLoft"/>
    public static RailSkinRecordResult CreateRailLoft(ReadOnlySpan<RailLoftSectionRecord> sections, ReadOnlySpan<CurveRecord> rails,
        RailSkinOptions options, CancellationToken cancellationToken = default)
    {
        var inputs = new RailLoftSection[sections.Length];
        for (var i = 0; i < inputs.Length; i++)
        {
            var section = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            if (section.Curves.IsDefaultOrEmpty)
                throw new ArgumentException("Supply curves for every loft section.", nameof(sections));
            var (p, n) = (section.Origin, section.Normal);
            inputs[i] = new(new(new(p.X, p.Y, p.Z), new(n.X, n.Y, n.Z)), [.. section.Curves.Select(CurveConverter.ToKernel)]);
        }
        return ReadRailSkinRecord(BrepPrimitives.CreateRailLoft(inputs, ReadRailCurves(rails), options, cancellationToken));
    }

    /// <summary>Builds a certified portable rail loft through planar and spatial profiles.</summary>
    /// <param name="sections">The ordered portable section profiles.</param>
    /// <param name="rails">One to sixteen guides meeting each section in sequence.</param>
    /// <param name="options">The fit, end conditions, rail tolerance and wire budget.</param>
    /// <param name="cancellationToken">Cancels conversion, construction and certification.</param>
    /// <returns>The portable loft and the certified deviation for each guide.</returns>
    /// <seealso cref="BrepPrimitives.CreateSpatialRailLoft"/>
    public static RailSkinRecordResult CreateSpatialRailLoft(ReadOnlySpan<SpatialRailLoftSectionRecord> sections,
        ReadOnlySpan<CurveRecord> rails, RailSkinOptions options, CancellationToken cancellationToken = default)
    {
        var inputs = new SpatialRailLoftSection[sections.Length];
        for (var i = 0; i < inputs.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var item = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            if (item.Curves.IsDefaultOrEmpty)
                throw new ArgumentException("Supply curves for every loft section.", nameof(sections));
            Plane3d? plane = item.Plane is { } record
                ? new(new(record.Origin.X, record.Origin.Y, record.Origin.Z), new(record.Normal.X, record.Normal.Y, record.Normal.Z))
                : null;
            inputs[i] = new([.. item.Curves.Select(CurveConverter.ToKernel)], plane);
        }
        return ReadRailSkinRecord(BrepPrimitives.CreateSpatialRailLoft(inputs, ReadRailCurves(rails), options, cancellationToken));
    }

    /// <summary>Builds a certified two-rail sweep from portable profile and rail curves.</summary>
    /// <param name="profile">The open profile attached to the rail starts.</param>
    /// <param name="firstRail">The rail starting at either endpoint.</param>
    /// <param name="secondRail">The rail starting at the other endpoint.</param>
    /// <param name="options">The fit, degree, tolerance and wire budget.</param>
    /// <param name="cancellationToken">Cancels construction and certification.</param>
    /// <returns>The resulting B-rep record and both rail bounds.</returns>
    /// <seealso cref="BrepPrimitives.CreateTwoRailSweep"/>
    public static RailSkinRecordResult CreateTwoRailSweep(ReadOnlySpan<CurveRecord> profile, CurveRecord firstRail, CurveRecord secondRail,
        RailSkinOptions options, CancellationToken cancellationToken = default) =>
        ReadRailSkinRecord(BrepPrimitives.CreateTwoRailSweep(ReadRailCurves(profile),
            CurveConverter.ToKernel(firstRail), CurveConverter.ToKernel(secondRail), options, cancellationToken));

    private static ICurve3d[] ReadRailCurves(ReadOnlySpan<CurveRecord> curves)
    {
        var result = new ICurve3d[curves.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = CurveConverter.ToKernel(curves[i]);
        return result;
    }

    private static RailSkinRecordResult ReadRailSkinRecord(RailSkinResult result) =>
        new(BrepConverter.ToRecordWithRadialUses(result.Body), result.WireCount, result.RailBounds);
}
