using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The certified profile and cap levels of a portable prism.</summary>
/// <param name="LowerLevel">The lower cap along the requested plane normal.</param>
/// <param name="UpperLevel">The upper cap along the requested plane normal.</param>
/// <param name="Region">The section in plane coordinates.</param>
/// <param name="Tolerance">The bound on the levels and frame conversion, in model units.</param>
/// <param name="Volume">An enclosure of the prism's volume.</param>
public sealed record PrismSectionRecord(double LowerLevel, double UpperLevel, PlanarProfileRegionRecord Region,
    double Tolerance, PrismVolumeInterval Volume);

public static partial class PlanarProfileOperations
{
    /// <summary>Gets the certified section of a portable body along the supplied frame normal.</summary>
    /// <param name="body">The body in model coordinates.</param>
    /// <param name="frame">The frame in which to report the section and levels.</param>
    /// <param name="cancellationToken">Cancels geometry and topology checks.</param>
    /// <returns>The certified section, or null when the geometry does not prove a uniform prism along that axis.</returns>
    /// <inheritdoc cref="Brep.TryGetPrismSection" path="/remarks|/exception"/>
    public static PrismSectionRecord? GetPrismSection(BrepRecord body, FrameRecord frame, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var geometry = BrepConverter.ToKernel(body);
        return geometry.TryGetPrismSection(FrameConverter.ToKernel(frame), out var section, cancellationToken)
            ? new(section.LowerLevel, section.UpperLevel, PlanarProfileConverter.ToRecord(section.Region), section.Tolerance,
                section.Volume) : null;
    }

    /// <summary>Determines whether two portable bodies certify the same uniform prism in model coordinates.</summary>
    /// <param name="first">The first body.</param>
    /// <param name="second">The second body, in the same model coordinates.</param>
    /// <param name="cancellationToken">Cancels axis and section comparisons.</param>
    /// <returns>True for identical certified prisms, false for proved differences, or null when no common axis is proved.</returns>
    /// <inheritdoc cref="Brep.IsEquivalentPrism" path="/exception"/>
    public static bool? AreEquivalentPrisms(BrepRecord first, BrepRecord second, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first);
        return a.IsEquivalentPrism(BrepConverter.ToKernel(second), cancellationToken);
    }
}
