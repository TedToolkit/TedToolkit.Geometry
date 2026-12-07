using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>One station on an interpolated section.</summary>
/// <param name="Position">The station point.</param>
/// <param name="Leave">The direction into the blend at this end.</param>
/// <param name="Curvature">The curvature vector along that direction.</param>
/// <param name="CurvatureChange">The arc-length derivative of curvature.</param>
public readonly record struct SectionBlendFrameRecord(Coordinate3 Position, Coordinate3 Leave = default,
    Coordinate3 Curvature = default, Coordinate3 CurvatureChange = default);

/// <summary>The continuity and departure-speed adjustment at one end of the blend.</summary>
/// <param name="Order">The geometric order, zero for position and one through three for higher conditions.</param>
/// <param name="Crown">The adjustment to departure speed, in the interval [-0.9, 3].</param>
public readonly record struct SectionBlendEndRecord(int Order, double Crown = 0);

/// <summary>Retains a section blend's definition alongside its authored spline face.</summary>
/// <param name="Sections">Sections in blend order, each with the same station count.</param>
/// <param name="Start">The first section's conditions.</param>
/// <param name="End">The last section's conditions.</param>
public sealed record SectionBlendDefinitionRecord(ImmutableArray<ImmutableArray<SectionBlendFrameRecord>> Sections,
    SectionBlendEndRecord Start = default, SectionBlendEndRecord End = default) : SurfaceRecord
{
    /// <summary>Gets row-vector affine matrices in their application order, with sixteen values per matrix.</summary>
    public ImmutableArray<ImmutableArray<double>> Motions { get; init; } = [];

    /// <summary>Checks the section and station counts, end conditions, frame values, and motion matrices.</summary>
    /// <exception cref="ArgumentException">The record structure is invalid.</exception>
    public void ValidateStructure()
    {
        BrepRecord.Require(!Sections.IsDefault && Sections.Length is >= 2 and <= 50, "Invalid section blend count.");
        var count = Sections[0].IsDefault ? 0 : Sections[0].Length;
        BrepRecord.Require(count is >= 2 and <= 257 && Sections.All(row => !row.IsDefault && row.Length == count &&
            row.All(frame => frame.Position.IsFinite && frame.Leave.IsFinite && frame.Curvature.IsFinite && frame.CurvatureChange.IsFinite)),
            "Invalid section blend frames.");
        BrepRecord.Require(Start.Order is >= 0 and <= 3 && End.Order is >= 0 and <= 3 &&
            Start.Crown is >= -.9 and <= 3 && End.Crown is >= -.9 and <= 3, "Invalid section blend end conditions.");
        BrepRecord.Require(!Motions.IsDefault && Motions.All(matrix => !matrix.IsDefault && matrix.Length == 16 &&
            matrix.All(double.IsFinite) && matrix[3] == 0 && matrix[7] == 0 && matrix[11] == 0 && matrix[15] == 1),
            "Invalid section blend motion.");
    }
}
