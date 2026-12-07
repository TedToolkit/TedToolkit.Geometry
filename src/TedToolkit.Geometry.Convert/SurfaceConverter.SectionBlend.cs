using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    /// <summary>Copies the original section frames and the ordered motion history to a portable record.</summary>
    /// <param name="definition">The blend definition carried by a spline face.</param>
    /// <returns>The definition in the portable coordinate representation.</returns>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    /// <exception cref="ArgumentException">An ordered section or its stations are absent.</exception>
    public static SectionBlendDefinitionRecord ToRecord(SectionBlendDefinition definition)
    {
        ArgumentNullException.ThrowIfNull(definition);
        if (definition.Sections.IsDefault || definition.Sections.Any(row => row.IsDefault))
            throw new ArgumentException("A section blend requires its ordered station arrays.", nameof(definition));
        return new([.. definition.Sections.Select(row => row.Select(frame => new SectionBlendFrameRecord(
            Write(frame.Position), Write(frame.Leave), Write(frame.Curvature), Write(frame.CurvatureChange))).ToImmutableArray())],
            new((int)definition.Start.Continuity, definition.Start.Crown), new((int)definition.End.Continuity, definition.End.Crown))
        {
            Motions = definition.Motions.IsDefault ? [] : [.. definition.Motions.Select(WriteMatrix)],
        };

        static ImmutableArray<double> WriteMatrix(Transform3d transform)
        {
            Span<double> matrix = stackalloc double[16];
            transform.WithAffineExtension().CopyRowVectorMatrixTo(matrix);
            return [.. matrix];
        }
    }

    /// <summary>Reads a portable blend definition for rebuilding or certification against a spline form.</summary>
    /// <param name="record">The portable frame, condition, and motion values.</param>
    /// <returns>The managed definition.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record is structurally invalid.</exception>
    public static SectionBlendDefinition ToSectionBlendDefinition(SectionBlendDefinitionRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        record.ValidateStructure();
        return new([.. record.Sections.Select(row => row.Select(frame => new SectionBlendFrame(Read(frame.Position),
            ReadVector(frame.Leave), ReadVector(frame.Curvature), ReadVector(frame.CurvatureChange))).ToImmutableArray())],
            new((SectionBlendContinuity)record.Start.Order, record.Start.Crown), new((SectionBlendContinuity)record.End.Order, record.End.Crown),
            [.. record.Motions.Select(matrix => Transform3d.FromRowVectorMatrix(matrix.AsSpan()))]);
    }
}
