using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A loft section's portable spline pieces and their authored continuation flags.</summary>
public sealed record LoftRunSectionRecord(ImmutableArray<SplineCurveRecord> Pieces, ImmutableArray<bool> ContinuesPrevious = default);

/// <summary>A portable assembled spline and the indices of its authored pieces.</summary>
public sealed record LoftSectionRunRecord(SplineCurveRecord Curve, ImmutableArray<int> SourcePieces, int? UnchangedPiece);

public static partial class BrepOperations
{
    /// <summary>Prepares portable loft section runs and retains their original piece mapping.</summary>
    /// <param name="sections">The matched section pieces in section order.</param>
    /// <param name="closed">Whether the sections are closed and may contain separate loops.</param>
    /// <param name="matchTangentJoints">Whether to match endpoint speed ratios and weight rates at tangent joints across sections.</param>
    /// <param name="cancellationToken">Cancels conversion and curve preparation.</param>
    /// <returns>The portable runs in section order.</returns>
    /// <seealso cref="LoftSectionMatching.PrepareRuns"/>
    public static ImmutableArray<ImmutableArray<LoftSectionRunRecord>> PrepareLoftRuns(ReadOnlySpan<LoftRunSectionRecord> sections,
        bool closed, bool matchTangentJoints = false, CancellationToken cancellationToken = default)
    {
        var input = new LoftRunSection[sections.Length];
        for (var i = 0; i < input.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i];
            ArgumentNullException.ThrowIfNull(section);
            if (section.Pieces.IsDefaultOrEmpty)
                throw new ArgumentException("Every loft section requires at least one spline piece.", nameof(sections));
            input[i] = new([.. section.Pieces.Select(piece => (BSplineCurve)CurveConverter.ToKernel(piece))], section.ContinuesPrevious);
        }
        var runs = LoftSectionMatching.PrepareRuns(input, closed, matchTangentJoints, cancellationToken);
        return [.. runs.Select(section => section.Select(run => new LoftSectionRunRecord(
            (SplineCurveRecord)CurveConverter.ToRecord(run.Curve), run.SourcePieces, run.UnchangedPiece)).ToImmutableArray())];
    }
}
