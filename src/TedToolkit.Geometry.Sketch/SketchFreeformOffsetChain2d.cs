using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Defines the ordered and directed curves of an associative planar offset chain.</summary>
public sealed class SketchFreeformOffsetChain2d
{
    /// <summary>Creates an offset chain using the supplied curve traversal order.</summary>
    /// <param name="sources">The ordered planar source addresses and directions.</param>
    /// <exception cref="ArgumentOutOfRangeException">The chain is empty, exceeds 256 sources, or includes an unsupported curve type.</exception>
    public SketchFreeformOffsetChain2d(ReadOnlySpan<SketchOffsetSource2d> sources)
    {
        if (sources.Length is < 1 or > 256)
            throw new ArgumentOutOfRangeException(nameof(sources), "The offset chain needs between one and 256 sources.");
        foreach (var source in sources)
            if (!Enum.IsDefined(source.Curve.Kind))
                throw new ArgumentOutOfRangeException(nameof(sources), "A curve type is outside the supported range.");
        Sources = ImmutableArray.Create(sources);
    }

    /// <summary>Gets the sources in chain traversal order.</summary>
    public ImmutableArray<SketchOffsetSource2d> Sources { get; }

    /// <summary>Builds the certified offset of an accepted planar source pose.</summary>
    /// <param name="source">The accepted source pose and base geometry.</param>
    /// <param name="distance">The signed distance toward the left of the directed source.</param>
    /// <param name="geometry">The certified offset snapshot on success, otherwise null.</param>
    /// <param name="cancellationToken">The token to observe during planning and certification.</param>
    /// <returns>Whether the chain could be joined, trimmed where needed, and certified within 0.002 sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance or a source address is outside the supported range.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryBuild(SketchSolveRequest2d source, double distance,
        [NotNullWhen(true)] out SketchFreeformOffsetChainGeometry2d? geometry, CancellationToken cancellationToken = default)
    {
        geometry = Build(source, distance, null, out _, cancellationToken);
        return geometry is not null;
    }

    /// <summary>Rebuilds the offset, retains output identities and solves the authored attachments as one transaction.</summary>
    /// <param name="source">The changed source pose over the same base address layout.</param>
    /// <param name="distance">The new signed distance toward the left of the directed source.</param>
    /// <param name="previous">The accepted snapshot whose addresses the authored constraints use.</param>
    /// <param name="authored">The driving constraints to carry over, with their optional order.</param>
    /// <param name="geometry">The updated offset on success.</param>
    /// <param name="solution">The solved geometry on success.</param>
    /// <param name="cancellationToken">The token to observe during rebuilding and solving.</param>
    /// <returns>Whether the topology and attachments survived. Both outputs are null on refusal.</returns>
    /// <exception cref="ArgumentNullException">The previous snapshot is null.</exception>
    /// <exception cref="ArgumentException">The previous snapshot belongs to a different association or base layout.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A distance, source address or authored constraint is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryRefresh(SketchSolveRequest2d source, double distance, SketchFreeformOffsetChainGeometry2d previous,
        SketchSolveRequest2d authored, [NotNullWhen(true)] out SketchFreeformOffsetChainGeometry2d? geometry,
        [NotNullWhen(true)] out SketchSolveResult2d? solution, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(previous);
        cancellationToken.ThrowIfCancellationRequested();
        if (!previous.Matches(this, source))
            throw new ArgumentException("The snapshot belongs to a different association or base layout.", nameof(previous));
        geometry = null;
        solution = null;
        var candidate = Build(source, distance, previous, out var points, cancellationToken);
        if (candidate is null)
            return false;
        var rebound = candidate.RebindAttachments(previous, authored, points, out var removed, cancellationToken);
        if (removed)
            return false;
        var solved = candidate.SolveAttachments(rebound, cancellationToken);
        if (!solved.Succeeded)
            return false;
        geometry = candidate;
        solution = solved;
        return true;
    }

    private SketchFreeformOffsetChainGeometry2d? Build(SketchSolveRequest2d source, double distance,
        SketchFreeformOffsetChainGeometry2d? previous, out int[] pointMap, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(Math.Abs(distance) > 1e-9 && Math.Abs(distance) < 1e9))
            throw new ArgumentOutOfRangeException(nameof(distance), "The signed chain offset distance is outside the sketch range.");
        pointMap = [];
        var plan = SketchOffsetChainPlan.Build(source, Sources.AsSpan(), distance, cancellationToken);
        return plan is null ? null : SketchFreeformOffsetChainGeometry2d.Build(this, source, plan, distance, previous,
            out pointMap, cancellationToken);
    }
}
