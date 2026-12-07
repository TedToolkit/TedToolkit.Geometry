using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies a directed planar curve to offset.</summary>
/// <param name="Curve">The source curve address.</param>
/// <param name="Forward">Whether to follow the curve's stored direction.</param>
public readonly record struct SketchOffsetSource2d(SketchCurveRef2d Curve, bool Forward = true);

/// <summary>Maps one reserved convex offset role to the current geometry.</summary>
/// <param name="Id">The role identity, retained while its curve is absent.</param>
/// <param name="Source">The source curve address.</param>
/// <param name="Output">The active output curve address, or null for an extinguished arc.</param>
/// <param name="Start">The reserved point at the beginning of this role in boundary traversal.</param>
/// <param name="End">The reserved point at the end of this role in boundary traversal.</param>
public readonly record struct SketchConvexOffsetRole2d(Guid Id, SketchCurveRef2d Source, SketchCurveRef2d? Output, int Start, int End);

/// <summary>Owns the persistent curve roles of an exact convex planar offset.</summary>
public sealed class SketchConvexOffset2d
{
    private readonly ImmutableArray<SketchOffsetSource2d> _sources;
    private readonly ImmutableArray<Guid> _ids;

    private SketchConvexOffset2d(ImmutableArray<SketchOffsetSource2d> sources, ImmutableArray<Guid> ids)
    {
        _sources = sources;
        _ids = ids;
    }

    /// <summary>Reserves one output role for each source in boundary traversal order.</summary>
    /// <param name="sources">The directed segments and arcs of a closed tangent-continuous convex boundary.</param>
    /// <param name="reservedIds">Previously saved role identities in source order, or an empty span to allocate new identities.</param>
    /// <exception cref="ArgumentOutOfRangeException">The number of sources or a source address is invalid.</exception>
    /// <exception cref="ArgumentException">A source curve is repeated, or the supplied identities are missing, empty, or repeated.</exception>
    public static SketchConvexOffset2d Create(ReadOnlySpan<SketchOffsetSource2d> sources, ReadOnlySpan<Guid> reservedIds = default)
    {
        if (sources.Length is < 3 or > 512)
            throw new ArgumentOutOfRangeException(nameof(sources), "A convex boundary needs between 3 and 512 spans.");
        var seen = new HashSet<SketchCurveRef2d>();
        foreach (var source in sources)
        {
            if (source.Curve.Index < 0 || source.Curve.Kind is not (SketchCurveKind2d.Segment or SketchCurveKind2d.Arc))
                throw new ArgumentOutOfRangeException(nameof(sources), "A source must address a segment or arc.");
            if (!seen.Add(source.Curve))
                throw new ArgumentException("Each boundary curve must occur once.", nameof(sources));
        }
        if (!reservedIds.IsEmpty && reservedIds.Length != sources.Length)
            throw new ArgumentException("Supply one saved identity per convex source.", nameof(reservedIds));
        var ids = ImmutableArray.CreateBuilder<Guid>(sources.Length);
        var seenIds = new HashSet<Guid>();
        for (var index = 0; index < sources.Length; index++)
        {
            var id = reservedIds.IsEmpty ? Guid.NewGuid() : reservedIds[index];
            if (id == Guid.Empty || !seenIds.Add(id))
                throw new ArgumentException("Saved offset role identities must be nonempty and unique.", nameof(reservedIds));
            ids.Add(id);
        }
        return new(ImmutableArray.Create(sources), ids.MoveToImmutable());
    }

    /// <summary>Rebuilds a convex boundary from current source positions while preserving the reserved identities.</summary>
    /// <param name="source">The current base geometry, before adding this association's output points and curves.</param>
    /// <param name="distance">The nonzero signed distance to the left of the source traversal.</param>
    /// <param name="geometry">The new snapshot when the original boundary and its offset satisfy the convexity checks.</param>
    /// <param name="cancellationToken">The token to observe while certifying the boundary.</param>
    /// <returns>Whether the output bounds a nonempty certified convex region. Earlier snapshots remain available on failure.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance or a source address is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryBuild(SketchSolveRequest2d source, double distance, [NotNullWhen(true)] out SketchConvexOffsetGeometry2d? geometry,
        CancellationToken cancellationToken = default)
    {
        geometry = null;
        if (!SketchConstraintSolver.TryBuildConvexOffset(source, _sources.AsSpan(), distance, cancellationToken, out var spans))
            return false;

        var baseSizes = (source.Points.Length, source.Segments.Length, source.Circles.Length, source.Arcs.Length);
        var points = ImmutableArray.CreateBuilder<SketchPoint2d>(checked(source.Points.Length + spans.Length));
        var segments = ImmutableArray.CreateBuilder<SketchSegment2d>();
        var arcs = ImmutableArray.CreateBuilder<SketchArc2d>();
        points.AddRange(source.Points);
        segments.AddRange(source.Segments);
        arcs.AddRange(source.Arcs);
        var roles = ImmutableArray.CreateBuilder<SketchConvexOffsetRole2d>(spans.Length);
        for (var index = 0; index < spans.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var span = spans[index];
            var start = source.Points.Length + index;
            var end = source.Points.Length + (index + 1) % spans.Length;
            points.Add(new(span.Start, IsFixed: true));
            SketchCurveRef2d? output = null;
            if (span.Center < 0)
            {
                output = new(SketchCurveKind2d.Segment, segments.Count);
                segments.Add(new(start, end));
            }
            else if (!span.Retired)
            {
                output = new(SketchCurveKind2d.Arc, arcs.Count);
                arcs.Add(_sources[index].Forward ? new(span.Center, start, end) : new(span.Center, end, start));
            }
            roles.Add(new(_ids[index], _sources[index].Curve, output, start, end));
        }

        geometry = new(this, baseSizes, points.MoveToImmutable(), segments.ToImmutable(), ImmutableArray.Create(source.Circles),
            arcs.ToImmutable(), roles.MoveToImmutable());
        return true;
    }

    /// <summary>Builds the updated boundary, rebinds its constraints, and solves the attachments as one update.</summary>
    /// <param name="source">The changed source pose over the same base address layout.</param>
    /// <param name="distance">The new signed offset distance.</param>
    /// <param name="previous">The accepted snapshot whose addresses the authored constraints use.</param>
    /// <param name="authored">The driving constraints to retain from that snapshot.</param>
    /// <param name="updated">The new snapshot on success.</param>
    /// <param name="solution">The solved attachments on success.</param>
    /// <param name="dependentSources">Curve addresses from the previous snapshot used by other associations. An extinct dependency refuses the update.</param>
    /// <param name="cancellationToken">The token to observe throughout the update.</param>
    /// <returns>Whether the complete update was accepted. Both outputs are null on refusal.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="previous"/> is null.</exception>
    /// <exception cref="ArgumentException">The snapshots do not share an association and base layout.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A distance, operand, or constraint order is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryRefresh(SketchSolveRequest2d source, double distance, SketchConvexOffsetGeometry2d previous,
        SketchSolveRequest2d authored, [NotNullWhen(true)] out SketchConvexOffsetGeometry2d? updated,
        [NotNullWhen(true)] out SketchSolveResult2d? solution, ReadOnlySpan<SketchCurveRef2d> dependentSources = default,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        updated = null;
        solution = null;
        if (!TryBuild(source, distance, out var candidate, cancellationToken) ||
            !candidate.TryRebindFrom(previous, authored, out var rebound, cancellationToken) ||
            !candidate.PreservesSources(previous, dependentSources, cancellationToken))
            return false;

        var solved = candidate.SolveAttachments(rebound, cancellationToken);
        if (!solved.Succeeded)
            return false;
        updated = candidate;
        solution = solved;
        return true;
    }

    internal bool Matches(SketchConvexOffset2d previous) => ReferenceEquals(this, previous) ||
        (_ids.AsSpan().SequenceEqual(previous._ids.AsSpan()) && _sources.AsSpan().SequenceEqual(previous._sources.AsSpan()));
}

internal readonly record struct ConvexOffsetNode(Point2d Start, int Center, bool Retired);
