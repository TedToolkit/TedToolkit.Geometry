using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Tracks a directed, tolerance-certified planar offset of one conic, ellipse or spline.</summary>
public sealed class SketchFreeformOffset2d
{
    /// <summary>Creates an association for a free-form source curve.</summary>
    /// <param name="source">The source curve and its traversal direction.</param>
    /// <exception cref="ArgumentOutOfRangeException">The curve is not a supported free-form type.</exception>
    public SketchFreeformOffset2d(SketchOffsetSource2d source)
    {
        if (source.Curve.Kind is not (SketchCurveKind2d.Conic or SketchCurveKind2d.Ellipse or
            SketchCurveKind2d.ControlSpline or SketchCurveKind2d.FitSpline))
            throw new ArgumentOutOfRangeException(nameof(source), "A free-form offset requires a conic, ellipse or spline.");
        Source = source;
    }

    /// <summary>Gets the source address and traversal direction.</summary>
    public SketchOffsetSource2d Source { get; }

    /// <summary>Gets the maximum certified deviation from the exact normal offset, in sketch units.</summary>
    public const double Tolerance = SketchCertifiedOffset.Tolerance;

    /// <summary>Builds a fixed cubic fit spline from the accepted source geometry.</summary>
    /// <param name="source">The accepted source pose and base entities.</param>
    /// <param name="distance">The signed distance toward the left normal of the source traversal.</param>
    /// <param name="geometry">The certified snapshot on success, otherwise null.</param>
    /// <param name="cancellationToken">The token to observe during fitting and certification.</param>
    /// <returns>Whether a regular and simple offset was certified within <see cref="Tolerance"/>.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance or source address is outside the supported range.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryBuild(SketchSolveRequest2d source, double distance, [NotNullWhen(true)] out SketchFreeformOffsetGeometry2d? geometry,
        CancellationToken cancellationToken = default)
    {
        geometry = Build(source, distance, null, null, cancellationToken);
        return geometry is not null;
    }

    /// <summary>Builds a certified offset of an existing association's output spline.</summary>
    /// <param name="upstream">The accepted snapshot that supplies the source spline.</param>
    /// <param name="distance">The signed distance toward the left normal of the source traversal.</param>
    /// <param name="geometry">The certified snapshot on success, otherwise null.</param>
    /// <param name="cancellationToken">The token to observe during fitting and certification.</param>
    /// <returns>Whether the downstream offset was certified.</returns>
    /// <exception cref="ArgumentNullException">The upstream snapshot is null.</exception>
    /// <exception cref="ArgumentException">The upstream snapshot does not supply this association's source curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance is outside the supported range.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryBuildFromUpstream(SketchFreeformOffsetGeometry2d upstream, double distance,
        [NotNullWhen(true)] out SketchFreeformOffsetGeometry2d? geometry, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(upstream);
        if (upstream.Output != Source.Curve)
            throw new ArgumentException("The upstream output must be this association's source curve.", nameof(upstream));
        geometry = Build(upstream.CreateRequest(), distance, null, upstream, cancellationToken);
        return geometry is not null;
    }

    /// <summary>Rebuilds the offset and solves its authored attachments as one transaction.</summary>
    /// <param name="source">The changed source pose over the same base address layout.</param>
    /// <param name="distance">The new signed distance toward the left normal of the source traversal.</param>
    /// <param name="previous">The accepted snapshot whose addresses the authored constraints use.</param>
    /// <param name="authored">The driving constraints to carry over at their existing addresses.</param>
    /// <param name="updated">The new snapshot on success.</param>
    /// <param name="solution">The solved attachments on success.</param>
    /// <param name="cancellationToken">The token to observe during fitting and solving.</param>
    /// <returns>Whether the update was certified and all constraints were satisfied. Both outputs are null on refusal.</returns>
    /// <exception cref="ArgumentNullException">The previous snapshot is null.</exception>
    /// <exception cref="ArgumentException">The snapshot belongs to a different association or base layout.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, source address or authored constraint is outside the supported range.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryRefresh(SketchSolveRequest2d source, double distance, SketchFreeformOffsetGeometry2d previous,
        SketchSolveRequest2d authored, [NotNullWhen(true)] out SketchFreeformOffsetGeometry2d? updated,
        [NotNullWhen(true)] out SketchSolveResult2d? solution, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(previous);
        if (previous.Upstream is not null || !previous.Matches(this, source))
            throw new ArgumentException("The snapshot must belong to this association and the same base address layout.", nameof(previous));
        updated = null;
        solution = null;
        var candidate = Build(source, distance, previous, null, cancellationToken);
        if (candidate is null)
            return false;
        var result = candidate.SolveAttachments(authored, cancellationToken);
        if (!result.Succeeded)
            return false;
        updated = candidate;
        solution = result;
        return true;
    }

    /// <summary>Rebuilds a downstream offset and rebinds its driving constraints after an upstream refresh.</summary>
    /// <param name="upstream">The replacement snapshot of the same upstream association.</param>
    /// <param name="distance">The new signed distance toward the left normal of the source traversal.</param>
    /// <param name="previous">The accepted downstream snapshot whose addresses the authored constraints use.</param>
    /// <param name="authored">The driving constraints to rebind, including their optional order.</param>
    /// <param name="updated">The new downstream snapshot on success.</param>
    /// <param name="solution">The solved attachments on success.</param>
    /// <param name="rebound">The complete request at the new addresses on success.</param>
    /// <param name="cancellationToken">The token to observe during fitting and solving.</param>
    /// <returns>Whether the downstream fit and its attachments succeeded. Outputs are empty on refusal.</returns>
    /// <exception cref="ArgumentNullException">A required snapshot is null.</exception>
    /// <exception cref="ArgumentException">The snapshots do not share the required association lineage.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or an authored constraint is outside the supported range.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryRefreshFromUpstream(SketchFreeformOffsetGeometry2d upstream, double distance,
        SketchFreeformOffsetGeometry2d previous, SketchSolveRequest2d authored,
        [NotNullWhen(true)] out SketchFreeformOffsetGeometry2d? updated, [NotNullWhen(true)] out SketchSolveResult2d? solution,
        out SketchSolveRequest2d rebound, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(upstream);
        ArgumentNullException.ThrowIfNull(previous);
        cancellationToken.ThrowIfCancellationRequested();
        var source = upstream.CreateRequest();
        if (!previous.Matches(this, source, mayGrow: true) || previous.Upstream is not { } oldUpstream ||
            upstream.Output != Source.Curve || !upstream.CanUpdate(oldUpstream))
            throw new ArgumentException("The snapshots must belong to the same offset refinement lineage.", nameof(previous));

        updated = null;
        solution = null;
        rebound = default;
        var candidate = Build(source, distance, previous, upstream, cancellationToken);
        if (candidate is null)
            return false;
        var request = candidate.RebindFrom(previous, authored, cancellationToken, out var removed);
        if (removed)
            return false;
        var result = candidate.SolveAttachments(request, cancellationToken);
        if (!result.Succeeded)
            return false;

        updated = candidate;
        solution = result;
        rebound = request;
        return true;
    }

    private SketchFreeformOffsetGeometry2d? Build(SketchSolveRequest2d source, double distance,
        SketchFreeformOffsetGeometry2d? previous, SketchFreeformOffsetGeometry2d? upstream, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(Math.Abs(distance) > 1e-9 && Math.Abs(distance) < 1e9))
            throw new ArgumentOutOfRangeException(nameof(distance), "The signed free-form offset distance is outside the sketch range.");
        var curve = SketchConstraintSolver.BuildFreeformOffsetSource(source, Source, cancellationToken);
        if (curve is null)
            return null;
        var plan = SketchCertifiedOffset.Fit(curve, distance, previous?.DivisionsPerPiece ?? 1, previous?.SourcePieceCount,
            previous?.IsClosed, canRefineSource: upstream is not null, cancellationToken);
        if (plan is null)
            return null;

        var points = ImmutableArray.CreateBuilder<SketchPoint2d>(source.Points.Length + plan.Sites.Length);
        points.AddRange(source.Points);
        if (previous is not null)
            points.AddRange(previous.Points.AsSpan().Slice(previous.BasePointCount));
        var indices = ImmutableArray.CreateBuilder<int>(plan.Sites.Length);
        var factor = previous is null ? 1 : (plan.Sites.Length - 1) / (previous.Nodes.Length - 1);
        for (var index = 0; index < plan.Sites.Length; index++)
        {
            var point = new SketchPoint2d(plan.Sites[index], IsFixed: true);
            if (previous is not null && index % factor == 0)
            {
                var retained = previous.Nodes[index / factor] + source.Points.Length - previous.BasePointCount;
                points[retained] = point;
                indices.Add(retained);
            }
            else
            {
                indices.Add(points.Count);
                points.Add(point);
            }
        }
        return new(this, source, points.MoveToImmutable(), indices.MoveToImmutable(), plan, distance, upstream);
    }
}
