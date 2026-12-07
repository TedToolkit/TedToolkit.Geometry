using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Holds a certified convex offset with one persistent role per source span.</summary>
public sealed class SketchConvexOffsetGeometry2d
{
    private readonly SketchConvexOffset2d _association;
    private readonly (int Points, int Segments, int Circles, int Arcs) _base;

    internal SketchConvexOffsetGeometry2d(SketchConvexOffset2d association,
        (int Points, int Segments, int Circles, int Arcs) baseCounts,
        ImmutableArray<SketchPoint2d> points, ImmutableArray<SketchSegment2d> segments, ImmutableArray<SketchCircle2d> circles,
        ImmutableArray<SketchArc2d> arcs, ImmutableArray<SketchConvexOffsetRole2d> roles)
    {
        _association = association;
        _base = baseCounts;
        Points = points;
        Segments = segments;
        Circles = circles;
        Arcs = arcs;
        Roles = roles;
    }

    /// <summary>Gets the base points followed by the reserved offset nodes.</summary>
    public ImmutableArray<SketchPoint2d> Points { get; }

    /// <summary>Gets the base and offset segments.</summary>
    public ImmutableArray<SketchSegment2d> Segments { get; }

    /// <summary>Gets the base circles.</summary>
    public ImmutableArray<SketchCircle2d> Circles { get; }

    /// <summary>Gets the base arcs followed by the active offset arcs.</summary>
    public ImmutableArray<SketchArc2d> Arcs { get; }

    /// <summary>Gets the active and reserved roles in directed boundary order.</summary>
    public ImmutableArray<SketchConvexOffsetRole2d> Roles { get; }

    /// <summary>Checks and rebinds authored constraints for an updated snapshot of the same association.</summary>
    /// <param name="previous">The snapshot whose curve addresses the authored constraints use.</param>
    /// <param name="authored">The constraints to retain, including their original order if supplied.</param>
    /// <param name="rebound">A request over the new geometry on success. Empty if a constraint references an extinguished arc.</param>
    /// <param name="cancellationToken">The token to observe during the check.</param>
    /// <returns>Whether all constraints retain their operands. Both snapshots remain available on refusal.</returns>
    /// <remarks>Keep the base address layout unchanged. Point constraints on a reserved node can survive arc extinction.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="previous"/> is null.</exception>
    /// <exception cref="ArgumentException">The snapshots belong to different associations or use different base counts.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An authored operand or constraint order is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryRebindFrom(SketchConvexOffsetGeometry2d previous, SketchSolveRequest2d authored,
        out SketchSolveRequest2d rebound, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(previous);
        if (!_association.Matches(previous._association) || _base != previous._base)
            throw new ArgumentException("The snapshots must expand the same association over the same base address layout.", nameof(previous));

        var points = SketchConstraintAddressMap2d.InitializeMap(previous.Points.Length, previous.Points.Length);
        var segments = SketchConstraintAddressMap2d.InitializeMap(previous.Segments.Length, _base.Segments);
        var circles = SketchConstraintAddressMap2d.InitializeMap(previous.Circles.Length, _base.Circles);
        var arcs = SketchConstraintAddressMap2d.InitializeMap(previous.Arcs.Length, _base.Arcs);
        for (var index = 0; index < Roles.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (previous.Roles[index].Output is not { } old || Roles[index].Output is not { } current)
                continue;
            (old.Kind == SketchCurveKind2d.Segment ? segments : arcs)[old.Index] = current.Index;
        }

        var candidate = SketchConstraintAddressMap2d.Remap(authored, At(Points.AsSpan(), Arcs.AsSpan(), default),
            points, segments, circles, arcs, cancellationToken, out var lostOperand);
        rebound = lostOperand ? default : candidate;
        return !lostOperand;
    }

    /// <summary>Solves ordinary constraints against this snapshot's accepted sources and derived outputs.</summary>
    /// <param name="authored">The driving constraints in the snapshot's geometry address order.</param>
    /// <param name="cancellationToken">The token to observe during solving.</param>
    /// <returns>The solved geometry or the unchanged snapshot geometry with failure diagnostics.</returns>
    /// <remarks>Solve source edits before building the snapshot. Use <see cref="TryRebindFrom"/> after changing active roles.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An authored constraint, entity, or order is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public SketchSolveResult2d SolveAttachments(SketchSolveRequest2d authored = default, CancellationToken cancellationToken = default) =>
        SketchConstraintSolver.SolveConvexOffsetAttachments(At(Points.AsSpan(), Arcs.AsSpan(), authored), Roles.AsSpan(), cancellationToken);

    /// <summary>Releases the active offset geometry as an ordinary sketch request with independent arc centers.</summary>
    /// <param name="authored">The constraints to carry forward at their current addresses.</param>
    /// <returns>A request retaining active curve indices and positions.</returns>
    public SketchSolveRequest2d Detach(SketchSolveRequest2d authored = default)
    {
        var points = Points.ToBuilder();
        for (var index = _base.Points; index < points.Count; index++)
            points[index] = points[index] with { IsFixed = false };

        var arcs = Arcs.ToBuilder();
        var detached = new Dictionary<int, int>();
        for (var index = _base.Arcs; index < arcs.Count; index++)
        {
            var arc = arcs[index];
            if (!detached.TryGetValue(arc.Center, out var center))
            {
                center = points.Count;
                detached.Add(arc.Center, center);
                points.Add(new(Points[arc.Center].Position));
            }
            arcs[index] = arc with { Center = center };
        }
        return At(points.ToImmutable().AsSpan(), arcs.ToImmutable().AsSpan(), authored);
    }

    internal bool PreservesSources(SketchConvexOffsetGeometry2d previous, ReadOnlySpan<SketchCurveRef2d> dependents,
        CancellationToken cancellationToken)
    {
        if (dependents.IsEmpty)
            return true;
        var extinct = new HashSet<SketchCurveRef2d>();
        for (var index = 0; index < Roles.Length; index++)
            if (previous.Roles[index].Output is { } old && Roles[index].Output is null)
                extinct.Add(old);

        foreach (var curve in dependents)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var count = curve.Kind switch
            {
                SketchCurveKind2d.Segment => previous.Segments.Length,
                SketchCurveKind2d.Circle => previous.Circles.Length,
                SketchCurveKind2d.Arc => previous.Arcs.Length,
                _ => 0,
            };
            if ((uint)curve.Index >= (uint)count)
                throw new ArgumentOutOfRangeException("dependentSources", "A dependent source address is outside the previous geometry.");
            if (extinct.Contains(curve))
                return false;
        }
        return true;
    }

    private SketchSolveRequest2d At(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<SketchArc2d> arcs, SketchSolveRequest2d authored) => new(points)
    {
        Segments = Segments.AsSpan(), Circles = Circles.AsSpan(), Arcs = arcs, Conics = authored.Conics,
        Ellipses = authored.Ellipses, EllipseRadii = authored.EllipseRadii,
        ControlSplines = authored.ControlSplines,
        FitSplines = authored.FitSplines,
        PointConstraints = authored.PointConstraints, SegmentConstraints = authored.SegmentConstraints, SegmentRelations = authored.SegmentRelations,
        CircleConstraints = authored.CircleConstraints, ArcConstraints = authored.ArcConstraints, PointCurveConstraints = authored.PointCurveConstraints,
        CurvePairConstraints = authored.CurvePairConstraints, PatternPoints = authored.PatternPoints, ConstraintOrder = authored.ConstraintOrder,
    };
}
