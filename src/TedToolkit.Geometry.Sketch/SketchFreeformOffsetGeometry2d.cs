using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Holds the accepted cubic spline and persistent fit-site addresses of a free-form offset.</summary>
public sealed class SketchFreeformOffsetGeometry2d
{
    private readonly SketchFreeformOffset2d _association;
    private readonly ImmutableArray<SketchCurveRef2d> _sources;
    private readonly ImmutableArray<SketchSegment2d> _segments;
    private readonly ImmutableArray<SketchCircle2d> _circles;
    private readonly ImmutableArray<SketchArc2d> _arcs;
    private readonly ImmutableArray<SketchConic2d> _conics;
    private readonly ImmutableArray<SketchEllipse2d> _ellipses;
    private readonly ImmutableArray<SketchControlSpline2d> _controlSplines;
    private readonly ImmutableArray<SketchFitSpline2d> _fitSplines;

    internal SketchFreeformOffsetGeometry2d(SketchFreeformOffset2d association, SketchSolveRequest2d source,
        ImmutableArray<SketchPoint2d> points, ImmutableArray<int> nodes, SketchCertifiedOffset.Plan plan, double distance,
        SketchFreeformOffsetGeometry2d? upstream)
    {
        _association = association;
        BasePointCount = source.Points.Length;
        Upstream = upstream;
        _sources = upstream is null ? [association.Source.Curve] : upstream._sources.Add(association.Source.Curve);
        Points = points;
        Nodes = nodes;
        Distance = distance;
        SourcePieceCount = plan.Pieces;
        DivisionsPerPiece = plan.Divisions;
        IsClosed = plan.Closed;
        Output = new(SketchCurveKind2d.FitSpline, source.FitSplines.Length);
        _segments = ImmutableArray.Create(source.Segments);
        _circles = ImmutableArray.Create(source.Circles);
        _arcs = ImmutableArray.Create(source.Arcs);
        _conics = ImmutableArray.Create(source.Conics);
        _ellipses = ImmutableArray.Create(source.Ellipses);
        _controlSplines = ImmutableArray.Create(source.ControlSplines);
        _fitSplines = ImmutableArray.Create(source.FitSplines).Add(new(nodes, IsClosed, IsFixed: true));
    }

    /// <summary>Gets the base points and derived fit points at their current addresses.</summary>
    public ImmutableArray<SketchPoint2d> Points { get; }

    /// <summary>Gets the derived fit-point addresses in directed curve order.</summary>
    public ImmutableArray<int> Nodes { get; }

    /// <summary>Gets the fit spline address of the offset.</summary>
    public SketchCurveRef2d Output { get; }

    /// <summary>Gets the signed distance from the directed source.</summary>
    public double Distance { get; }

    /// <summary>Gets the number of source Bézier pieces used by certification.</summary>
    public int SourcePieceCount { get; }

    /// <summary>Gets the dyadic number of fit segments per source Bézier piece.</summary>
    public int DivisionsPerPiece { get; }

    /// <summary>Gets whether the fit is closed and periodic at its seam.</summary>
    public bool IsClosed { get; }

    internal int BasePointCount { get; }

    internal SketchFreeformOffsetGeometry2d? Upstream { get; }

    /// <summary>Creates a solve request with this snapshot's geometry and the supplied driving constraints.</summary>
    /// <param name="authored">The constraints and their optional order, using the snapshot's geometry addresses.</param>
    /// <returns>The complete request containing the derived spline and its fixed sites.</returns>
    public SketchSolveRequest2d CreateRequest(SketchSolveRequest2d authored = default) => new(Points.AsSpan())
    {
        Segments = _segments.AsSpan(), Circles = _circles.AsSpan(), Arcs = _arcs.AsSpan(), Conics = _conics.AsSpan(),
        Ellipses = _ellipses.AsSpan(), ControlSplines = _controlSplines.AsSpan(), FitSplines = _fitSplines.AsSpan(),
        EllipseRadii = authored.EllipseRadii, PointConstraints = authored.PointConstraints,
        SegmentConstraints = authored.SegmentConstraints, SegmentRelations = authored.SegmentRelations,
        CircleConstraints = authored.CircleConstraints, ArcConstraints = authored.ArcConstraints,
        PointCurveConstraints = authored.PointCurveConstraints, CurvePairConstraints = authored.CurvePairConstraints,
        PatternPoints = authored.PatternPoints, ConstraintOrder = authored.ConstraintOrder,
    };

    /// <summary>Solves driving constraints over the certified output and its accepted source pose.</summary>
    /// <param name="authored">The driving constraints in the snapshot's address order.</param>
    /// <param name="cancellationToken">The token to observe during solving.</param>
    /// <returns>The accepted solve, or the snapshot pose with failure diagnostics if an attachment cannot be satisfied.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An authored operand or constraint order is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public SketchSolveResult2d SolveAttachments(SketchSolveRequest2d authored = default, CancellationToken cancellationToken = default) =>
        SketchConstraintSolver.SolveFreeformOffsetAttachments(CreateRequest(authored), _sources.AsSpan(), cancellationToken);

    internal bool Matches(SketchFreeformOffset2d association, SketchSolveRequest2d source, bool mayGrow = false) =>
        ReferenceEquals(association, _association) && (mayGrow ? source.Points.Length >= BasePointCount : source.Points.Length == BasePointCount) &&
        source.Segments.Length == _segments.Length && source.Circles.Length == _circles.Length &&
        source.Arcs.Length == _arcs.Length && source.Conics.Length == _conics.Length &&
        source.Ellipses.Length == _ellipses.Length && source.ControlSplines.Length == _controlSplines.Length &&
        source.FitSplines.Length == Output.Index;

    internal bool CanUpdate(SketchFreeformOffsetGeometry2d previous)
    {
        SketchFreeformOffsetGeometry2d? current = this;
        SketchFreeformOffsetGeometry2d? old = previous;
        while (current is not null && old is not null)
        {
            var intervals = current.Nodes.Length - 1;
            var oldIntervals = old.Nodes.Length - 1;
            if (!ReferenceEquals(current._association, old._association) || current.Output != old.Output ||
                current.IsClosed != old.IsClosed || intervals % oldIntervals != 0 || !int.IsPow2(intervals / oldIntervals))
                return false;
            if (current.Upstream is null || old.Upstream is null)
                return current.Upstream is null && old.Upstream is null && current.BasePointCount == old.BasePointCount &&
                    current._segments.Length == old._segments.Length && current._circles.Length == old._circles.Length &&
                    current._arcs.Length == old._arcs.Length && current._conics.Length == old._conics.Length &&
                    current._ellipses.Length == old._ellipses.Length && current._controlSplines.Length == old._controlSplines.Length &&
                    current.SourcePieceCount == old.SourcePieceCount;
            current = current.Upstream;
            old = old.Upstream;
        }
        return false;
    }

    internal SketchSolveRequest2d RebindFrom(SketchFreeformOffsetGeometry2d previous, SketchSolveRequest2d authored,
        CancellationToken cancellationToken, out bool removed)
    {
        var points = SketchConstraintAddressMap2d.InitializeMap(previous.Points.Length, 0);
        var original = previous;
        var current = this;
        while (true)
        {
            var factor = (current.Nodes.Length - 1) / (original.Nodes.Length - 1);
            for (var role = 0; role < original.Nodes.Length; role++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                points[original.Nodes[role]] = current.Nodes[role * factor];
            }
            if (original.Upstream is not { } oldUpstream || current.Upstream is not { } nextUpstream)
                break;
            original = oldUpstream;
            current = nextUpstream;
        }
        for (var index = 0; index < original.BasePointCount; index++)
            points[index] = index;

        return SketchConstraintAddressMap2d.Remap(previous.CreateRequest(authored), CreateRequest(), points, Identity(_segments.Length),
            Identity(_circles.Length), Identity(_arcs.Length), cancellationToken, out removed,
            new(Identity(_conics.Length), Identity(_ellipses.Length), Identity(_controlSplines.Length), Identity(_fitSplines.Length)));

        static int[] Identity(int count) => SketchConstraintAddressMap2d.InitializeMap(count, count);
    }
}
