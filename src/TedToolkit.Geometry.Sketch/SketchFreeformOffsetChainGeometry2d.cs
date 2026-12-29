using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Maps one directed curve of a certified offset chain to its bound points.</summary>
/// <param name="Curve">The output segment, arc or fit spline address in the expanded request.</param>
/// <param name="Start">The first point along the chain traversal.</param>
/// <param name="End">The last point along the chain traversal.</param>
public readonly record struct SketchFreeformOffsetChainCurve2d(SketchCurveRef2d Curve, int Start, int End);

/// <summary>Holds the fixed offset curves and their persistent request addresses.</summary>
public sealed class SketchFreeformOffsetChainGeometry2d
{
    private readonly SketchFreeformOffsetChain2d _association;
    private readonly ImmutableArray<SketchCurveRef2d> _sources;
    private readonly ImmutableArray<SketchSegment2d> _segments;
    private readonly ImmutableArray<SketchCircle2d> _circles;
    private readonly ImmutableArray<SketchArc2d> _arcs;
    private readonly ImmutableArray<SketchConic2d> _conics;
    private readonly ImmutableArray<SketchEllipse2d> _ellipses;
    private readonly ImmutableArray<SketchControlSpline2d> _controls;
    private readonly ImmutableArray<SketchFitSpline2d> _fits;
    private readonly ImmutableArray<Binding> _bindings;
    private readonly (int Points, int Segments, int Arcs, int Fits) _base;

    private sealed record Binding(int[] Nodes, int Center, bool Periodic, bool Reversed, bool Segment);

    private SketchFreeformOffsetChainGeometry2d(SketchFreeformOffsetChain2d association, SketchSolveRequest2d source,
        ImmutableArray<SketchPoint2d> points, ImmutableArray<Binding> bindings, double distance, bool closed, bool trimmed)
    {
        _association = association;
        _sources = [.. association.Sources.Select(item => item.Curve).Distinct()];
        _base = (source.Points.Length, source.Segments.Length, source.Arcs.Length, source.FitSplines.Length);
        Points = points;
        Distance = distance;
        IsClosed = closed;
        IsTrimmed = trimmed;
        _bindings = bindings;
        var segments = ImmutableArray.CreateBuilder<SketchSegment2d>();
        segments.AddRange(source.Segments);
        _circles = ImmutableArray.Create(source.Circles);
        _conics = ImmutableArray.Create(source.Conics);
        _ellipses = ImmutableArray.Create(source.Ellipses);
        _controls = ImmutableArray.Create(source.ControlSplines);
        var arcs = ImmutableArray.CreateBuilder<SketchArc2d>();
        var fits = ImmutableArray.CreateBuilder<SketchFitSpline2d>();
        arcs.AddRange(source.Arcs);
        fits.AddRange(source.FitSplines);
        var outputs = ImmutableArray.CreateBuilder<SketchFreeformOffsetChainCurve2d>(bindings.Length);
        foreach (var binding in bindings)
        {
            var start = binding.Nodes[0];
            var end = binding.Nodes[^1];
            if (binding.Segment)
            {
                outputs.Add(new(new(SketchCurveKind2d.Segment, segments.Count), start, end));
                segments.Add(new(start, end));
            }
            else if (binding.Center >= 0)
            {
                outputs.Add(new(new(SketchCurveKind2d.Arc, arcs.Count), start, end));
                arcs.Add(binding.Reversed ? new(binding.Center, end, start, IsReversed: true, IsFixed: true) :
                    new(binding.Center, start, end, IsFixed: true));
            }
            else
            {
                outputs.Add(new(new(SketchCurveKind2d.FitSpline, fits.Count), start, end));
                fits.Add(new(ImmutableArray.Create(binding.Nodes), binding.Periodic, IsFixed: true));
            }
        }
        Outputs = outputs.MoveToImmutable();
        _segments = segments.ToImmutable();
        _arcs = arcs.ToImmutable();
        _fits = fits.ToImmutable();
    }

    /// <summary>Gets the base and derived points in request address order.</summary>
    public ImmutableArray<SketchPoint2d> Points { get; }

    /// <summary>Gets the derived segments, arcs and fit splines in directed output order.</summary>
    public ImmutableArray<SketchFreeformOffsetChainCurve2d> Outputs { get; }

    /// <summary>Gets the signed offset distance.</summary>
    public double Distance { get; }

    /// <summary>Gets whether the directed source chain closes.</summary>
    public bool IsClosed { get; }

    /// <summary>Gets whether the offset has joints created by trimming crossings.</summary>
    public bool IsTrimmed { get; }

    /// <summary>Creates a solve request over the fixed offset and the supplied attachments.</summary>
    /// <param name="authored">The constraints and optional order at this snapshot's addresses.</param>
    /// <returns>The complete request over this snapshot's geometry.</returns>
    public SketchSolveRequest2d CreateRequest(SketchSolveRequest2d authored = default) => new(Points.AsSpan())
    {
        Segments = _segments.AsSpan(), Circles = _circles.AsSpan(), Arcs = _arcs.AsSpan(), Conics = _conics.AsSpan(),
        Ellipses = _ellipses.AsSpan(), ControlSplines = _controls.AsSpan(), FitSplines = _fits.AsSpan(),
        EllipseRadii = authored.EllipseRadii, PointConstraints = authored.PointConstraints,
        SegmentConstraints = authored.SegmentConstraints, SegmentRelations = authored.SegmentRelations,
        CircleConstraints = authored.CircleConstraints, ArcConstraints = authored.ArcConstraints,
        PointCurveConstraints = authored.PointCurveConstraints, CurvePairConstraints = authored.CurvePairConstraints,
        PatternPoints = authored.PatternPoints, ConstraintOrder = authored.ConstraintOrder,
    };

    /// <summary>Solves the supplied constraints at the accepted source pose.</summary>
    /// <param name="authored">The driving constraints at this snapshot's addresses.</param>
    /// <param name="cancellationToken">The token to observe during solving.</param>
    /// <returns>The solved geometry or the accepted input geometry with failure diagnostics.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An authored operand or constraint order is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public SketchSolveResult2d SolveAttachments(SketchSolveRequest2d authored = default, CancellationToken cancellationToken = default) =>
        SketchConstraintSolver.SolveFreeformOffsetAttachments(CreateRequest(authored), _sources.AsSpan(), cancellationToken);

    internal bool Matches(SketchFreeformOffsetChain2d association, SketchSolveRequest2d source) =>
        ReferenceEquals(association, _association) && _base == (source.Points.Length, source.Segments.Length, source.Arcs.Length, source.FitSplines.Length) &&
        source.Circles.Length == _circles.Length &&
        source.Conics.Length == _conics.Length && source.Ellipses.Length == _ellipses.Length && source.ControlSplines.Length == _controls.Length;

    internal SketchSolveRequest2d RebindAttachments(SketchFreeformOffsetChainGeometry2d previous, SketchSolveRequest2d authored,
        int[] points, out bool removed, CancellationToken cancellationToken) =>
        SketchConstraintAddressMap2d.Remap(previous.CreateRequest(authored), CreateRequest(), points,
            Identity(_segments.Length), Identity(_circles.Length), Identity(_arcs.Length), cancellationToken, out removed,
            new(Identity(_conics.Length), Identity(_ellipses.Length), Identity(_controls.Length), Identity(_fits.Length)));

    private static int[] Identity(int count) => SketchConstraintAddressMap2d.InitializeMap(count, count);

    internal static SketchFreeformOffsetChainGeometry2d? Build(SketchFreeformOffsetChain2d association,
        SketchSolveRequest2d source, SketchOffsetChainPlan plan, double distance,
        SketchFreeformOffsetChainGeometry2d? previous, out int[] pointMap, CancellationToken cancellationToken)
    {
        var positions = new List<Point2d>();
        var bindings = new List<Binding>();
        var shared = SketchConstraintAddressMap2d.InitializeMap(plan.CrossingCount, 0);
        foreach (var path in plan.Paths)
        {
            var first = Joint(path.StartCrossing, path.Parts[0].Sites[0]);
            var current = first;
            for (var index = 0; index < path.Parts.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = path.Parts[index];
                var last = part.Sites[^1];
                var end = index + 1 < path.Parts.Length ? Add(last) : path.Seam ? first : Joint(path.EndCrossing, last);
                var nodes = new int[part.Sites.Length];
                nodes[0] = current;
                nodes[^1] = end;
                for (var node = 1; node + 1 < nodes.Length; node++)
                    nodes[node] = Add(part.Sites[node]);
                bindings.Add(new(nodes, part.IsArc ? Add(part.Center) : -1, part.Periodic, part.Sweep < 0, part.IsSegment));
                current = end;
            }
        }

        var baseCount = source.Points.Length;
        var identity = SketchConstraintAddressMap2d.InitializeMap(previous?.Points.Length ?? baseCount, baseCount);
        pointMap = identity;
        var assigned = SketchConstraintAddressMap2d.InitializeMap(positions.Count, 0);
        var points = ImmutableArray.CreateBuilder<SketchPoint2d>();
        points.AddRange(source.Points);
        if (previous is not null)
        {
            if (previous.IsClosed != plan.Closed || previous.IsTrimmed != (plan.CrossingCount != 0) ||
                previous._bindings.Length != bindings.Count)
                return null;
            points.AddRange(previous.Points.AsSpan()[baseCount..]);
            for (var index = 0; index < bindings.Count; index++)
            {
                var before = previous._bindings[index];
                var after = bindings[index];
                if (before.Segment != after.Segment || (before.Center >= 0) != (after.Center >= 0) ||
                    !Retain(before.Nodes[0], after.Nodes[0]) || !Retain(before.Nodes[^1], after.Nodes[^1]))
                    return null;
                if (before.Center >= 0 && !Retain(before.Center, after.Center))
                    return null;
            }
            for (var index = 0; index < bindings.Count; index++)
            {
                var before = previous._bindings[index].Nodes;
                var after = bindings[index].Nodes;
                for (var node = 1; node + 1 < Math.Min(before.Length, after.Length); node++)
                    if (!Retain(before[node], after[node]))
                        return null;
            }
        }

        for (var index = 0; index < positions.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = new SketchPoint2d(positions[index], IsFixed: true);
            if (assigned[index] is var existing and >= 0)
                points[existing] = point;
            else
            {
                assigned[index] = points.Count;
                points.Add(point);
            }
        }
        var rebound = ImmutableArray.CreateBuilder<Binding>(bindings.Count);
        foreach (var binding in bindings)
            rebound.Add(new(Array.ConvertAll(binding.Nodes, node => assigned[node]), binding.Center < 0 ? -1 : assigned[binding.Center],
                binding.Periodic, binding.Reversed, binding.Segment));
        return new(association, source, points.ToImmutable(), rebound.MoveToImmutable(), distance, plan.Closed, plan.CrossingCount != 0);

        int Add(Point2d point)
        {
            var index = positions.Count;
            positions.Add(point);
            return index;
        }

        int Joint(int crossing, Point2d point)
        {
            if (crossing < 0)
                return Add(point);
            if (shared[crossing] < 0)
                shared[crossing] = Add(point);
            return shared[crossing];
        }

        bool Retain(int before, int current)
        {
            if (assigned[current] >= 0)
                return assigned[current] == before;
            if (identity[before] >= 0)
                return false;
            assigned[current] = before;
            identity[before] = before;
            return true;
        }
    }
}
