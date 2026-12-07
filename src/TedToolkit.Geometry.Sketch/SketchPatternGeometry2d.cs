using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Maps the original point and curve addresses to those in one materialized instance.</summary>
/// <param name="Id">The identity of this slot within the association. Surviving slots retain their IDs through updates.</param>
/// <param name="Placement">The instance's slot and placement.</param>
/// <param name="Points">The original and copy point indices in the expanded geometry.</param>
/// <param name="Curves">The original and copy curve addresses in the expanded geometry.</param>
public sealed record SketchPatternInstance2d(Guid Id, SketchPatternPlacement2d Placement,
    ImmutableArray<(int Seed, int Copy)> Points, ImmutableArray<(SketchCurveRef2d Seed, SketchCurveRef2d Copy)> Curves);

/// <summary>Contains a planar sketch expanded with one association's active pattern instances.</summary>
public sealed partial class SketchPatternGeometry2d
{
    private readonly ImmutableArray<SketchPatternPoint2d> _pointRelations;
    private readonly ImmutableArray<CircleConstraint2d> _radiusRelations;
    private readonly ImmutableArray<CurvePairConstraint2d> _ellipseRadiusRelations;
    private readonly object _association;
    private readonly (int Points, int Segments, int Circles, int Arcs, int Conics, int Ellipses, int ControlSplines, int FitSplines) _base;

    internal SketchPatternGeometry2d(ImmutableArray<SketchPoint2d> points, ImmutableArray<SketchSegment2d> segments,
        ImmutableArray<SketchCircle2d> circles, ImmutableArray<SketchArc2d> arcs,
        ImmutableArray<SketchConic2d> conics, ImmutableArray<SketchEllipse2d> ellipses,
        ImmutableArray<SketchControlSpline2d> controlSplines, ImmutableArray<SketchFitSpline2d> fitSplines,
        ImmutableArray<SketchPatternPoint2d> pointRelations, ImmutableArray<CircleConstraint2d> radiusRelations,
        ImmutableArray<CurvePairConstraint2d> ellipseRadiusRelations,
        ImmutableArray<SketchPatternInstance2d> instances, object association,
        (int Points, int Segments, int Circles, int Arcs, int Conics, int Ellipses, int ControlSplines, int FitSplines) baseSizes)
    {
        Points = points;
        Segments = segments;
        Circles = circles;
        Arcs = arcs;
        Conics = conics;
        Ellipses = ellipses;
        ControlSplines = controlSplines;
        FitSplines = fitSplines;
        Instances = instances;
        _pointRelations = pointRelations;
        _radiusRelations = radiusRelations;
        _ellipseRadiusRelations = ellipseRadiusRelations;
        _association = association;
        _base = baseSizes;
    }

    /// <summary>Gets the base points followed by the points in each slot.</summary>
    public ImmutableArray<SketchPoint2d> Points { get; }

    /// <summary>Gets the base segment bindings followed by the copied segments.</summary>
    public ImmutableArray<SketchSegment2d> Segments { get; }

    /// <summary>Gets the base circle bindings followed by the copied circles.</summary>
    public ImmutableArray<SketchCircle2d> Circles { get; }

    /// <summary>Gets the base arc bindings followed by the copied arcs.</summary>
    public ImmutableArray<SketchArc2d> Arcs { get; }

    /// <summary>Gets the base conic bindings followed by the copied conics.</summary>
    public ImmutableArray<SketchConic2d> Conics { get; }

    /// <summary>Gets the base ellipse bindings followed by the copied ellipses.</summary>
    public ImmutableArray<SketchEllipse2d> Ellipses { get; }

    /// <summary>Gets the base control spline bindings followed by the copied splines.</summary>
    public ImmutableArray<SketchControlSpline2d> ControlSplines { get; }

    /// <summary>Gets the base fit spline bindings followed by the copied splines.</summary>
    public ImmutableArray<SketchFitSpline2d> FitSplines { get; }

    /// <summary>Gets the maps for all active copies in placement order.</summary>
    /// <remarks>A resize can change a surviving copy's dense addresses. Use its instance ID and original address to resolve the new index.</remarks>
    public ImmutableArray<SketchPatternInstance2d> Instances { get; }

    /// <summary>Creates a request over the expanded geometry and the supplied driving constraints.</summary>
    /// <param name="constraints">The authored constraints and their optional order. Their operands use the expanded geometry addresses.</param>
    /// <param name="retainAssociation">Whether to add the generated point and radius relations. Set to false to release the copies.</param>
    /// <returns>A request suitable for the planar solver. Base geometry comes from this snapshot.</returns>
    /// <remarks>
    /// Pass authored constraints before adding this association's generated rows. Any authored order precedes the generated rows.
    /// Alternate free-form bindings can supply the base prefix or the full expanded collection.
    /// Instantiate the association again when the original curve's binding or immutable shape changes.
    /// </remarks>
    /// <exception cref="ArgumentException">A supplied free-form collection contains only part of the expanded geometry.</exception>
    public SketchSolveRequest2d CreateRequest(SketchSolveRequest2d constraints = default, bool retainAssociation = true)
    {
        var circleConstraints = constraints.CircleConstraints;
        var curvePairs = constraints.CurvePairConstraints;
        var patternPoints = constraints.PatternPoints;
        var order = constraints.ConstraintOrder;
        if (retainAssociation)
        {
            circleConstraints = Append(circleConstraints, _radiusRelations);
            curvePairs = Append(curvePairs, _ellipseRadiusRelations);
            patternPoints = Append(patternPoints, _pointRelations);
            var added = _radiusRelations.Length + _ellipseRadiusRelations.Length + _pointRelations.Length;
            if (!order.IsEmpty && added != 0)
            {
                var expandedOrder = new SketchConstraintRef2d[order.Length + added];
                order.CopyTo(expandedOrder);
                var next = order.Length;
                for (var index = constraints.CircleConstraints.Length; index < circleConstraints.Length; index++)
                    expandedOrder[next++] = new(SketchConstraintFamily2d.Circle, index);
                for (var index = constraints.CurvePairConstraints.Length; index < curvePairs.Length; index++)
                    expandedOrder[next++] = new(SketchConstraintFamily2d.CurvePair, index);
                for (var index = constraints.PatternPoints.Length; index < patternPoints.Length; index++)
                    expandedOrder[next++] = new(SketchConstraintFamily2d.PatternPoint, index);
                order = expandedOrder;
            }
        }

        return new(Points.AsSpan())
        {
            Segments = Segments.AsSpan(), Circles = Circles.AsSpan(), Arcs = Arcs.AsSpan(),
            Conics = IncludeCopies(constraints.Conics, Conics, _base.Conics),
            Ellipses = IncludeCopies(constraints.Ellipses, Ellipses, _base.Ellipses),
            EllipseRadii = constraints.EllipseRadii,
            ControlSplines = IncludeCopies(constraints.ControlSplines, ControlSplines, _base.ControlSplines),
            FitSplines = IncludeCopies(constraints.FitSplines, FitSplines, _base.FitSplines),
            PointConstraints = constraints.PointConstraints,
            SegmentConstraints = constraints.SegmentConstraints,
            SegmentRelations = constraints.SegmentRelations,
            CircleConstraints = circleConstraints,
            ArcConstraints = constraints.ArcConstraints,
            PointCurveConstraints = constraints.PointCurveConstraints,
            CurvePairConstraints = curvePairs,
            PatternPoints = patternPoints,
            ConstraintOrder = order,
        };
    }

    private static ReadOnlySpan<T> IncludeCopies<T>(ReadOnlySpan<T> authored, ImmutableArray<T> expanded, int baseCount)
    {
        if (authored.IsEmpty)
            return expanded.AsSpan();
        if (expanded.Length == baseCount || authored.Length >= expanded.Length)
            return authored;
        if (authored.Length != baseCount)
            throw new ArgumentException("Free-form bindings must supply the base prefix or all expanded bindings.", nameof(authored));

        var combined = expanded.ToArray();
        authored.CopyTo(combined);
        return combined;
    }

    private static ReadOnlySpan<T> Append<T>(ReadOnlySpan<T> existing, ImmutableArray<T> added)
    {
        if (added.IsEmpty)
            return existing;
        if (existing.IsEmpty)
            return added.AsSpan();

        var merged = new T[existing.Length + added.Length];
        existing.CopyTo(merged);
        added.AsSpan().CopyTo(merged.AsSpan(existing.Length));
        return merged;
    }
}
