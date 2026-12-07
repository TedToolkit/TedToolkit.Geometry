// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts instance ownership and point mapping from SolidCraft's crates/sketch/src/pattern.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Owns copies of selected planar points and curves in an ordered set of pattern slots.</summary>
/// <remarks>The original geometry keeps its addresses. Each copy is identified by its instance ID and the original's address.</remarks>
public sealed class SketchPattern2d
{
    private const double MaximumCoordinate = 1e9;
    private readonly ImmutableArray<int> _points;
    private readonly ImmutableArray<SketchCurveRef2d> _curves;
    private readonly ImmutableArray<(Guid Id, SketchPatternPlacement2d Placement)> _slots;
    private readonly object _association;

    private SketchPattern2d(ImmutableArray<int> points, ImmutableArray<SketchCurveRef2d> curves,
        ImmutableArray<(Guid Id, SketchPatternPlacement2d Placement)> slots, object association)
    {
        _points = points;
        _curves = curves;
        _slots = slots;
        _association = association;
    }

    /// <summary>Creates an association for the selected original points and curves.</summary>
    /// <param name="points">The indices of explicitly selected points. Curve defining points are also copied.</param>
    /// <param name="curves">The addresses of selected planar curves.</param>
    /// <param name="placements">The evaluated copy slots in the required output order.</param>
    /// <exception cref="ArgumentException">The selection is empty or a copy slot is repeated.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selection address, placement or slot count is invalid.</exception>
    public static SketchPattern2d Create(ReadOnlySpan<int> points, ReadOnlySpan<SketchCurveRef2d> curves,
        ReadOnlySpan<SketchPatternPlacement2d> placements)
    {
        if (points.IsEmpty && curves.IsEmpty)
            throw new ArgumentException("A pattern needs at least one original point or curve.", nameof(points));
        foreach (var point in points)
            ArgumentOutOfRangeException.ThrowIfNegative(point, nameof(points));
        foreach (var curve in curves)
        {
            if (curve.Index < 0 || !Enum.IsDefined(curve.Kind))
                throw new ArgumentOutOfRangeException(nameof(curves), "A pattern curve address is invalid.");
        }

        return new SketchPattern2d(ImmutableArray.Create(points).Distinct().ToImmutableArray(),
            ImmutableArray.Create(curves).Distinct().ToImmutableArray(), [], new object()).WithPlacements(placements);
    }

    /// <summary>Updates the placements, retaining the identity of each surviving slot and retiring removed slots.</summary>
    /// <param name="placements">Copy slots in the new output order. An empty span retires all instances.</param>
    /// <returns>A new association over the same original selection.</returns>
    /// <exception cref="ArgumentException">A copy slot is repeated.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A placement or slot count is invalid.</exception>
    public SketchPattern2d WithPlacements(ReadOnlySpan<SketchPatternPlacement2d> placements)
    {
        SketchPatternRow2d.ValidateCount(placements.Length + 1);
        var existing = _slots.ToDictionary(slot => (slot.Placement.FirstIndex, slot.Placement.SecondIndex), slot => slot.Id);
        var seen = new HashSet<(int, int)>();
        var slots = ImmutableArray.CreateBuilder<(Guid, SketchPatternPlacement2d)>(placements.Length);
        foreach (var placement in placements)
        {
            var key = (placement.FirstIndex, placement.SecondIndex);
            if ((uint)key.FirstIndex >= SketchPatternRow2d.MaximumCount || (uint)key.SecondIndex >= SketchPatternRow2d.MaximumCount ||
                key == (0, 0) || placement.Center < -1 || !(Math.Abs(placement.Angle) <= Math.Tau) ||
                !IsInRange(placement.Offset) || !IsDirectionValid(placement.FirstDirection) || !IsDirectionValid(placement.SecondDirection))
                throw new ArgumentOutOfRangeException(nameof(placements), "A pattern slot or its transform is invalid.");
            if (!seen.Add(key))
                throw new ArgumentException("Each pattern slot must occur at most once.", nameof(placements));

            slots.Add((existing.TryGetValue(key, out var id) ? id : Guid.NewGuid(), placement));
        }

        return new(_points, _curves, slots.MoveToImmutable(), _association);
    }

    /// <summary>Appends the active pattern instances to the supplied geometry at its current pose.</summary>
    /// <param name="request">Base geometry in the original point and curve address order, before adding this pattern's copies.</param>
    /// <param name="cancellationToken">The token to observe during the placement and copying of geometry.</param>
    /// <returns>The expanded geometry, its associative constraints, and the address maps of the instances.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An original, axis or center address is invalid, or a copy falls outside the sketch range.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public SketchPatternGeometry2d Instantiate(SketchSolveRequest2d request, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var seedPoints = GetSeedPoints(request, cancellationToken);
        var points = ImmutableArray.CreateBuilder<SketchPoint2d>(checked(request.Points.Length + seedPoints.Length * _slots.Length));
        var segments = ImmutableArray.CreateBuilder<SketchSegment2d>();
        var circles = ImmutableArray.CreateBuilder<SketchCircle2d>();
        var arcs = ImmutableArray.CreateBuilder<SketchArc2d>();
        var conics = ImmutableArray.CreateBuilder<SketchConic2d>();
        var ellipses = ImmutableArray.CreateBuilder<SketchEllipse2d>();
        var controls = ImmutableArray.CreateBuilder<SketchControlSpline2d>();
        var fits = ImmutableArray.CreateBuilder<SketchFitSpline2d>();
        points.AddRange(request.Points);
        segments.AddRange(request.Segments);
        circles.AddRange(request.Circles);
        arcs.AddRange(request.Arcs);
        conics.AddRange(request.Conics);
        ellipses.AddRange(request.Ellipses);
        controls.AddRange(request.ControlSplines);
        fits.AddRange(request.FitSplines);

        var patternPoints = ImmutableArray.CreateBuilder<SketchPatternPoint2d>(seedPoints.Length * _slots.Length);
        var patternRadii = ImmutableArray.CreateBuilder<CircleConstraint2d>();
        var patternEllipseRadii = ImmutableArray.CreateBuilder<CurvePairConstraint2d>();
        var instances = ImmutableArray.CreateBuilder<SketchPatternInstance2d>(_slots.Length);
        var mapped = new Dictionary<int, int>(seedPoints.Length);
        foreach (var (id, placement) in _slots)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var center = placement.Center < 0 ? default : ReadPoint(request.Points, placement.Center);
            var translation = placement.Offset + GetDirectionOffset(placement.FirstDirection, request) + GetDirectionOffset(placement.SecondDirection, request);
            var (sin, cos) = Math.SinCos(placement.Angle);
            var pointCopies = ImmutableArray.CreateBuilder<(int, int)>(seedPoints.Length);
            mapped.Clear();
            foreach (var seed in seedPoints)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var relative = request.Points[seed].Position.OffsetFrom(center);
                var position = new Point2d(center.X + (cos * relative.X - sin * relative.Y) + translation.X,
                    center.Y + (sin * relative.X + cos * relative.Y) + translation.Y);
                if (!(Math.Abs(position.X) <= MaximumCoordinate && Math.Abs(position.Y) <= MaximumCoordinate))
                    throw new ArgumentOutOfRangeException(nameof(request), "A pattern copy falls outside the sketch range.");

                var copy = points.Count;
                mapped.Add(seed, copy);
                points.Add(new(position));
                pointCopies.Add((seed, copy));
                patternPoints.Add(placement.BindPoint(seed, copy));
            }

            var curveCopies = ImmutableArray.CreateBuilder<(SketchCurveRef2d, SketchCurveRef2d)>(_curves.Length);
            foreach (var seed in _curves)
            {
                cancellationToken.ThrowIfCancellationRequested();
                int copy;
                switch (seed.Kind)
                {
                    case SketchCurveKind2d.Segment:
                        var segment = request.Segments[seed.Index];
                        copy = segments.Count;
                        segments.Add(new(mapped[segment.Start], mapped[segment.End]));
                        break;
                    case SketchCurveKind2d.Circle:
                        var circle = request.Circles[seed.Index];
                        copy = circles.Count;
                        circles.Add(new(mapped[circle.Center], circle.Radius));
                        patternRadii.Add(new(CircleConstraintKind.EqualRadius, seed.Index, copy));
                        break;
                    case SketchCurveKind2d.Arc:
                        var arc = request.Arcs[seed.Index];
                        copy = arcs.Count;
                        arcs.Add(new(mapped[arc.Center], mapped[arc.Start], mapped[arc.End], arc.IsReversed));
                        break;
                    case SketchCurveKind2d.Conic:
                        var conic = request.Conics[seed.Index];
                        copy = conics.Count;
                        conics.Add(conic with { Start = mapped[conic.Start], Apex = mapped[conic.Apex], End = mapped[conic.End] });
                        break;
                    case SketchCurveKind2d.Ellipse:
                        var ellipse = request.Ellipses[seed.Index];
                        copy = ellipses.Count;
                        ellipses.Add(new(mapped[ellipse.Center], mapped[ellipse.MajorAxisEnd], ellipse.MinorRadius));
                        patternEllipseRadii.Add(new(CurvePairConstraintKind.EqualEllipseMinorRadius, seed, new(seed.Kind, copy)));
                        break;
                    case SketchCurveKind2d.ControlSpline:
                        var control = request.ControlSplines[seed.Index];
                        copy = controls.Count;
                        controls.Add(control with { Points = MapPoints(control.Points), IsFixed = false });
                        break;
                    case SketchCurveKind2d.FitSpline:
                        var fit = request.FitSplines[seed.Index];
                        copy = fits.Count;
                        fits.Add(fit with { Points = MapPoints(fit.Points), TangentHandles = MapPoints(fit.TangentHandles), IsFixed = false });
                        break;
                    default:
                        throw new ArgumentOutOfRangeException(nameof(request), "A pattern curve kind is unsupported.");
                }
                curveCopies.Add((seed, new(seed.Kind, copy)));
            }

            instances.Add(new(id, placement, pointCopies.MoveToImmutable(), curveCopies.MoveToImmutable()));
        }

        return new(points.MoveToImmutable(), segments.ToImmutable(), circles.ToImmutable(), arcs.ToImmutable(),
            conics.ToImmutable(), ellipses.ToImmutable(), controls.ToImmutable(), fits.ToImmutable(),
            patternPoints.MoveToImmutable(), patternRadii.ToImmutable(), patternEllipseRadii.ToImmutable(),
            instances.MoveToImmutable(), _association,
            (request.Points.Length, request.Segments.Length, request.Circles.Length, request.Arcs.Length, request.Conics.Length,
                request.Ellipses.Length, request.ControlSplines.Length, request.FitSplines.Length));

        ImmutableArray<int> MapPoints(ImmutableArray<int> source) => source.IsDefaultOrEmpty ? source :
            source.Select(point => mapped[point]).ToImmutableArray();
    }

    private int[] GetSeedPoints(SketchSolveRequest2d request, CancellationToken cancellationToken)
    {
        var seen = new HashSet<int>();
        var points = new List<int>();
        foreach (var curve in _curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            switch (curve.Kind)
            {
                case SketchCurveKind2d.Segment when curve.Index < request.Segments.Length:
                    var segment = request.Segments[curve.Index];
                    Add(segment.Start, request.Points.Length);
                    Add(segment.End, request.Points.Length);
                    break;
                case SketchCurveKind2d.Circle when curve.Index < request.Circles.Length:
                    Add(request.Circles[curve.Index].Center, request.Points.Length);
                    break;
                case SketchCurveKind2d.Arc when curve.Index < request.Arcs.Length:
                    var arc = request.Arcs[curve.Index];
                    Add(arc.Center, request.Points.Length);
                    Add(arc.Start, request.Points.Length);
                    Add(arc.End, request.Points.Length);
                    break;
                case SketchCurveKind2d.Conic when curve.Index < request.Conics.Length:
                    var conic = request.Conics[curve.Index];
                    Add(conic.Start, request.Points.Length);
                    Add(conic.Apex, request.Points.Length);
                    Add(conic.End, request.Points.Length);
                    break;
                case SketchCurveKind2d.Ellipse when curve.Index < request.Ellipses.Length:
                    var ellipse = request.Ellipses[curve.Index];
                    Add(ellipse.Center, request.Points.Length);
                    Add(ellipse.MajorAxisEnd, request.Points.Length);
                    break;
                case SketchCurveKind2d.ControlSpline when curve.Index < request.ControlSplines.Length:
                    foreach (var point in request.ControlSplines[curve.Index].Points.AsSpan())
                        Add(point, request.Points.Length);
                    break;
                case SketchCurveKind2d.FitSpline when curve.Index < request.FitSplines.Length:
                    var fit = request.FitSplines[curve.Index];
                    foreach (var point in fit.Points.AsSpan())
                        Add(point, request.Points.Length);
                    foreach (var point in fit.TangentHandles.AsSpan())
                        Add(point, request.Points.Length);
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(request), "An original pattern curve is missing.");
            }
        }

        foreach (var point in _points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Add(point, request.Points.Length);
        }
        return points.ToArray();

        void Add(int point, int count)
        {
            if ((uint)point >= (uint)count)
                throw new ArgumentOutOfRangeException(nameof(request), "An original pattern point is missing.");
            if (seen.Add(point))
                points.Add(point);
        }
    }

    private static Vector2d GetDirectionOffset(SketchPatternDirection2d? direction, SketchSolveRequest2d request)
    {
        if (direction is not { } reference)
            return default;
        if ((uint)reference.Segment >= (uint)request.Segments.Length)
            throw new ArgumentOutOfRangeException(nameof(request), "A pattern reference segment is missing.");
        var line = request.Segments[reference.Segment];
        var delta = ReadPoint(request.Points, line.End).OffsetFrom(ReadPoint(request.Points, line.Start));
        return delta.TryUnitize(out var unit) ? unit * reference.Offset.X + new Vector2d(-unit.Y, unit.X) * reference.Offset.Y : default;
    }

    private static Point2d ReadPoint(ReadOnlySpan<SketchPoint2d> points, int index) => (uint)index < (uint)points.Length
        ? points[index].Position : throw new ArgumentOutOfRangeException(nameof(index), "A pattern reference point is missing.");

    private static bool IsDirectionValid(SketchPatternDirection2d? direction) =>
        direction is not { } reference || (reference.Segment >= 0 && IsInRange(reference.Offset));

    private static bool IsInRange(Vector2d offset) => Math.Abs(offset.X) <= MaximumCoordinate && Math.Abs(offset.Y) <= MaximumCoordinate;
}
