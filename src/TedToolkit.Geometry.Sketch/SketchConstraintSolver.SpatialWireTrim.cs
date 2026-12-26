// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crates/sketch/src/wire_modify.rs::remap_trim_constraints, wire_end_is_held,
// trim_drawn_wire and the constraint preflight of wire_fillet.rs::fillet_drawn_lines.

using System.Collections.Immutable;
using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Addresses a drawn straight segment or circular arc for a spatial edit.</summary>
/// <param name="Index">The zero-based address in the selected collection.</param>
/// <param name="IsArc">True for an arc, false for a segment.</param>
public readonly record struct WireTrimSource3d(int Index, bool IsArc = false);

/// <summary>Reports the edited geometry and the new addresses of surviving points and relations.</summary>
public readonly ref struct WireTrimResult3d
{
    internal WireTrimResult3d(WireSolveRequest3d request, WireTrimSource3d? kept, WireTrimSource3d? created,
        ImmutableArray<int> pointMap, ImmutableArray<int> constraintMap)
    {
        Request = request;
        Kept = kept;
        Created = created;
        PointMap = pointMap;
        ConstraintMap = constraintMap;
    }

    /// <summary>Gets the edited snapshot ready for the next spatial solve.</summary>
    public WireSolveRequest3d Request { get; }
    /// <summary>Gets the original curve address if a portion survives.</summary>
    public WireTrimSource3d? Kept { get; }
    /// <summary>Gets the second curve address after a split.</summary>
    public WireTrimSource3d? Created { get; }
    /// <summary>Gets the new index per old point, with −1 for removed points.</summary>
    public ImmutableArray<int> PointMap { get; }
    /// <summary>Gets the new index per old constraint, with −1 for removed constraints.</summary>
    public ImmutableArray<int> ConstraintMap { get; }
}

public static partial class SketchConstraintSolver
{
    /// <summary>Removes an already selected interval of a drawn spatial line or arc and rebinds its constraints.</summary>
    /// <param name="request">The pre-edit fit points, entities, references and authored relations.</param>
    /// <param name="source">The segment or arc to trim in its own coordinate space.</param>
    /// <param name="from">Start of the removed span as a fraction of length in [0,1].</param>
    /// <param name="to">End of the removed span as a fraction of length greater than <paramref name="from"/>.</param>
    /// <param name="cancellationToken">The token to observe while rebuilding the snapshot.</param>
    /// <returns>The retained geometry and maps into its solve order.</returns>
    /// <remarks>Supply cut fractions after resolving the pick and intersections. With an interior cut,
    /// whole-curve relations stay on the first piece. Endpoint contacts follow the surviving end.
    /// A point shared by another curve stays with that curve. Removed private fit points retire.
    /// Removing [0,1] deletes the source and shifts subsequent indices in its curve collection.</remarks>
    /// <exception cref="ArgumentException">The request, source, fractions or resulting geometry are invalid.</exception>
    /// <exception cref="ArithmeticException">A cut creates a degenerate or unrepresentable piece.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static WireTrimResult3d TrimWire(WireSolveRequest3d request, WireTrimSource3d source,
        double from, double to, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(0 <= from && from < to && to <= 1))
            throw new ArgumentOutOfRangeException(nameof(from), "Choose a nonempty interval from zero to one.");
        var original = ReadTrimSource(request, source, cancellationToken);
        var split = from > 0 && to < 1;
        var delete = from == 0 && to == 1;
        var trailing = source.IsArc ? request.Arcs.Length : request.Segments.Length;
        var space = WirePointSpace(request.PointSpaces, original.Start);

        // Keep the indexes of all authored points except private tips and arc
        // through-points that no surviving curve uses.
        var retire = new bool[request.Points.Length];
        retire[original.Start] = from == 0;
        retire[original.End] = to == 1;
        if (source.IsArc)
            retire[original.Through] = true;
        for (var i = 0; i < request.Segments.Length; i++)
            if (source.IsArc || i != source.Index)
            {
                var segment = request.Segments[i];
                retire[segment.Start] = retire[segment.End] = false;
            }
        for (var i = 0; i < request.Arcs.Length; i++)
            if (!source.IsArc || i != source.Index)
            {
                var arc = request.Arcs[i];
                retire[arc.Start] = retire[arc.Through] = retire[arc.End] = false;
            }
        foreach (var spline in request.Splines)
            foreach (var index in spline.Points)
                retire[index] = false;

        var map = new int[request.Points.Length];
        var points = new List<Point3d>();
        var spaces = new List<WireSpace3d>();
        var explicitSpaces = !request.PointSpaces.IsEmpty;
        for (var i = 0; i < request.Points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            map[i] = retire[i] ? -1 : Add(request.Points[i], WirePointSpace(request.PointSpaces, i));
        }
        var segments = new List<WireSegment3d>();
        var arcs = new List<WireArc3d>();
        for (var i = 0; i < request.Segments.Length; i++)
        {
            var segment = request.Segments[i];
            if (!source.IsArc && i == source.Index)
            {
                if (!delete)
                    segments.Add(default);
                continue;
            }
            segments.Add(new(map[segment.Start], map[segment.End]));
        }
        for (var i = 0; i < request.Arcs.Length; i++)
        {
            var arc = request.Arcs[i];
            if (source.IsArc && i == source.Index)
            {
                if (!delete)
                    arcs.Add(default);
                continue;
            }
            arcs.Add(new(map[arc.Start], map[arc.Through], map[arc.End]));
        }
        var splines = request.Splines.ToArray();
        for (var i = 0; i < splines.Length; i++)
            splines[i] = splines[i] with { Points = [.. splines[i].Points.Select(id => map[id])] };

        if (!delete)
        {
            var a = request.Points[original.Start];
            var b = request.Points[original.End];
            CircularArc3d circle = default;
            if (source.IsArc && !TryBuildWireArc(a, request.Points[original.Through], b, out circle))
                throw new ArithmeticException("The source arc no longer defines a circle.");
            var line = new LineSegment3d(a, b);
            Install(source.Index, from == 0 ? to : 0, from == 0 ? 1 : from);
            if (split)
                Install(trailing, to, 1);

            Point3d At(double fraction) => source.IsArc
                ? circle.Circle.Evaluate(circle.StartAngleRadians + fraction * (circle.EndAngleRadians - circle.StartAngleRadians))
                : line.Evaluate(fraction);

            void Install(int index, double lower, double upper)
            {
                var start = lower == 0 ? map[original.Start] : Add(At(lower), space);
                var end = upper == 1 ? map[original.End] : Add(At(upper), space);
                if (source.IsArc)
                {
                    var middle = Add(At(.5 * (lower + upper)), space);
                    if (!TryBuildWireArc(points[start], points[middle], points[end], out _))
                        throw new ArithmeticException("The trim would leave a degenerate spatial arc.");
                    if (index == arcs.Count)
                        arcs.Add(new(start, middle, end));
                    else
                        arcs[index] = new(start, middle, end);
                }
                else
                {
                    if (WireOffset(points[end], points[start]).Length < WireMinimumSegmentLength)
                        throw new ArithmeticException("The trim would leave a segment of negligible length.");
                    if (index == segments.Count)
                        segments.Add(new(start, end));
                    else
                        segments[index] = new(start, end);
                }
            }
        }
        var constraints = new List<WireConstraint3d>();
        var indices = new int[request.Constraints.Length];
        for (var i = 0; i < indices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            _ = BindWireRelation(request, i);
            indices[i] = -1;
            var relation = request.Constraints[i];
            var (first, second) = TrimOperands(relation);
            if (!source.IsArc && relation.Kind == Kind.EqualLength && (first == WireOperandRole.Segment && relation.First == source.Index ||
                second == WireOperandRole.Segment && relation.Second == source.Index))
                continue;
            if (relation.Kind is Kind.Distance or Kind.AxisDistance &&
                first == WireOperandRole.Point && second == WireOperandRole.Point &&
                OnOriginal(relation.First) && OnOriginal(relation.Second))
                continue;

            var left = Address(first, relation.First);
            var right = Address(second, relation.Second);
            if (first != WireOperandRole.Other && left < 0 || second != WireOperandRole.Other && right < 0)
                continue;
            if (TrimContact(relation, source) is { } end)
            {
                if (end == WireEnd3d.Start && from == 0 || end == WireEnd3d.End && to == 1)
                    continue;
                if (split && end == WireEnd3d.End)
                {
                    if (relation.Kind == Kind.Tangent && source.IsArc)
                        right = trailing;
                    else
                        left = trailing;
                }
            }
            indices[i] = constraints.Count;
            constraints.Add(relation with { First = left, Second = right });
        }

        var snapshot = new WireSolveRequest3d(points.ToArray())
        {
            Segments = segments.ToArray(), Arcs = arcs.ToArray(), Splines = splines, PointSpaces = spaces.ToArray(),
            Constraints = constraints.ToArray(), References = request.References.ToArray(),
            PointTarget = request.PointTarget is { } pick && map[pick.Point] >= 0 ? pick with { Point = map[pick.Point] } : null,
        };
        ValidateWireGeometry(snapshot, cancellationToken);
        for (var i = 0; i < constraints.Count; i++)
            _ = BindWireRelation(snapshot, i);
        return new(snapshot, delete ? null : source, split ? source with { Index = trailing } : null, [.. map], [.. indices]);

        int Add(Point3d point, WireSpace3d owner)
        {
            if (!IsWirePosition(point))
                throw new ArithmeticException("The trimmed point is outside the sketch range.");
            if (explicitSpaces)
                spaces.Add(owner);
            points.Add(point);
            return points.Count - 1;
        }

        bool OnOriginal(int id) => id == original.Start || id == original.End || source.IsArc && id == original.Through;

        int Address(WireOperandRole role, int index)
        {
            if (role == WireOperandRole.Point)
                return map[index];
            if (!delete || role != (source.IsArc ? WireOperandRole.Arc : WireOperandRole.Segment) || index < source.Index)
                return index;
            return index == source.Index ? -1 : index - 1;
        }
    }

    /// <summary>Checks whether extending a drawn wire must leave its current endpoint in place.</summary>
    /// <param name="request">The existing wire geometry and its authored constraints.</param>
    /// <param name="source">The drawn line or arc.</param>
    /// <param name="end">The fit point at the selected end.</param>
    /// <param name="componentToWorld">The component placement when checking joins between spaces.</param>
    /// <returns>True for a join within 1e−4 model units or an explicit holding constraint at the endpoint.</returns>
    /// <remarks>A whole-line plane or curve relation does not hold a particular tip.
    /// A point on a line or circle can be released on extension.</remarks>
    /// <exception cref="ArgumentException">Input geometry, constraints or the selected end are invalid.</exception>
    public static bool IsWireEndHeld(WireSolveRequest3d request, WireTrimSource3d source, WireEnd3d end,
        Frame3d componentToWorld = default)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan((uint)end, (uint)WireEnd3d.End);
        var original = ReadTrimSource(request, source, default);
        var point = end == WireEnd3d.Start ? original.Start : original.End;
        var tip = request.Points[point];
        var space = WirePointSpace(request.PointSpaces, point);

        for (var i = 0; i < request.Segments.Length; i++)
        {
            var segment = request.Segments[i];
            if ((source.IsArc || i != source.Index) && (Near(request, segment.Start) || Near(request, segment.End)))
                return true;
        }
        for (var i = 0; i < request.Arcs.Length; i++)
        {
            var arc = request.Arcs[i];
            if ((!source.IsArc || i != source.Index) && (Near(request, arc.Start) || Near(request, arc.End)))
                return true;
        }
        foreach (var spline in request.Splines)
            if (Near(request, spline.Points[0]) || Near(request, spline.Points[^1]))
                return true;

        for (var i = 0; i < request.Constraints.Length; i++)
        {
            _ = BindWireRelation(request, i);
            var relation = request.Constraints[i];
            var (a, b) = TrimOperands(relation);
            if (TrimContact(relation, source) == end ||
                relation.Kind == Kind.EqualLength && !source.IsArc &&
                    (a == WireOperandRole.Segment && relation.First == source.Index ||
                     b == WireOperandRole.Segment && relation.Second == source.Index) ||
                relation.Kind is Kind.Coincident or Kind.Distance or Kind.AxisDistance or Kind.Fix or Kind.OnPlane or Kind.PlaneDistance &&
                    (a == WireOperandRole.Point && relation.First == point || b == WireOperandRole.Point && relation.Second == point))
                return true;
        }
        return false;

        bool Near(WireSolveRequest3d data, int index)
        {
            var other = data.Points[index];
            if (WirePointSpace(data.PointSpaces, index) != space)
                other = space == WireSpace3d.Component ? componentToWorld.ToLocal(other) : componentToWorld.ToWorld(other);
            return WireOffset(tip, other).Length <= 1e-4;
        }
    }

    /// <summary>Finds the first curve relation that prevents shortening two segment ends for a spatial corner round.</summary>
    /// <param name="request">The authored segments and relations before rounding.</param>
    /// <param name="first">First segment index.</param>
    /// <param name="firstEnd">Its end at the shared corner.</param>
    /// <param name="second">Second segment index.</param>
    /// <param name="secondEnd">Its end at the shared corner.</param>
    /// <returns>The blocking constraint index or null if shortening is permitted by its curve relations.</returns>
    /// <remarks>The caller selects the meeting ends. Point operands can follow a retained virtual corner.
    /// Endpoint tangent contact with another curve blocks a round, as does equal length to a third segment.
    /// A tangent to a plane continues to act on the shortened line.</remarks>
    /// <exception cref="ArgumentException">A segment, endpoint or relation is invalid.</exception>
    public static int? FindWireCornerConflict(WireSolveRequest3d request, int first, WireEnd3d firstEnd,
        int second, WireEnd3d secondEnd)
    {
        if (first == second)
            throw new ArgumentException("Choose two different drawn lines.", nameof(second));
        if ((uint)firstEnd > (uint)WireEnd3d.End || (uint)secondEnd > (uint)WireEnd3d.End)
            throw new ArgumentOutOfRangeException(nameof(firstEnd));
        ValidateWireGeometry(request, default);
        if ((uint)first >= (uint)request.Segments.Length || (uint)second >= (uint)request.Segments.Length)
            throw new ArgumentOutOfRangeException(nameof(first));

        for (var i = 0; i < request.Constraints.Length; i++)
        {
            _ = BindWireRelation(request, i);
            var relation = request.Constraints[i];
            if (relation.Kind is Kind.Tangent or Kind.TangentSegmentEndToArc &&
                (TrimContact(relation, new(first)) == firstEnd || TrimContact(relation, new(second)) == secondEnd))
                return i;
            if (relation.Kind == Kind.EqualLength &&
                (!relation.FirstIsReference && Selected(relation.First)) != (!relation.SecondIsReference && Selected(relation.Second)))
                return i;
        }
        return null;

        bool Selected(int index) => index == first || index == second;
    }

    private enum WireOperandRole { Other, Point, Segment, Arc }

    private static (WireOperandRole First, WireOperandRole Second) TrimOperands(WireConstraint3d relation)
    {
        var (first, second) = relation.Kind switch
        {
            Kind.Coincident or Kind.Distance or Kind.AxisDistance => (WireOperandRole.Point, WireOperandRole.Point),
            Kind.Fix or Kind.OnPlane or Kind.PlaneDistance => (WireOperandRole.Point, WireOperandRole.Other),
            Kind.PointOnLine => (WireOperandRole.Point, WireOperandRole.Segment),
            Kind.PointOnArc => (WireOperandRole.Point, WireOperandRole.Arc),
            Kind.Parallel or Kind.Perpendicular or Kind.Collinear or Kind.EqualLength or Kind.Angle =>
                (WireOperandRole.Segment, WireOperandRole.Segment),
            Kind.TangentArcToSegment => (WireOperandRole.Arc, WireOperandRole.Segment),
            Kind.Tangent or Kind.TangentSegmentToArc or Kind.TangentSegmentEndToArc => (WireOperandRole.Segment, WireOperandRole.Arc),
            Kind.EqualRadius or Kind.TangentArcToArc => (WireOperandRole.Arc, WireOperandRole.Arc),
            Kind.ArcRadius or Kind.TangentArcToPlane => (WireOperandRole.Arc, WireOperandRole.Other),
            Kind.TangentSplineToArc => (WireOperandRole.Other, WireOperandRole.Arc),
            Kind.TangentSplineToSegment => (WireOperandRole.Other, WireOperandRole.Segment),
            Kind.TangentSplineToPlane => (WireOperandRole.Other, WireOperandRole.Other),
            _ => (WireOperandRole.Segment, WireOperandRole.Other),
        };
        return (relation.FirstIsReference ? WireOperandRole.Other : first, relation.SecondIsReference ? WireOperandRole.Other : second);
    }

    private static WireEnd3d? TrimContact(WireConstraint3d c, WireTrimSource3d source)
    {
        if (source.IsArc && c.Kind == Kind.Tangent && c.Second == source.Index)
            return c.ArcEnd;
        if (c.FirstIsReference || c.First != source.Index)
            return null;
        if (source.IsArc)
            return c.Kind is Kind.TangentArcToPlane or Kind.TangentArcToSegment or Kind.TangentArcToArc ? c.ArcEnd : null;
        return c.Kind is Kind.Tangent or Kind.TangentSegmentEndToArc or Kind.TangentSegmentEndToPlane ? c.SegmentEnd : null;
    }

    private static WireArc3d ReadTrimSource(WireSolveRequest3d request, WireTrimSource3d source, CancellationToken cancellationToken)
    {
        ValidateWireGeometry(request, cancellationToken);
        _ = ValidateWireSplines(request, cancellationToken);
        if (source.IsArc)
            return (uint)source.Index < (uint)request.Arcs.Length ? request.Arcs[source.Index] :
                throw new ArgumentOutOfRangeException(nameof(source));
        if ((uint)source.Index >= (uint)request.Segments.Length)
            throw new ArgumentOutOfRangeException(nameof(source));
        var line = request.Segments[source.Index];
        return new(line.Start, -1, line.End);
    }
}
