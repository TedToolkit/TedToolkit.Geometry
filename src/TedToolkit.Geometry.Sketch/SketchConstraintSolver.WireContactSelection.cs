// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tangent_relation, tangent_kind and tangent_to_plane in crates/sketch/src/wire_solve.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Chooses the contact end of a spatial tangent relation from the current authored positions.</summary>
    /// <param name="request">The wire definitions, resolved references and existing constraints before adding the relation.</param>
    /// <param name="candidate">The intended curve pair or curve-to-plane relation. The first operand is the drawn source.
    /// Set <see cref="WireConstraint3d.SecondIsReference"/> for a placed planar curve or an included model edge.</param>
    /// <param name="sourceEnd">The selected endpoint of the source curve, or null for the whole curve.</param>
    /// <param name="targetEnd">The selected endpoint of a drawn target, or null for the whole target.</param>
    /// <returns>A constraint with its contact choices fixed for subsequent solves. Joined segments and arcs
    /// return <see cref="WireConstraintKind.Tangent"/> with the segment first.</returns>
    /// <remarks>Use the nullable picks to distinguish an explicit start from a whole-curve selection. The two
    /// segment-end kinds also accept the stored segment end. Whole arcs and control splines use the nearer tip,
    /// favoring the start at a tie. A line selected against a fixed circle remains free to slide unless just
    /// one end lies on the circle or is constrained to it. Distances use the supporting line or full circle.
    /// Resolve once when adding the relation and store the returned constraint with the other solve inputs.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A wire, reference, relation or endpoint is invalid.</exception>
    /// <exception cref="ArgumentException">Two tips are picked, a source is fixed, a target cannot be used
    /// as the source, or the whole drawn segment and arc do not meet.</exception>
    /// <exception cref="InvalidOperationException">A reference is unresolved or the operands use incompatible spaces.</exception>
    public static WireConstraint3d ResolveWireTangent(WireSolveRequest3d request, WireConstraint3d candidate,
        WireEnd3d? sourceEnd = null, WireEnd3d? targetEnd = null)
    {
        if (!(IsWireCurveContact(candidate.Kind) || candidate.Kind is WireConstraintKind.TangentSegmentToPlane or
            WireConstraintKind.TangentSegmentEndToPlane or WireConstraintKind.TangentArcToPlane or WireConstraintKind.TangentSplineToPlane))
            throw new ArgumentOutOfRangeException(nameof(candidate), "Select a curve contact or a tangent to a plane.");
        if (sourceEnd.HasValue && (uint)sourceEnd.Value > (uint)WireEnd3d.End)
            throw new ArgumentOutOfRangeException(nameof(sourceEnd));
        if (targetEnd.HasValue && (uint)targetEnd.Value > (uint)WireEnd3d.End)
            throw new ArgumentOutOfRangeException(nameof(targetEnd));
        if (candidate.FirstIsReference)
            throw new ArgumentException("The source of the contact must be a drawn curve.", nameof(candidate));
        if (candidate.Kind is WireConstraintKind.TangentSegmentEndToArc or WireConstraintKind.TangentSegmentEndToPlane)
        {
            if ((uint)candidate.SegmentEnd > (uint)WireEnd3d.End)
                throw new ArgumentOutOfRangeException(nameof(candidate), "The stored segment end is invalid.");
            sourceEnd ??= candidate.SegmentEnd;
        }
        if (targetEnd.HasValue)
        {
            if (sourceEnd.HasValue || candidate.SecondIsReference)
                throw new ArgumentException("Only one drawn curve may supply an endpoint.", nameof(targetEnd));
            // An explicit pick on the second operand makes it the source, even if the
            // two entities already meet at a different pair of ends.
            var reversed = candidate.Kind switch
            {
                WireConstraintKind.TangentSegmentToArc => WireConstraintKind.TangentArcToSegment,
                WireConstraintKind.TangentArcToArc => WireConstraintKind.TangentArcToArc,
                WireConstraintKind.TangentArcToSegment => WireConstraintKind.TangentSegmentEndToArc,
                _ => throw new ArgumentException("The selected curve cannot serve as a tangent target.", nameof(targetEnd)),
            };
            candidate = candidate with { Kind = reversed, First = candidate.Second, Second = candidate.First };
            sourceEnd = targetEnd;
        }

        ValidateWireGeometry(request, default);
        if (candidate.Kind is WireConstraintKind.TangentSplineToPlane or WireConstraintKind.TangentSplineToArc or
            WireConstraintKind.TangentSplineToSegment)
            ValidateWireSplines(request, default);
        var inputs = new WireSolveRequest3d(request.Points)
        {
            PointSpaces = request.PointSpaces,
            Segments = request.Segments,
            Arcs = request.Arcs,
            Splines = request.Splines,
            References = request.References,
            Constraints = [candidate],
        };
        var binding = BindWireRelation(inputs, 0);
        if (!binding.Available)
            throw new InvalidOperationException("The wire operands must resolve in the same coordinate space.");
        var operands = binding.Operands;
        var sourceArc = candidate.Kind is WireConstraintKind.TangentArcToArc or WireConstraintKind.TangentArcToSegment or
            WireConstraintKind.TangentArcToPlane;
        if (sourceEnd is { } tip)
            return SelectTip(candidate, tip, sourceArc);

        if (candidate.Kind is WireConstraintKind.TangentSegmentToArc or WireConstraintKind.TangentArcToSegment)
        {
            if (JoinedWireTangent(request, binding) is { } joined)
                return joined;
            if (!candidate.SecondIsReference)
                throw new ArgumentException("A drawn segment and arc must first meet at an endpoint.", nameof(candidate));
        }
        if (candidate.Kind == WireConstraintKind.TangentSegmentToPlane)
            return candidate;

        var start = operands[0].At(request.Points);
        var end = candidate.Kind switch
        {
            WireConstraintKind.TangentSegmentToArc => operands[1].At(request.Points),
            WireConstraintKind.TangentArcToArc or WireConstraintKind.TangentArcToSegment or
                WireConstraintKind.TangentArcToPlane => operands[2].At(request.Points),
            _ => request.Points[request.Splines[candidate.First].Points[^1]],
        };
        var target = operands.AsSpan(sourceArc ? 3 : 2);
        var plane = binding.Constraint.Plane;
        var d0 = TangencyDistanceSquared(start, target, plane, request.Points);
        var d1 = TangencyDistanceSquared(end, target, plane, request.Points);
        if (candidate.Kind == WireConstraintKind.TangentSegmentToArc)
        {
            var linked0 = d0 <= WireAcceptance * WireAcceptance || OnTargetCircle(request, operands[0].Point, candidate);
            var linked1 = d1 <= WireAcceptance * WireAcceptance || OnTargetCircle(request, operands[1].Point, candidate);
            if (linked0 == linked1)
                return candidate;
            return SelectTip(candidate, linked0 ? WireEnd3d.Start : WireEnd3d.End, false);
        }
        return SelectTip(candidate, d0 <= d1 ? WireEnd3d.Start : WireEnd3d.End, sourceArc);

        static WireConstraint3d SelectTip(WireConstraint3d relation, WireEnd3d end, bool arc) => relation.Kind switch
        {
            WireConstraintKind.TangentSegmentToPlane => relation with { Kind = WireConstraintKind.TangentSegmentEndToPlane, SegmentEnd = end },
            WireConstraintKind.TangentSegmentToArc => relation with { Kind = WireConstraintKind.TangentSegmentEndToArc, SegmentEnd = end },
            _ when arc => relation with { ArcEnd = end },
            _ => relation with { SegmentEnd = end },
        };
    }

    private static WireConstraint3d? JoinedWireTangent(WireSolveRequest3d request, WireRelation binding)
    {
        var relation = binding.Constraint;
        var firstLine = relation.Kind == WireConstraintKind.TangentSegmentToArc;
        if (firstLine && relation.SecondIsReference)
            return null;
        var operands = binding.Operands;
        for (var i = 0; i <= 1; i++)
        for (var j = 0; j <= 2; j += 2)
        {
            var line = operands[firstLine ? i : 3 + i];
            var arc = operands[firstLine ? 2 + j : j];
            if (WireOffset(line.At(request.Points), arc.At(request.Points)).Length < 1e-9 ||
                IsAuthoredJoin(request, line, arc, relation.Second, i == 0 ? WireEnd3d.Start : WireEnd3d.End))
                return new(WireConstraintKind.Tangent, firstLine ? relation.First : relation.Second,
                    firstLine ? relation.Second : relation.First)
                {
                    FirstIsReference = !firstLine && relation.SecondIsReference,
                    SegmentEnd = i == 0 ? WireEnd3d.Start : WireEnd3d.End,
                    ArcEnd = j == 0 ? WireEnd3d.Start : WireEnd3d.End,
                };
        }
        return null;
    }

    private static bool IsAuthoredJoin(WireSolveRequest3d request, WireOperand line, WireOperand arc, int edge, WireEnd3d tip)
    {
        if (line.IsFitPoint && line.Point == arc.Point)
            return true;
        foreach (var c in request.Constraints)
        {
            if (line.IsFitPoint)
            {
                if (c.Kind == WireConstraintKind.Coincident && !c.FirstIsReference && !c.SecondIsReference &&
                    (c.First == line.Point && c.Second == arc.Point || c.First == arc.Point && c.Second == line.Point))
                    return true;
            }
            else if (JoinsIncludedEdge(request, c, arc.Point, edge, tip))
                return true;
        }
        return false;
    }

    private static bool OnTargetCircle(WireSolveRequest3d request, int point, WireConstraint3d relation)
    {
        foreach (var c in request.Constraints)
        {
            if (c.Kind == WireConstraintKind.PointOnArc && !c.FirstIsReference && c.First == point &&
                c.Second == relation.Second && c.SecondIsReference == relation.SecondIsReference)
                return true;
            if (relation.SecondIsReference && JoinsIncludedEdge(request, c, point, relation.Second))
                return true;
        }
        return false;
    }

    // tangent_kind needs the authored line tip. tangent_relation only checks the other
    // operand's wire ID for a circular edge, regardless of which trim point it names.
    private static bool JoinsIncludedEdge(WireSolveRequest3d request, WireConstraint3d c, int point, int edge,
        WireEnd3d? tip = null)
    {
        if (c.Kind != WireConstraintKind.Coincident || c.FirstIsReference == c.SecondIsReference ||
            (c.FirstIsReference ? c.Second : c.First) != point)
            return false;
        var slot = c.FirstIsReference ? c.First : c.Second;
        return (uint)slot < (uint)request.References.Length && request.References[slot].EdgePoint is { } source &&
            source.Edge == edge && (!tip.HasValue || source.Tip == tip.Value);
    }

    // cad-geom/src/constraint.rs::values::point_to_curve_distance_sq evaluates the same
    // line and circle residuals as the solver. A full circle includes the arc's extensions.
    private static double TangencyDistanceSquared(Point3d point, ReadOnlySpan<WireOperand> target, Plane3d plane,
        ReadOnlySpan<Point3d> points)
    {
        if (target.IsEmpty)
        {
            var signed = WireOffset(point, plane.Origin).Dot(plane.Normal);
            return signed * signed;
        }
        var p = ConstraintVector3d<ConstraintReal>.Constant(point);
        var a = ConstraintVector3d<ConstraintReal>.Constant(target[0].At(points));
        var b = ConstraintVector3d<ConstraintReal>.Constant(target[1].At(points));
        if (target.Length == 2)
        {
            var residual = ConstraintGeometry3d.PointOnLine(p, a, b);
            var value = residual.Dot(residual).Value;
            return double.IsFinite(value) ? value : double.PositiveInfinity;
        }
        var c = ConstraintVector3d<ConstraintReal>.Constant(target[2].At(points));
        var (height, radial) = ConstraintGeometry3d.PointOnCircle(p, a, b, c);
        var squared = height.Value * height.Value + radial.Value * radial.Value;
        return double.IsFinite(squared) ? squared : double.PositiveInfinity;
    }
}
