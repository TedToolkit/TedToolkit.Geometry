// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid/tangent_sections.rs for planar and cylindrical sections.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryReadTangentSectionDirections(BrepEdgeId edgeId, BrepEdge edge, double parameter, Vector3d axis,
        ReadOnlySpan<BrepEdgeUseReference> uses, Span<Vector3d> directions, double tieLimit, double baseStep,
        CancellationToken cancellationToken)
    {
        if (edge.Curve is not (Line3d or LineSegment3d) || uses.Length != 4)
            return false;

        try
        {
            if (!HasCylinderAndPanelSectors(uses))
                return false;
            var at = edge.Curve.Evaluate(parameter);
            var helper = Math.Abs(axis.X) <= Math.Abs(axis.Y) && Math.Abs(axis.X) <= Math.Abs(axis.Z) ? new Vector3d(1, 0, 0) :
                Math.Abs(axis.Y) <= Math.Abs(axis.Z) ? new Vector3d(0, 1, 0) : new Vector3d(0, 0, 1);
            if (!at.IsFinite || !axis.Cross(helper).TryNormalizeDirection(out var u))
                return false;
            var v = axis.Cross(u);
            var sections = new TangentSection[uses.Length];
            var tangent = new bool[uses.Length];
            var faces = new HashSet<BrepFaceId>();
            var carriers = new Dictionary<BrepFaceId, CylinderSurface3d>();
            var scale = at.MaximumMagnitude;
            var reach = 0d;
            for (var i = 0; i < uses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = uses[i].Face;
                faces.Add(id);
                var face = GetFace(id);
                var leaving = ReadSectionVector(directions[i]);
                if (!(leaving.Length > 0))
                    return false;
                tangent[i] = directions[i].Dot(directions[(i + 1) % uses.Length]) > tieLimit;
                if (face.Plane is { } plane && face.ProceduralBlend is null && face.ProceduralSweep is null && face.DraftedSurface is null)
                {
                    if (!plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                        return false;
                    var projected = ReadSectionVector(normal);
                    if (!(projected.Length >= .5))
                        return false;
                    var offset = normal.Dot(plane.Origin.OffsetFrom(at));
                    var foot = projected * (offset / projected.LengthSquared);
                    var along = SectionPerpendicular(projected) * (1 / projected.Length);
                    var side = along.Dot(leaving);
                    if (!(Math.Abs(side) >= .5 * leaving.Length))
                        return false;
                    sections[i] = new(foot, projected, along * Math.Sign(side), offset, 0);
                    scale = Math.Max(scale, plane.Origin.MaximumMagnitude);
                }
                else
                {
                    if (face.SurfaceLabel is not CylinderFaceLabel || face.ProceduralBlend is not null ||
                        face.ProceduralSweep is not null || face.DraftedSurface is not null)
                        return false;
                    if (!carriers.TryGetValue(id, out var cylinder))
                    {
                        if (face.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d known)
                            return false;
                        carriers.Add(id, cylinder = known);
                    }
                    var frame = cylinder.Frame;
                    var direction = frame.ZAxis;
                    if (!(direction.Cross(axis).Length <= 1e-9 && cylinder.Radius > 0))
                        return false;
                    var offset = frame.Origin.OffsetFrom(at);
                    var center = ReadSectionVector(offset.Subtract(direction.Scale(offset.Dot(axis) / direction.Dot(axis))));
                    if (!(-center).TryUnitize(out var normal))
                        return false;
                    var along = SectionPerpendicular(normal);
                    var side = along.Dot(leaving);
                    if (!(Math.Abs(side) >= .5 * leaving.Length))
                        return false;
                    sections[i] = new(center, normal, along * Math.Sign(side), 0, cylinder.Radius);
                    scale = Math.Max(scale, frame.Origin.MaximumMagnitude + cylinder.Radius);
                }
                reach = Math.Max(reach, sections[i].Foot.Length);
            }

            if (!TryReadTangentClearance(edgeId, at, faces, cancellationToken, out var free))
                return false;
            var cap = Math.Min(free - reach, sections.Min(section => section.IsLine ? double.PositiveInfinity : section.Radius));
            var slack = CertifiedGeometry.Gamma(32) * (scale + Math.Abs(cap));
            var maxStep = cap - slack;
            if (!(baseStep < maxStep && double.IsFinite(slack) && slack < DefaultTolerance / 64))
                return false;

            var step = ChooseTangentSectionStep(sections, tangent, baseStep, maxStep, slack, cancellationToken);
            if (step is not { } readAt)
            {
                if (!TryReadTangentTouch(sections, tangent, baseStep, slack, cancellationToken))
                    return false;
                readAt = baseStep;
            }

            Span<Vector3d> resolved = stackalloc Vector3d[4];
            for (var i = 0; i < sections.Length; i++)
            {
                var q = sections[i].At(readAt);
                if (!u.Scale(q.X).Add(v.Scale(q.Y)).TryNormalizeDirection(out resolved[i]))
                    return false;
            }
            resolved.CopyTo(directions);
            return true;

            Vector2d ReadSectionVector(Vector3d vector) => new(vector.Dot(u), vector.Dot(v));
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            // The additional support/clearance proof is optional. The original radial check still validates the edge.
            return false;
        }
    }

    private bool HasCylinderAndPanelSectors(ReadOnlySpan<BrepEdgeUseReference> uses)
    {
        Span<BrepEdgeUseReference> wall = stackalloc BrepEdgeUseReference[2];
        Span<BrepEdgeUseReference> panel = stackalloc BrepEdgeUseReference[2];
        var walls = 0;
        var panels = 0;
        foreach (var use in uses)
        {
            var face = GetFace(use.Face);
            if (face.Plane is not null && panels < panel.Length)
                panel[panels++] = use;
            else if (face.Plane is null && face.SurfaceLabel is CylinderFaceLabel && walls < wall.Length)
                wall[walls++] = use;
            else
                return false;
        }
        if (walls != 2 || panels != 2 || wall[0].Face != wall[1].Face || wall[0].LoopIndex != wall[1].LoopIndex ||
            wall[0].TrimIndex == wall[1].TrimIndex || wall[0].IsUpper == wall[1].IsUpper ||
            panel[0].Face == panel[1].Face || panel[0].IsUpper == panel[1].IsUpper)
            return false;

        // The panel split retains the same affine chart on both faces.
        var first = GetFace(panel[0].Face).Plane!;
        var second = GetFace(panel[1].Face).Plane!;
        return first.Origin == second.Origin && first.AxisU == second.AxisU && first.AxisV == second.AxisV;
    }

    private readonly record struct TangentSection(Vector2d Origin, Vector2d Normal, Vector2d Tangent, double Offset, double Radius)
    {
        internal bool IsLine => Radius == 0;
        internal Vector2d Foot => IsLine ? Origin : Origin + Radius * Normal;

        internal Vector2d At(double step)
        {
            if (IsLine)
                return Origin + step * Tangent;
            var halfChord = step / (2 * Radius);
            return Foot - (step * halfChord) * Normal + (step * Math.Sqrt((1 - halfChord) * (1 + halfChord))) * Tangent;
        }

        internal double Gap(Vector2d point) => IsLine ? Normal.Dot(point) - Offset : (point - Origin).Length - Radius;
        internal TangentSection MoveFootToEdge() => IsLine ? this with { Origin = default, Offset = 0 } : this with { Origin = -Radius * Normal };

        internal double Drift(double step)
        {
            var reach = Foot.Length;
            return reach < step ? Math.Asin(reach / step) + (IsLine ? 0 : Math.Asin(step / (2 * Radius))) : double.NaN;
        }

        internal double StepAt(Vector2d ray)
        {
            var cos = Normal.Dot(ray);
            var sin = Tangent.Dot(ray);
            return cos >= .5 && sin >= 0 ? 2 * Radius * Math.Sin(.5 * Math.Atan2(sin, cos)) : double.NaN;
        }
    }

    private static Vector2d SectionPerpendicular(Vector2d v) => new(-v.Y, v.X);

    private static double? ChooseTangentSectionStep(TangentSection[] sections, bool[] tangent, double baseStep, double maxStep,
        double slack, CancellationToken cancellationToken)
    {
        var limit = DefaultTolerance + slack;
        var level = DefaultTolerance + 2 * slack;
        var candidates = new List<double> { baseStep };
        for (var i = 0; i < sections.Length; i++)
        {
            if (!tangent[i])
                continue;
            var a = sections[i];
            var b = sections[(i + 1) % sections.Length];
            foreach (var value in new[] { level, -level })
            {
                AddTangentGapRoots(a, b, value, candidates);
                AddTangentGapRoots(b, a, value, candidates);
            }
        }
        candidates.Sort();
        foreach (var step in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!(baseStep <= step && step <= maxStep))
                continue;
            if (!TangentSectionPairsStayTogether(sections, step, limit))
                return null;
            var apart = true;
            for (var i = 0; i < sections.Length; i++)
            {
                if (!tangent[i])
                    continue;
                var a = sections[i];
                var b = sections[(i + 1) % sections.Length];
                apart &= Math.Abs(a.Gap(b.At(step))) > limit && Math.Abs(b.Gap(a.At(step))) > limit;
            }
            if (apart)
                return step > baseStep && TangentSectionsReadInOrder(sections, tangent, step, slack) ? step : null;
        }
        return null;
    }

    private static void AddTangentGapRoots(TangentSection a, TangentSection b, double value, List<double> candidates)
    {
        if (a.IsLine)
        {
            if (b.IsLine)
            {
                var slope = b.Normal.Dot(a.Tangent);
                if (slope != 0)
                    candidates.Add((value - b.Gap(a.Foot)) / slope);
                return;
            }
            var big = b.Radius + value;
            if (!(big > 0))
                return;
            var origin = a.Foot - b.Origin;
            var parallel = origin.Dot(a.Tangent);
            var normal = origin.Cross(a.Tangent);
            var sag = Math.Abs(normal);
            var discriminant = (big - sag) * (big + sag);
            if (discriminant >= 0)
            {
                var root = Math.Sqrt(discriminant);
                candidates.Add(-parallel - root);
                candidates.Add(-parallel + root);
            }
            return;
        }

        var toward = b.IsLine ? b.Normal : a.Origin - b.Origin;
        if (!toward.TryUnitize(out var phase))
            return;
        var bigRadius = b.Radius + value;
        if (!b.IsLine && !(bigRadius > 0))
            return;
        var distance = toward.Length;
        var cosine = b.IsLine ? (value - b.Gap(a.Origin)) / (a.Radius * distance) :
            ((bigRadius - distance) * (bigRadius + distance) - a.Radius * a.Radius) / (2 * a.Radius * distance);
        if (!(Math.Abs(cosine) <= 1))
            return;
        var along = cosine * phase;
        var across = Math.Sqrt((1 - cosine) * (1 + cosine)) * SectionPerpendicular(phase);
        candidates.Add(a.StepAt(along + across));
        candidates.Add(a.StepAt(along - across));
    }

    private static bool TryReadTangentTouch(TangentSection[] sections, bool[] tangent, double step, double slack,
        CancellationToken cancellationToken)
    {
        var limit = DefaultTolerance + slack;
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!tangent[i])
                continue;
            var a = sections[i];
            var b = sections[(i + 1) % sections.Length];
            if (!(Math.Abs(a.Gap(b.Foot)) <= limit && Math.Abs(b.Gap(a.Foot)) <= limit))
                return false;
        }
        for (var i = 0; i < sections.Length; i++)
            sections[i] = sections[i].MoveFootToEdge();
        return TangentSectionPairsStayTogether(sections, step, limit) && TangentSectionsReadInOrder(sections, tangent, step, slack);
    }

    private static bool TangentSectionPairsStayTogether(TangentSection[] sections, double step, double limit)
    {
        for (var i = 0; i < sections.Length; i++)
        {
            var a = sections[i];
            var b = sections[(i + 1) % sections.Length];
            if (!TangentGapsDoNotCross(a, b, step, limit) || !TangentGapsDoNotCross(b, a, step, limit))
                return false;
        }
        return true;
    }

    private static bool TangentGapsDoNotCross(TangentSection a, TangentSection b, double step, double limit)
    {
        var first = b.Gap(a.Foot);
        var last = b.Gap(a.At(step));
        var low = Math.Min(first, last);
        var high = Math.Max(first, last);
        if (a.IsLine)
        {
            if (!b.IsLine)
                Include(a.Tangent.Dot(b.Origin - a.Foot));
        }
        else
        {
            var toward = b.IsLine ? b.Normal : a.Origin - b.Origin;
            if (toward != default)
            {
                if (!toward.TryUnitize(out var phase))
                    return false;
                Include(a.StepAt(phase));
                Include(a.StepAt(-phase));
            }
        }
        return double.IsFinite(low) && double.IsFinite(high) && (low >= -limit || high <= limit);

        void Include(double station)
        {
            if (!(0 <= station && station <= step))
                return;
            var gap = b.Gap(a.At(station));
            low = Math.Min(low, gap);
            high = Math.Max(high, gap);
        }
    }

    private static bool TangentSectionsReadInOrder(TangentSection[] sections, bool[] tangent, double step, double slack)
    {
        for (var i = 0; i < sections.Length; i++)
        {
            var a = sections[i];
            var b = sections[(i + 1) % sections.Length];
            var p = a.At(step);
            var q = b.At(step);
            var turn = p.Cross(q);
            var pLength = p.Length;
            var qLength = q.Length;
            if (!(pLength > slack && qLength > slack))
                return false;
            if (tangent[i])
            {
                if (!(Math.Abs(turn) > slack * (pLength + qLength)) ||
                    !ReadSide(a, p, q, turn) || !ReadSide(b, q, p, -turn))
                    return false;
            }
            else
            {
                var atEdge = ReadPositiveSectionAngle(a.Tangent, b.Tangent);
                var rounding = Math.Asin(slack / pLength) + Math.Asin(slack / qLength);
                var drift = a.Drift(step) + b.Drift(step) + rounding + 64 * (double.BitIncrement(1) - 1);
                if (!(atEdge > drift && Math.Tau - atEdge > drift && Math.Abs(ReadPositiveSectionAngle(p, q) - atEdge) <= drift))
                    return false;
            }
        }
        return true;

        static bool ReadSide(TangentSection section, Vector2d own, Vector2d other, double turn)
        {
            var gradient = section.IsLine ? section.Normal : own - section.Origin;
            if (!gradient.TryUnitize(out var unit))
                return false;
            var lean = own.Cross(unit) / own.Length;
            var gap = section.Gap(other);
            return Math.Abs(lean) >= .5 && double.IsFinite(gap) && Math.Sign(gap) * Math.Sign(lean) == Math.Sign(turn);
        }

        static double ReadPositiveSectionAngle(Vector2d from, Vector2d to)
        {
            var angle = Math.Atan2(from.Cross(to), from.Dot(to));
            return angle < 0 ? angle + Math.Tau : angle;
        }
    }

    private bool TryReadTangentClearance(BrepEdgeId edgeId, Point3d point, HashSet<BrepFaceId> faces,
        CancellationToken cancellationToken, out double free)
    {
        free = double.PositiveInfinity;
        var at = new Bounds3d(point);
        var seen = new HashSet<BrepEdgeId> { edgeId };
        if (!ReadVertexClearance(GetEdge(edgeId), ref free))
            return false;
        foreach (var id in faces)
            foreach (var loopId in GetFace(id).Loops)
            {
                var loop = GetLoop(loopId);
                if (loop.Vertex.HasValue || loop.Edges.Length != loop.TrimCount)
                    return false;
                foreach (var use in loop.Edges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!seen.Add(use.Edge))
                        continue;
                    var edge = GetEdge(use.Edge);
                    if (!ReadVertexClearance(edge, ref free) ||
                        !TryBoundTangentNeighbor(edge, at, cancellationToken, out var lower))
                        return false;
                    free = Math.Min(free, ((RoundedInterval)lower).TightSubtract(edge.Tolerance).Low);
                }
            }
        return double.IsFinite(free) && free > 0;

        bool ReadVertexClearance(BrepEdge edge, ref double limit)
        {
            if (edge.StartVertex is not { } from || edge.EndVertex is not { } to)
                return false;
            Include(from, ref limit);
            Include(to, ref limit);
            return limit > 0;
        }

        void Include(BrepVertexId id, ref double limit)
        {
            var vertex = GetVertex(id);
            var distance = ClearanceSearch.LowerDistance(at, new(vertex.Point), 0);
            limit = Math.Min(limit, ((RoundedInterval)distance).TightSubtract(vertex.Tolerance).Low);
        }
    }

    private static bool TryBoundTangentNeighbor(BrepEdge edge, Bounds3d at, CancellationToken cancellationToken, out double lower)
    {
        lower = double.PositiveInfinity;
        var work = new Stack<ParameterInterval>();
        work.Push(edge.Interval);
        var pieces = 1;
        while (work.TryPop(out var span))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ClearanceSearch.TryGetCurveBounds(edge.Curve, span, out var box))
                return false;
            var distance = ClearanceSearch.LowerDistance(at, box, 0);
            if (distance >= lower)
                continue;
            var midpoint = span.Midpoint;
            if (distance < box.Size.Length && pieces < 64 && span.Min < midpoint && midpoint < span.Max)
            {
                pieces++;
                work.Push(new(span.Min, midpoint));
                work.Push(new(midpoint, span.Max));
            }
            else
                lower = distance;
        }
        return double.IsFinite(lower);
    }
}
