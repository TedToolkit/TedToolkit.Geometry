// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed curve simplicity proof in SolidCraft's crates/sketch/src/freeform_offset/trim.rs.

namespace TedToolkit.Geometry.Sketch;

internal static class SketchOffsetChainSimplicity
{
    private const int MaximumPairWork = 4_000_000;
    private const int MaximumDepth = 14;

    private sealed record Primitive(SketchOffsetBezier Curve, int Start, int End)
    {
        public SketchOffsetVectorBounds Bounds { get; } = BoundsOf(Curve);
    }

    public static bool Verify(SketchOffsetChainPlan plan, CancellationToken cancellationToken)
    {
        var primitives = new List<Primitive>();
        var node = plan.CrossingCount;
        var origin = plan.Paths[0].Parts[0].Sites[0];
        foreach (var path in plan.Paths)
        {
            var firstNode = path.StartCrossing >= 0 ? path.StartCrossing : node++;
            var from = firstNode;
            for (var index = 0; index < path.Parts.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = path.Parts[index];
                var to = index + 1 < path.Parts.Length ? node++ :
                    path.Seam ? firstNode : path.EndCrossing >= 0 ? path.EndCrossing : node++;
                if (part.Cubics is { } cubics)
                {
                    var start = from;
                    for (var span = 0; span < cubics.Length; span++)
                    {
                        var end = span + 1 < cubics.Length ? node++ : to;
                        primitives.Add(new(SketchOffsetBezier.FromFit(cubics[span], origin), start, end));
                        start = end;
                    }
                }
                else
                {
                    var start = from;
                    var sign = Math.Sign(part.Sweep);
                    var radial = part.Sites[0].OffsetFrom(part.Center);
                    var last = part.Sites[^1].OffsetFrom(part.Center);
                    var begin = Math.Atan2(radial.Y, radial.X);
                    var sweep = sign * SketchAngles2d.Positive(sign * (Math.Atan2(last.Y, last.X) - begin));
                    if (Math.Abs(sweep - part.Sweep) > 1e-6)
                        return false;
                    var steps = (int)Math.Ceiling(Math.Abs(sweep) / (Math.PI / 4));
                    if (steps < 1)
                        return false;
                    var radius = sign > 0 ? radial.Length : last.Length;
                    var circle = new Circle3d(Frame3d.Identity.Translate(new(part.Center.X, part.Center.Y, 0)), radius);
                    for (var span = 0; span < steps; span++)
                    {
                        var end = span + 1 < steps ? node++ : to;
                        var a = begin + sweep * span / steps;
                        var b = begin + sweep * (span + 1) / steps;
                        var arc = new CircularArc3d(circle, Math.Min(a, b), Math.Max(a, b)).ToBSplineCurve();
                        if (sign < 0)
                            arc = arc.Reverse();
                        primitives.Add(new(SketchOffsetBezier.FromExactSpan(arc, origin), start, end));
                        start = end;
                    }
                }
                from = to;
            }
        }

        foreach (var primitive in primitives)
        {
            var curve = primitive.Curve;
            var chord = curve.Site(true) - curve.Site(false);
            for (var index = 1; index < curve.ControlCount; index++)
                if (!((curve.CartesianControl(index) - curve.CartesianControl(index - 1)).Dot(chord).Lower > 1e-18))
                    return false;
        }

        var remaining = MaximumPairWork;
        for (var index = 0; index < primitives.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var next = index + 1; next < primitives.Count; next++)
                if (!Apart(primitives[index], primitives[next], 0, ref remaining, cancellationToken))
                    return false;
        }
        return true;
    }

    private static bool Apart(Primitive first, Primitive second, int depth, ref int remaining, CancellationToken cancellationToken)
    {
        if (remaining-- <= 0)
            return false;
        if ((remaining & 1023) == 0)
            cancellationToken.ThrowIfCancellationRequested();

        var a = first.Curve;
        var b = second.Curve;
        if (!SharesEnd(first.Start) && !SharesEnd(first.End))
        {
            if (Separate(first.Bounds.X, second.Bounds.X) || Separate(first.Bounds.Y, second.Bounds.Y))
                return true;
            if (SeparatingAxis((a.Site(true) - a.Site(false)).Left) || SeparatingAxis((b.Site(true) - b.Site(false)).Left))
                return true;
        }
        else if (!SharesEnd(first.Start) || !SharesEnd(first.End))
        {
            var endA = SharesEnd(first.End);
            var endB = second.End == (endA ? first.End : first.Start);
            var joint = SketchOffsetVectorBounds.Union(a.Site(endA), b.Site(endB));
            var near = Leaving(b, endB, joint, average: false) - Leaving(a, endA, joint, average: false);
            var average = Leaving(b, endB, joint, average: true) - Leaving(a, endA, joint, average: true);
            if (SeparatesAtJoint(near) || SeparatesAtJoint(average))
                return true;

            bool SeparatesAtJoint(Vector2d axis)
            {
                if (!axis.TryUnitize(out var n))
                    return false;
                var direction = SketchOffsetVectorBounds.At(n.X, n.Y);
                var magnitude = joint.Midpoint.OffsetFrom(default).Length;
                var margin = 1e-12 * (1 + magnitude);
                return SideIsClear(a, endA, joint, direction, -margin) && SideIsClear(b, endB, joint, direction, margin);
            }
        }

        if (depth >= MaximumDepth)
            return false;
        if (Diagonal(first.Bounds) >= Diagonal(second.Bounds))
        {
            var (left, right) = a.Split(.5);
            return Apart(new(left, first.Start, -1), second, depth + 1, ref remaining, cancellationToken) &&
                Apart(new(right, -1, first.End), second, depth + 1, ref remaining, cancellationToken);
        }
        var (lower, upper) = b.Split(.5);
        return Apart(first, new(lower, second.Start, -1), depth + 1, ref remaining, cancellationToken) &&
            Apart(first, new(upper, -1, second.End), depth + 1, ref remaining, cancellationToken);

        bool SharesEnd(int id) => id >= 0 && (id == second.Start || id == second.End);
        bool SeparatingAxis(SketchOffsetVectorBounds direction) => Separate(Project(a, direction), Project(b, direction));
    }

    private static bool SideIsClear(SketchOffsetBezier curve, bool end, SketchOffsetVectorBounds joint,
        SketchOffsetVectorBounds direction, double margin)
    {
        var skip = end ? curve.ControlCount - 1 : 0;
        for (var index = 0; index < curve.ControlCount; index++)
        {
            if (index == skip)
                continue;
            var dot = (curve.CartesianControl(index) - joint).Dot(direction);
            if (!(margin < 0 ? dot.Upper < margin : dot.Lower > margin))
                return false;
        }
        return true;
    }

    private static Vector2d Leaving(SketchOffsetBezier curve, bool end, SketchOffsetVectorBounds joint, bool average)
    {
        var skip = end ? curve.ControlCount - 1 : 0;
        var vector = default(Vector2d);
        if (average)
        {
            for (var index = 0; index < curve.ControlCount; index++)
                if (index != skip)
                    vector += curve.CartesianControl(index).Midpoint.OffsetFrom(joint.Midpoint);
        }
        else
            vector = curve.CartesianControl(end ? skip - 1 : 1).Midpoint.OffsetFrom(joint.Midpoint);
        return vector.TryUnitize(out var unit) ? unit : default;
    }

    private static SketchOffsetVectorBounds BoundsOf(SketchOffsetBezier curve)
    {
        var bounds = curve.CartesianControl(0);
        for (var index = 1; index < curve.ControlCount; index++)
            bounds = SketchOffsetVectorBounds.Union(bounds, curve.CartesianControl(index));
        return bounds;
    }

    private static SketchOffsetInterval Project(SketchOffsetBezier curve, SketchOffsetVectorBounds axis)
    {
        var projection = curve.CartesianControl(0).Dot(axis);
        for (var index = 1; index < curve.ControlCount; index++)
            projection = SketchOffsetInterval.Union(projection, curve.CartesianControl(index).Dot(axis));
        return projection;
    }

    private static bool Separate(SketchOffsetInterval a, SketchOffsetInterval b) => a.Upper < b.Lower || b.Upper < a.Lower;

    private static double Diagonal(SketchOffsetVectorBounds bounds) => double.Hypot(bounds.X.Upper - bounds.X.Lower,
        bounds.Y.Upper - bounds.Y.Lower);
}
