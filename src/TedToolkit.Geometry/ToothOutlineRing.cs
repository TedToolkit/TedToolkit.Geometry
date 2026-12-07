// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the repeated chord ring and crossing checks in solidcore/src/teeth/outline.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.ToothCurveSampling;

namespace TedToolkit.Geometry;

internal readonly struct ToothOutlineRing(ImmutableArray<Point2d> tooth, int count)
{
    private const int LeafSize = 4;

    internal double GetDoubledArea()
    {
        var value = 0d;
        for (var i = 0; i < tooth.Length; i++)
        {
            var a = tooth[i];
            var b = i + 1 < tooth.Length ? tooth[i + 1] : Turn(tooth[0], 1);
            value += a.X * b.Y - b.X * a.Y;
        }
        return value * count;
    }

    internal bool CrossesItself(double epsilon)
    {
        if (tooth.Length < 2)
            return false;
        var first = GetToothWithNeighbours(0);
        var levels = BuildTree(first, tooth.Length);
        var top = levels.Count - 1;
        var root = levels[top][0];
        var allowedWork = 400L * tooth.Length * count + 10_000_000;
        var work = 0L;
        var waiting = new Stack<NodePair>();

        for (var turns = 0; turns <= count / 2; turns++)
        {
            var (sine, cosine) = Math.SinCos(Math.Tau / count * turns);
            Point2d Move(Point2d point) => ToothOutline.Rotate(point, sine, cosine);
            if (turns > 0 && Distance(root.Center, Move(root.Center)) > 2 * root.Radius + epsilon)
                continue;
            var sameTooth = turns == 0;
            var other = sameTooth ? first : GetToothWithNeighbours(turns);
            waiting.Push(new(top, 0, top, 0));
            while (waiting.TryPop(out var pair))
            {
                CountWork();
                var (aLevel, aIndex, bLevel, bIndex) = pair;
                var a = levels[aLevel][aIndex];
                var b = levels[bLevel][bIndex];
                var sameNode = sameTooth && aLevel == bLevel && aIndex == bIndex;
                if (!sameNode && Distance(a.Center, Move(b.Center)) > a.Radius + b.Radius + epsilon)
                    continue;
                if (aLevel == 0 && bLevel == 0)
                {
                    for (var i = a.First; i < a.End; i++)
                    for (var j = sameNode ? i + 1 : b.First; j < b.End; j++)
                    {
                        CountWork();
                        if (ChordsCross(first, other, i, j, sameTooth, epsilon))
                            return true;
                    }
                    continue;
                }
                if (sameNode)
                {
                    var lower = aLevel - 1;
                    var aChild = 2 * aIndex;
                    var aLast = Math.Min(aChild + 2, levels[lower].Length);
                    for (var i = aChild; i < aLast; i++)
                    for (var j = i; j < aLast; j++)
                        waiting.Push(new(lower, i, lower, j));
                }
                else if (bLevel == 0 || (aLevel > 0 && a.Radius >= b.Radius))
                {
                    var lower = aLevel - 1;
                    for (var i = 2 * aIndex; i < Math.Min(2 * aIndex + 2, levels[lower].Length); i++)
                        waiting.Push(new(lower, i, bLevel, bIndex));
                }
                else
                {
                    var lower = bLevel - 1;
                    for (var j = 2 * bIndex; j < Math.Min(2 * bIndex + 2, levels[lower].Length); j++)
                        waiting.Push(new(aLevel, aIndex, lower, j));
                }
            }
        }
        return false;

        void CountWork()
        {
            if (++work > allowedWork)
                throw new ToothOutlineException(ToothOutlineRefusal.CrossingCheckTooIntricate);
        }
    }

    private Point2d Turn(Point2d point, int turns)
    {
        turns %= count;
        if (turns < 0)
            turns += count;
        return turns == 0 ? point : ToothOutline.Rotate(point, Math.Tau / count * turns);
    }

    private Point2d[] GetToothWithNeighbours(int turns)
    {
        var points = new Point2d[tooth.Length + 2];
        points[0] = Turn(tooth[^1], turns - 1);
        for (var i = 0; i < tooth.Length; i++)
            points[i + 1] = Turn(tooth[i], turns);
        points[^1] = Turn(tooth[0], turns + 1);
        return points;
    }

    private static List<Node[]> BuildTree(Point2d[] points, int count)
    {
        var level = new Node[(count + LeafSize - 1) / LeafSize];
        for (var i = 0; i < level.Length; i++)
        {
            var first = i * LeafSize;
            var end = Math.Min(first + LeafSize, count);
            var xmin = double.PositiveInfinity;
            var xmax = double.NegativeInfinity;
            var ymin = double.PositiveInfinity;
            var ymax = double.NegativeInfinity;
            for (var j = first + 1; j <= end + 1; j++)
            {
                var p = points[j];
                xmin = Math.Min(xmin, p.X);
                xmax = Math.Max(xmax, p.X);
                ymin = Math.Min(ymin, p.Y);
                ymax = Math.Max(ymax, p.Y);
            }
            var center = new Point2d((xmin + xmax) / 2, (ymin + ymax) / 2);
            var radius = 0d;
            for (var j = first + 1; j <= end + 1; j++)
                radius = Math.Max(radius, Distance(points[j], center));
            level[i] = new(center, radius * (1 + 1e-12), first, end);
        }
        var levels = new List<Node[]> { level };
        while (level.Length > 1)
        {
            var next = new Node[(level.Length + 1) / 2];
            for (var i = 0; i < next.Length; i++)
                next[i] = 2 * i + 1 < level.Length ? Enclose(level[2 * i], level[2 * i + 1]) : level[2 * i];
            levels.Add(next);
            level = next;
        }
        return levels;
    }

    private static Node Enclose(Node a, Node b)
    {
        var distance = Distance(a.Center, b.Center);
        if (distance + b.Radius <= a.Radius)
            return a with { End = b.End };
        if (distance + a.Radius <= b.Radius)
            return b with { First = a.First };
        var radius = (distance + a.Radius + b.Radius) / 2;
        var center = a.Center.Along(b.Center.OffsetFrom(a.Center), distance > 0 ? (radius - a.Radius) / distance : 0);
        return new(center, radius * (1 + 1e-12), a.First, b.End);
    }

    private static bool ChordsCross(Point2d[] a, Point2d[] b, int i, int j, bool sameTooth, double epsilon)
    {
        if (sameTooth && i == j)
            return false;
        var (o, p, q) = (a[i], a[i + 1], a[i + 2]);
        var (t, u, v) = (b[j], b[j + 1], b[j + 2]);
        var lp = Distance(p, q);
        var lu = Distance(u, v);
        if (lp > epsilon && lu > epsilon)
        {
            var dp = Side(u, v, p) / lu;
            var dq = Side(u, v, q) / lu;
            var du = Side(p, q, u) / lp;
            var dv = Side(p, q, v) / lp;
            if (dp * dq < 0 && du * dv < 0 && Math.Min(Math.Min(Math.Abs(dp), Math.Abs(dq)), Math.Min(Math.Abs(du), Math.Abs(dv))) > epsilon)
                return true;
        }
        if (PassesThrough(o, p, q, u, v, epsilon) || PassesThrough(t, u, v, p, q, epsilon))
            return true;
        var gap = 2 * epsilon;
        if (!(Distance(p, u) <= gap) || !(Distance(o, p) > gap && Distance(q, p) > gap && Distance(t, p) > gap && Distance(v, p) > gap))
            return false;

        var back = o.OffsetFrom(p);
        var sector = TurnTo(back, q.OffsetFrom(p));
        var entering = TurnTo(back, t.OffsetFrom(p));
        var leaving = TurnTo(back, v.OffsetFrom(p));
        if (IsNearAngle(entering, 0) || IsNearAngle(entering, sector) || IsNearAngle(leaving, 0) || IsNearAngle(leaving, sector))
            return false;
        return (entering < sector) != (leaving < sector);
    }

    private static bool PassesThrough(Point2d before, Point2d at, Point2d after, Point2d from, Point2d to, double epsilon)
    {
        var length = Distance(from, to);
        if (!(length > epsilon))
            return false;
        var off = Side(from, to, at) / length;
        var along = at.OffsetFrom(from).Dot(to.OffsetFrom(from)) / length;
        if (!(Math.Abs(off) <= epsilon && 2 * epsilon < along && along < length - 2 * epsilon))
            return false;
        var was = Side(from, to, before) / length;
        var will = Side(from, to, after) / length;
        return was * will < 0 && Math.Abs(was) > epsilon && Math.Abs(will) > epsilon;
    }

    private static double Side(Point2d from, Point2d to, Point2d of) => to.OffsetFrom(from).Cross(of.OffsetFrom(from));
    private static double TurnTo(Vector2d from, Vector2d to) => ToothOutline.PositiveModulo(Math.Atan2(from.Cross(to), from.Dot(to)), Math.Tau);
    private static bool IsNearAngle(double a, double b) => Math.Abs(a - b) < 1e-9 || Math.Abs(a - b) > Math.Tau - 1e-9;

    private readonly record struct Node(Point2d Center, double Radius, int First, int End);
    private readonly record struct NodePair(int LevelA, int IndexA, int LevelB, int IndexB);
}
