// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's hatch/clip.rs and hatch/clip/circle.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal readonly struct HatchFrame
{
    private readonly Point2d _origin;
    private readonly Vector2d _normal;

    internal HatchFrame(HatchLineFamily family)
    {
        _origin = family.Origin;
        var (sin, cos) = Math.SinCos(family.AngleRadians);
        var scale = Math.Max(Math.Abs(cos), Math.Abs(sin));
        var x = cos / scale;
        var y = sin / scale;
        var length = double.Hypot(x, y);
        Tangent = new(x / length, y / length);
        if (cos != 0 && Tangent.X == 0 || sin != 0 && Tangent.Y == 0)
            throw new ArithmeticException("A hatch direction loses a component during normalization.");
        _normal = new(-Tangent.Y, Tangent.X);
        NormSquared = HatchBound.Product(Tangent.X, Tangent.X) + HatchBound.Product(Tangent.Y, Tangent.Y);
    }

    internal Vector2d Tangent { get; }
    internal HatchBound NormSquared { get; }

    internal (HatchBound T, HatchBound H) Project(Point2d point)
    {
        var x = HatchBound.Difference(point.X, _origin.X);
        var y = HatchBound.Difference(point.Y, _origin.Y);
        return ((x * HatchBound.At(Tangent.X) + y * HatchBound.At(Tangent.Y)) / NormSquared,
            (x * HatchBound.At(_normal.X) + y * HatchBound.At(_normal.Y)) / NormSquared);
    }

    internal Point2d Point(double offset, double t)
    {
        var point = _origin.Along(_normal, offset).Along(Tangent, t);
        return HatchLimits.IsCoordinate(point) ? point :
            throw new ArithmeticException("A hatch output point exceeds the coordinate range.");
    }
}

internal readonly record struct HatchSpan(HatchBound Start, HatchBound End)
{
    internal bool ContainsDot(HatchBound dot)
    {
        if (dot.Low > Start.High && dot.High < End.Low)
            return true;
        if (dot.High <= Start.Low || dot.Low >= End.High)
            return false;
        throw new ArithmeticException("A dot cannot be separated from a boundary contact.");
    }

    internal bool TryClipDash(HatchParameter a, HatchParameter b, out double start, out double end)
    {
        start = end = 0;
        if (a.Bound.High >= b.Bound.Low)
            throw new ArithmeticException("A positive dash cannot be separated from its other endpoint.");
        if (b.Bound.High <= Start.Low || a.Bound.Low >= End.High)
            return false;
        var clipStart = a.Bound.High <= Start.Low;
        var clipEnd = End.High <= b.Bound.Low;
        if (!clipStart && a.Bound.Low < Start.High || !clipEnd && b.Bound.High > End.Low)
            throw new ArithmeticException("A dash cannot be clipped at the available precision.");
        var left = clipStart ? new HatchParameter(Start, Start.Middle) : a;
        var right = clipEnd ? new HatchParameter(End, End.Middle) : b;
        if (left.Bound.High >= right.Bound.Low)
        {
            if (left.Bound.Low == left.Bound.High && right.Bound.Low == right.Bound.High && left.Bound.Low == right.Bound.Low)
                return false;
            throw new ArithmeticException("A positive clipped dash cannot be certified.");
        }
        start = left.Nearest;
        end = right.Nearest;
        return true;
    }
}

internal sealed class HatchClipper
{
    private readonly ImmutableArray<Point2d>[]? _loops;
    private readonly CircularHatchRegion? _circle;
    private readonly HatchLimits _limits;

    internal HatchClipper(HatchRegion region, HatchLimits limits)
    {
        _limits = limits;
        switch (region)
        {
            case PolygonHatchRegion polygon:
                _loops = ValidatePolygon(polygon);
                break;
            case CircularHatchRegion circle:
                ValidateCircle(circle);
                _circle = circle;
                break;
            default:
                throw new ArgumentException("The hatch region shape is unsupported.", nameof(region));
        }
    }

    internal ProjectedHatchRegion Project(HatchFrame frame) =>
        _circle is { } circle ? new(frame, circle, _limits) : new(frame, _loops!, _limits);

    private static void ValidateCircle(CircularHatchRegion circle)
    {
        if (!HatchLimits.IsCoordinate(circle.Center) || !(circle.Radius >= 1e-12 && HatchLimits.IsCoordinate(circle.Radius)) ||
            circle.InnerRadius is { } inner && !(inner >= 1e-12 && inner < circle.Radius))
            throw new ArgumentException("A circular hatch region requires a valid disk or concentric annulus.");
        CheckExtent(circle.Center.X, circle.Radius);
        CheckExtent(circle.Center.Y, circle.Radius);

        static void CheckExtent(double center, double radius)
        {
            if (!HatchLimits.IsCoordinate(HatchBound.Difference(center, radius).Low) ||
                !HatchLimits.IsCoordinate(HatchBound.Difference(center, -radius).High))
                throw new ArgumentException("The circle exceeds the hatch coordinate range.");
        }
    }

    private ImmutableArray<Point2d>[] ValidatePolygon(PolygonHatchRegion polygon)
    {
        if (!polygon.Holes.IsDefault && polygon.Holes.Length > HatchLimits.MaximumPieces / 3)
            throw new InvalidOperationException("A hatch polygon exceeds the boundary piece limit.");
        var loops = polygon.Holes.IsDefault ? new[] { polygon.Outer } : [polygon.Outer, .. polygon.Holes];
        var pieceCount = 0;
        foreach (var loop in loops)
        {
            if (loop.IsDefaultOrEmpty || loop.Length < 3)
                throw new ArgumentException("A hatch polygon loop needs at least three vertices.");
            if (loop.Length > HatchLimits.MaximumPieces - pieceCount)
                throw new InvalidOperationException("A hatch polygon exceeds the boundary piece limit.");
            pieceCount += loop.Length;
        }
        foreach (var loop in loops)
            ValidateLoop(loop);
        for (var i = 1; i < loops.Length; i++)
        {
            Separate(loops[0], loops[i]);
            if (!Inside(loops[0], loops[i][0]))
                throw new ArgumentException("A hatch hole must be within the outer loop.");
            for (var j = 1; j < i; j++)
            {
                Separate(loops[j], loops[i]);
                if (Inside(loops[j], loops[i][0]) || Inside(loops[i], loops[j][0]))
                    throw new ArgumentException("Hatch holes must be disjoint.");
            }
        }
        return loops;
    }

    private void ValidateLoop(ImmutableArray<Point2d> loop)
    {
        for (var i = 0; i < loop.Length; i++)
        {
            _limits.Work();
            var a = loop[i];
            var b = Next(loop, i);
            if (!HatchLimits.IsCoordinate(a) || a == b)
                throw new ArgumentException("Hatch loop vertices must be finite, bounded, and distinct across each edge.");
        }
        for (var i = 0; i < loop.Length; i++)
        {
            var a = loop[i];
            var b = Next(loop, i);
            for (var j = i + 1; j < loop.Length; j++)
            {
                _limits.Work();
                var c = loop[j];
                var d = Next(loop, j);
                if (j == i + 1)
                {
                    if (Orientation(a, b, d) == 0 && !InBox(b, a, d))
                        throw new ArgumentException("Adjacent hatch edges overlap.");
                }
                else if (i == 0 && j == loop.Length - 1)
                {
                    if (Orientation(c, d, b) == 0 && !InBox(d, c, b))
                        throw new ArgumentException("Adjacent hatch edges overlap.");
                }
                else if (Intersects(a, b, c, d))
                    throw new ArgumentException("A hatch polygon loop must be simple.");
            }
        }
    }

    private void Separate(ImmutableArray<Point2d> a, ImmutableArray<Point2d> b)
    {
        for (var i = 0; i < a.Length; i++)
        for (var j = 0; j < b.Length; j++)
        {
            _limits.Work();
            if (Intersects(a[i], Next(a, i), b[j], Next(b, j)))
                throw new ArgumentException("Hatch region boundaries touch or intersect.");
        }
    }

    private bool Inside(ImmutableArray<Point2d> loop, Point2d point)
    {
        var inside = false;
        for (var i = 0; i < loop.Length; i++)
        {
            _limits.Work();
            var a = loop[i];
            var b = Next(loop, i);
            if ((a.Y > point.Y) != (b.Y > point.Y) && (Orientation(a, b, point) > 0) == (b.Y > a.Y))
                inside = !inside;
        }
        return inside;
    }

    private static Point2d Next(ImmutableArray<Point2d> loop, int i) => loop[i + 1 == loop.Length ? 0 : i + 1];

    private static bool Intersects(Point2d a, Point2d b, Point2d c, Point2d d)
    {
        if (Math.Max(a.X, b.X) < Math.Min(c.X, d.X) || Math.Max(c.X, d.X) < Math.Min(a.X, b.X) ||
            Math.Max(a.Y, b.Y) < Math.Min(c.Y, d.Y) || Math.Max(c.Y, d.Y) < Math.Min(a.Y, b.Y))
            return false;
        var abC = Orientation(a, b, c);
        var abD = Orientation(a, b, d);
        var cdA = Orientation(c, d, a);
        var cdB = Orientation(c, d, b);
        return abC == 0 && InBox(c, a, b) || abD == 0 && InBox(d, a, b) ||
            cdA == 0 && InBox(a, c, d) || cdB == 0 && InBox(b, c, d) || abC * abD < 0 && cdA * cdB < 0;
    }

    private static int Orientation(Point2d a, Point2d b, Point2d c) =>
        (HatchBound.Difference(b.X, a.X) * HatchBound.Difference(c.Y, a.Y) -
         HatchBound.Difference(b.Y, a.Y) * HatchBound.Difference(c.X, a.X)).Sign;

    private static bool InBox(Point2d p, Point2d a, Point2d b) =>
        p.X >= Math.Min(a.X, b.X) && p.X <= Math.Max(a.X, b.X) &&
        p.Y >= Math.Min(a.Y, b.Y) && p.Y <= Math.Max(a.Y, b.Y);
}

internal sealed class ProjectedHatchRegion
{
    private readonly record struct Contact(int Key, HatchBound At, bool Toggle, int BoundaryDelta = 0);
    private readonly HatchLimits _limits;
    private readonly (HatchBound T, HatchBound H)[][]? _loops;
    private readonly (HatchBound T, HatchBound H) _center;
    private readonly HatchBound _outerRadiusSquared;
    private readonly HatchBound? _innerRadiusSquared;

    internal ProjectedHatchRegion(HatchFrame frame, ImmutableArray<Point2d>[] loops, HatchLimits limits)
    {
        _limits = limits;
        _loops = new (HatchBound, HatchBound)[loops.Length][];
        Low = double.PositiveInfinity;
        High = double.NegativeInfinity;
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = loops[i];
            var projected = _loops[i] = new (HatchBound T, HatchBound H)[loop.Length];
            for (var j = 0; j < loop.Length; j++)
            {
                limits.Work();
                var point = projected[j] = frame.Project(loop[j]);
                Low = Math.Min(Low, point.H.Low);
                High = Math.Max(High, point.H.High);
            }
        }
    }

    internal ProjectedHatchRegion(HatchFrame frame, CircularHatchRegion circle, HatchLimits limits)
    {
        _limits = limits;
        _center = frame.Project(circle.Center);
        _outerRadiusSquared = HatchBound.Product(circle.Radius, circle.Radius) / frame.NormSquared;
        if (circle.InnerRadius is { } inner)
            _innerRadiusSquared = HatchBound.Product(inner, inner) / frame.NormSquared;
        var radius = _outerRadiusSquared.SquareRoot();
        Low = (_center.H - radius).Low;
        High = (_center.H + radius).High;
    }

    internal double Low { get; }
    internal double High { get; }

    internal List<HatchSpan> Clip(HatchBound offset)
    {
        var contacts = new List<Contact>();
        if (_loops is null)
        {
            AddCircleContacts(_outerRadiusSquared, offset, 0, contacts);
            if (_innerRadiusSquared is { } inner)
                AddCircleContacts(inner, offset, 2, contacts);
        }
        else
        {
            var firstKey = 0;
            foreach (var loop in _loops)
            {
                AddPolygonContacts(loop, offset, firstKey, contacts);
                firstKey += 2 * loop.Length;
            }
        }
        return Sweep(contacts);
    }

    private void AddCircleContacts(HatchBound radiusSquared, HatchBound offset, int firstKey, List<Contact> contacts)
    {
        _limits.Work();
        var distance = offset - _center.H;
        var discriminant = radiusSquared - distance * distance;
        var sign = discriminant.Sign;
        if (sign < 0)
            return;
        if (sign == 0)
        {
            Add(contacts, new(firstKey, _center.T, false));
            return;
        }
        var root = discriminant.SquareRoot();
        Add(contacts, new(firstKey, _center.T - root, true));
        Add(contacts, new(firstKey + 1, _center.T + root, true));
    }

    private void AddPolygonContacts((HatchBound T, HatchBound H)[] loop, HatchBound offset, int firstKey, List<Contact> contacts)
    {
        var last = loop[^1];
        var lastHeight = last.H - offset;
        var lastSign = lastHeight.Sign;
        var lastKey = firstKey + 2 * (loop.Length - 1);
        for (var i = 0; i < loop.Length; i++)
        {
            _limits.Work(2);
            var next = loop[i];
            var height = next.H - offset;
            var sign = height.Sign;
            var key = firstKey + 2 * i;
            if (sign == 0)
                Add(contacts, new(key, next.T, false));
            if (lastSign == 0 && sign == 0)
            {
                var direction = last.T.High < next.T.Low ? 1 : last.T.Low > next.T.High ? -1 :
                    throw new ArithmeticException("An edge on the hatch line loses directional progress.");
                Add(contacts, new(lastKey, last.T, false, direction));
                Add(contacts, new(key, next.T, false, -direction));
            }
            else if ((lastSign > 0) != (sign > 0))
            {
                var crossing = lastSign == 0 ? new Contact(lastKey, last.T, true) :
                    sign == 0 ? new Contact(key, next.T, true) :
                    new Contact(lastKey + 1, last.T + (next.T - last.T) * (-lastHeight / (height - lastHeight)), true);
                Add(contacts, crossing);
            }
            (last, lastHeight, lastSign, lastKey) = (next, height, sign, key);
        }
    }

    private void Add(List<Contact> contacts, Contact contact)
    {
        _limits.Event();
        contacts.Add(contact);
    }

    private List<HatchSpan> Sweep(List<Contact> contacts)
    {
        // Bound the cost of contact ordering together with the region and expansion work.
        for (var i = 1; i < contacts.Count; i++)
        {
            var contact = contacts[i];
            var j = i;
            while (j > 0)
            {
                _limits.Work();
                var before = contacts[j - 1];
                if (before.At.Low < contact.At.Low || before.At.Low == contact.At.Low && before.Key <= contact.Key)
                    break;
                contacts[j--] = before;
            }
            contacts[j] = contact;
        }

        var spans = new List<HatchSpan>();
        var parity = false;
        var boundary = 0;
        HatchBound? previous = null;
        for (var i = 0; i < contacts.Count;)
        {
            var contact = contacts[i];
            if (previous is { } left)
            {
                if (left.High >= contact.At.Low)
                    throw new ArithmeticException("Distinct hatch contacts cannot be ordered.");
                if (parity && boundary == 0)
                    spans.Add(new(left, contact.At));
            }
            do
            {
                _limits.Work();
                var incident = contacts[i++];
                if (incident.At != contact.At)
                    throw new ArithmeticException("A shared hatch contact has inconsistent enclosures.");
                parity ^= incident.Toggle;
                boundary += incident.BoundaryDelta;
            }
            while (i < contacts.Count && contacts[i].Key == contact.Key);
            if (boundary < 0)
                throw new ArithmeticException("Hatch boundary contacts are unbalanced.");
            previous = contact.At;
        }
        if (parity || boundary != 0)
            throw new ArithmeticException("Hatch contacts do not enclose a finite span.");
        return spans;
    }
}
