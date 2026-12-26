// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCraft crates/feature-cell-grid/src/living_hinge/{plan,lattice,spans,near,rows}.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>How a living hinge handles cuts that reach a plate or pattern boundary.</summary>
public enum HingeClip
{
    /// <summary>Allow alternate rows to cut through clean plate edges.</summary>
    RunOut,
    /// <summary>Keep a solid border by shortening the cuts.</summary>
    Shorten,
    /// <summary>Retain only complete lattice slots.</summary>
    Whole,
}

/// <summary>How clipping affected a slot.</summary>
public enum HingeSlotKind
{
    /// <summary>The original center line survived intact.</summary>
    Whole,
    /// <summary>The center line was shortened or split.</summary>
    Shortened,
    /// <summary>The cut extends beyond one plate edge.</summary>
    RunOut,
}

/// <summary>Dimensions of a staggered living hinge in millimeters.</summary>
/// <param name="SlotLength">Length including the round tips.</param>
/// <param name="Bridge">Uncut material between adjacent tips on one row.</param>
/// <param name="RowSpacing">Distance between row center lines.</param>
/// <param name="SlotWidth">Diameter of each round tip.</param>
/// <param name="Margin">Minimum clearance from the pattern boundary.</param>
/// <param name="Clip">How to treat slots reaching an edge.</param>
public sealed record LivingHingeSpec(double SlotLength = 20, double Bridge = 3, double RowSpacing = 1.5,
    double SlotWidth = .2, double Margin = 0, HingeClip Clip = HingeClip.RunOut)
{
    internal double Radius => SlotWidth / 2;
    internal double Pitch => SlotLength + Bridge;
    internal double LeastMaterial => Math.Max(.001, Math.Min(Bridge / 2, RowSpacing - SlotWidth));
    internal double EdgeReach => Radius + Math.Max(LeastMaterial, Margin);

    internal void Check()
    {
        if (!(Valid(SlotLength) && Valid(Bridge) && Valid(RowSpacing) && Valid(SlotWidth) && Valid(Margin) &&
            SlotWidth >= .001 && Bridge >= .001 && SlotLength - SlotWidth >= .001 &&
            RowSpacing - SlotWidth >= .001 && Margin >= 0 && Enum.IsDefined(Clip)))
            throw new ArgumentException("Hinge dimensions must be finite within 10⁹ mm, with nonnegative margin and at least .001 mm of width, bridge, straight length and material between rows.");
        static bool Valid(double value) => Math.Abs(value) <= 1e9;
    }
}

/// <summary>A planned cut in the hinge frame, with U along the slots and V across the rows.</summary>
/// <param name="Row">Signed row number.</param>
/// <param name="Index">Signed lattice index in the row. Split pieces share this index.</param>
/// <param name="V">Row ordinate in millimeters.</param>
/// <param name="Start">Lower center-line coordinate in millimeters.</param>
/// <param name="End">Upper center-line coordinate in millimeters.</param>
/// <param name="Kind">How clipping affected this cut.</param>
/// <param name="Crossing">Plate boundary crossing in U for an open end.</param>
public readonly record struct LivingHingeSlot(long Row, long Index, double V, double Start, double End,
    HingeSlotKind Kind, double? Crossing)
{
    internal bool OpensLeft => Crossing is { } x && Math.Abs(x - Start) < Math.Abs(x - End);

    /// <summary>Gets the length of the center line in material in millimeters.</summary>
    public double CutLength => Crossing is { } x ? OpensLeft ? End - x : x - Start : End - Start;

    /// <summary>Builds the closed counterclockwise stadium in hinge coordinates, including any extension through an edge.</summary>
    /// <param name="slotWidth">Positive cutter width in millimeters.</param>
    /// <returns>Two straight sides and two semicircular ends, in cutting order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The width is nonpositive or nonfinite.</exception>
    public PlanarProfileRegion ToRegion(double slotWidth)
    {
        if (!(slotWidth > 0 && double.IsFinite(slotWidth)))
            throw new ArgumentOutOfRangeException(nameof(slotWidth));
        var r = slotWidth / 2;
        return new(new PlanarProfileLoop([
            new ProfileLine(new(Start, V - r), new(End, V - r)),
            new ProfileArc(new(End, V), r, -Math.PI / 2, Math.PI),
            new ProfileLine(new(End, V + r), new(Start, V + r)),
            new ProfileArc(new(Start, V), r, Math.PI / 2, Math.PI),
        ]), []);
    }
}

/// <summary>The ordered cuts and their in-material measurements in millimeters and square millimeters.</summary>
/// <param name="Slots">Cuts ordered by row and then by increasing start coordinate.</param>
/// <param name="Rows">Number of rows with usable cuts.</param>
/// <param name="LeftOut">Rejected placements and discarded fragments.</param>
/// <param name="BandWidth">Full field extent across the rows.</param>
/// <param name="CutLength">Total center-line length in material.</param>
/// <param name="OpenArea">Area including one cap for each run-out and two for other slots.</param>
/// <param name="OutlineLength">Length of the cut sides and retained round ends.</param>
public sealed record LivingHingePlan(ImmutableArray<LivingHingeSlot> Slots, int Rows, int LeftOut,
    double BandWidth, double CutLength, double OpenArea, double OutlineLength);

/// <summary>Plans staggered round-ended cuts over a planar plate.</summary>
public static class LivingHingePattern
{
    private const double OnEdge = 1e-4;
    private const double Chord = 1e-3;
    private const double Graze = 1e-9;
    private const int MaximumSlots = 100_000;

    /// <summary>Clips the slot lattice to material shared by the chosen field and plate.</summary>
    /// <param name="field">Closed planar boundaries in millimeters, using even-odd fill.</param>
    /// <param name="plate">Closed plate boundaries including any openings, also using even-odd fill.</param>
    /// <param name="spec">Pattern dimensions. Defaults are 20 mm slots, 3 mm bridges, 1.5 mm row spacing and .2 mm width.</param>
    /// <param name="angleRadians">Angle from sketch X to the slots, counterclockwise in radians.</param>
    /// <param name="anchor">Optional sketch point for the center of slot zero in row zero. Omit to center the band.</param>
    /// <param name="cancellationToken">Cancels row construction and slot placement.</param>
    /// <returns>The cuts in the rotated hinge frame. A valid band may contain no usable cuts.</returns>
    /// <exception cref="ArgumentException">The inputs are invalid or the field has no extent.</exception>
    /// <exception cref="InvalidOperationException">The lattice bound exceeds 100,000 slots.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static LivingHingePlan Plan(ReadOnlySpan<PlanarProfileLoop> field, ReadOnlySpan<PlanarProfileLoop> plate,
        LivingHingeSpec? spec = null, double angleRadians = 0, Point2d? anchor = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        spec ??= new();
        spec.Check();
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        var area = ReadEdges(field, angleRadians, cancellationToken);
        var material = ReadEdges(plate, angleRadians, cancellationToken);
        if (material.Length == 0)
            throw new ArgumentException("The plate has no edges.", nameof(plate));

        if (area.Length == 0)
            throw new ArgumentException("The hinge field has no edges.", nameof(field));
        var bounds = Bounds2d.Empty;
        foreach (var edge in area)
        {
            bounds = bounds.Include(edge.A).Include(edge.B);
            if (edge.Arc is { } arc)
                for (var i = 0; i < 4; i++)
                    if (Covers(arc, i * (Math.PI / 2)))
                        bounds = bounds.Include(arc.PointAtAngle(i * (Math.PI / 2)));
        }
        if (!(bounds.Width > 0 && bounds.Height > 0 && bounds.MaximumMagnitude <= 1e9))
            throw new ArgumentException("The hinge field must have area and fit within 10⁹ mm of the frame origin.", nameof(field));
        var center = anchor is { } point ? ToFrame(point, angleRadians) : bounds.Midpoint;
        if (!(center.OffsetFrom(default).MaximumMagnitude <= 1e9))
            throw new ArgumentOutOfRangeException(nameof(anchor));
        var lattice = new Lattice(spec, center, bounds, anchor.HasValue);
        var closed = area.Where(edge => !edge.LiesOn(material)).ToArray();
        return PlanRows(spec, lattice, area, material, closed, bounds.Height, cancellationToken);
    }

    /// <summary>Turns the sketch frame about its normal, keeping its origin fixed.</summary>
    /// <param name="sketch">The planar sketch frame.</param>
    /// <param name="angleRadians">Angle from sketch X towards sketch Y in radians.</param>
    /// <returns>The placement frame for the slot footprints.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The angle is nonfinite or the axes cannot be represented.</exception>
    public static Frame3d TurnFrame(Frame3d sketch, double angleRadians)
    {
        // cad-geom/src/plane_geom.rs::turned keeps the two authored axes in this order.
        var (sin, cos) = Math.SinCos(angleRadians);
        var x = sketch.XAxis.Scale(cos).Add(sketch.YAxis.Scale(sin));
        var y = sketch.YAxis.Scale(cos).Subtract(sketch.XAxis.Scale(sin));
        if (!Frame3d.TryReadOrthonormalAxes(sketch.Origin, x, y, out var frame))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        return frame;
    }

    private static Point2d ToFrame(Point2d point, double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return new(point.X * cos + point.Y * sin, point.Y * cos - point.X * sin);
    }

    private readonly record struct Lattice
    {
        private readonly Point2d _center;
        private readonly double _spacing;
        private readonly double _shift;
        private readonly double _pitch;
        private readonly double _halfLength;
        internal readonly long First;
        internal readonly long Last;

        internal Lattice(LivingHingeSpec spec, Point2d center, Bounds2d bounds, bool anchored)
        {
            var bound = (bounds.Height / spec.RowSpacing + 2) * (bounds.Width / spec.Pitch + 2);
            if (!(bound <= MaximumSlots))
                throw new InvalidOperationException($"The field reaches {(long)bound} lattice slots, exceeding the {MaximumSlots} allowed.");
            var fit = Math.Floor((bounds.Height - spec.SlotWidth - 2 * spec.Margin) / spec.RowSpacing);
            _shift = anchored || fit < 0 ? 0 : fit / 2;
            _center = center;
            _spacing = spec.RowSpacing;
            _pitch = spec.Pitch;
            _halfLength = (spec.SlotLength - spec.SlotWidth) / 2;
            First = (long)Math.Floor((bounds.Min.Y - center.Y) / _spacing + _shift) + 1;
            Last = (long)Math.Ceiling((bounds.Max.Y - center.Y) / _spacing + _shift) - 1;
        }

        internal double Height(long row) => _center.Y + _spacing * (row - _shift);

        internal double Center(long row, long index) => _center.X + _pitch * (index + (row - _shift) / 2);

        internal (double A, double B) Line(long row, long index)
        {
            var center = Center(row, index);
            return (center - _halfLength, center + _halfLength);
        }

        internal (long First, long Last) Meeting(long row, double lo, double hi)
        {
            var half = (row - _shift) / 2;
            return ((long)Math.Ceiling((lo - _center.X - _halfLength) / _pitch - half),
                (long)Math.Floor((hi - _center.X + _halfLength) / _pitch - half));
        }
    }

    private readonly record struct Edge(Point2d A, Point2d B, ProfileArc? Arc = null, bool ChordEdge = false, int Chain = 0)
    {
        internal Point2d Middle => Arc?.PointAtAngle(Arc.StartAngleRadians + Arc.SweepRadians / 2)
            ?? new((A.X + B.X) / 2, (A.Y + B.Y) / 2);

        internal bool LiesOn(Edge[] plate) =>
            Touches(plate, A) && Touches(plate, Middle) && Touches(plate, B);

        private static bool Touches(Edge[] plate, Point2d point) =>
            plate.Any(edge => edge.Distance(point) <= OnEdge);

        private double Distance(Point2d point)
        {
            if (Arc is { } arc)
            {
                var d = point.OffsetFrom(arc.Center);
                if (Covers(arc, Math.Atan2(d.Y, d.X)))
                    return Math.Abs(double.Hypot(d.X, d.Y) - arc.Radius);
                return Math.Min(double.Hypot(A.X - point.X, A.Y - point.Y), double.Hypot(B.X - point.X, B.Y - point.Y));
            }
            var direction = B.OffsetFrom(A);
            var offset = point.OffsetFrom(A);
            var u = direction.LengthSquared > 0 ? Math.Clamp(offset.Dot(direction) / direction.LengthSquared, 0, 1) : 0;
            return double.Hypot(offset.X - u * direction.X, offset.Y - u * direction.Y);
        }

        internal Vector2d Tangent(bool last)
        {
            if (Arc is { } arc)
            {
                var angle = last ? arc.StartAngleRadians + arc.SweepRadians : arc.StartAngleRadians;
                var sign = Math.CopySign(1, arc.SweepRadians);
                return new(-Math.Sin(angle) * sign, Math.Cos(angle) * sign);
            }
            var d = B.OffsetFrom(A);
            var length = double.Hypot(d.X, d.Y);
            return new(d.X / length, d.Y / length);
        }
    }

    private static bool Covers(ProfileArc arc, double angle)
    {
        var sweep = arc.SweepRadians;
        if (Math.Abs(sweep) >= Math.Tau)
            return true;
        var start = sweep >= 0 ? arc.StartAngleRadians : arc.StartAngleRadians + sweep;
        var delta = (angle - start) % Math.Tau;
        return (delta < 0 ? delta + Math.Tau : delta) <= Math.Abs(sweep);
    }

    private static Edge[] ReadEdges(ReadOnlySpan<PlanarProfileLoop> loops, double angle, CancellationToken token)
    {
        var result = new List<Edge>();
        var nextChain = 0;
        foreach (var loop in loops)
        {
            token.ThrowIfCancellationRequested();
            ArgumentNullException.ThrowIfNull(loop);
            var first = result.Count;
            foreach (var segment in loop.Segments)
            {
                switch (segment)
                {
                    case ProfileArc arc:
                        var turned = arc with { Center = ToFrame(arc.Center, angle), StartAngleRadians = arc.StartAngleRadians - angle };
                        result.Add(new(turned.Start, turned.End, turned));
                        break;
                    case ProfileLine line:
                        result.Add(new(ToFrame(line.Start, angle), ToFrame(line.End, angle)));
                        break;
                    default:
                        var points = CellGridFlattening.Flatten(segment, Chord);
                        for (var i = 1; i < points.Length; i++)
                            result.Add(new(ToFrame(points[i - 1], angle), ToFrame(points[i], angle), ChordEdge: true));
                        break;
                }
            }
            if (result.Count == first)
                continue;
            // Arc ends come from the angle formula. Snap their neighboring lines
            // before deciding which side of the half-open row owns a vertex.
            for (var i = first; i < result.Count; i++)
            {
                var edge = result[i];
                if (edge.Arc is null)
                    continue;
                var before = i == first ? result.Count - 1 : i - 1;
                var after = i + 1 == result.Count ? first : i + 1;
                if (result[before] is { Arc: null } previous && previous.B.DistanceTo(edge.A) <= OnEdge)
                    result[before] = previous with { B = edge.A };
                if (result[after] is { Arc: null } following && following.A.DistanceTo(edge.B) <= OnEdge)
                    result[after] = following with { A = edge.B };
            }
            var firstChain = nextChain;
            for (var i = first; i < result.Count; i++)
            {
                if (i > first && !Smooth(result[i - 1], result[i]))
                    nextChain++;
                result[i] = result[i] with { Chain = nextChain };
            }
            if (nextChain != firstChain && Smooth(result[^1], result[first]))
                for (var i = result.Count - 1; i >= first && result[i].Chain == nextChain; i--)
                    result[i] = result[i] with { Chain = firstChain };
            nextChain++;
        }
        return [.. result];

        static bool Smooth(Edge left, Edge right)
        {
            var a = left.Tangent(true);
            var b = right.Tangent(false);
            return Math.Abs(Math.Atan2(a.Cross(b), a.Dot(b))) <= 1e-6;
        }
    }

    private readonly record struct Crossing(double U, int Chain);

    private static Crossing[] Crossings(Edge[] edges, double v)
    {
        var cuts = new List<Crossing>();
        foreach (var edge in edges)
        {
            if (edge.Arc is not { } arc)
            {
                if (edge.A.Y > v != edge.B.Y > v)
                {
                    var t = (v - edge.A.Y) / (edge.B.Y - edge.A.Y);
                    cuts.Add(new(edge.A.X + t * (edge.B.X - edge.A.X), edge.Chain));
                }
                continue;
            }

            var end = arc.StartAngleRadians + Math.Clamp(arc.SweepRadians, -Math.Tau, Math.Tau);
            var lower = Math.Min(arc.StartAngleRadians, end);
            var upper = Math.Max(arc.StartAngleRadians, end);
            var n = Math.Ceiling((lower - Math.PI / 2) / Math.PI);
            var dy = v - arc.Center.Y;
            var dx = Math.Sqrt(Math.Max(0, arc.Radius * arc.Radius - dy * dy));
            for (var i = 0; i < 4; i++, n++)
            {
                var top = Math.PI / 2 + n * Math.PI;
                if (top >= upper)
                    break;
                if (top > lower)
                {
                    AddArcPiece(lower, top);
                    lower = top;
                }
            }
            AddArcPiece(lower, upper);

            void AddArcPiece(double a, double b)
            {
                if (arc.PointAtAngle(a).Y > v != arc.PointAtAngle(b).Y > v)
                    cuts.Add(new(arc.Center.X + Math.CopySign(1, Math.Cos((a + b) / 2)) * dx, edge.Chain));
            }
        }
        return [.. cuts.OrderBy(hit => hit.U)];
    }

    private readonly record struct End(double U, int? Chain = null)
    {
        internal bool Open => Chain.HasValue;
    }

    private readonly record struct RowSpan(End Lo, End Hi);

    private static List<RowSpan> IntersectRow(Edge[] area, Crossing[] material, double v)
    {
        var field = Crossings(area, v);
        var cuts = field.Concat(material).Select(c => c.U).Distinct().Order().ToArray();
        var spans = new List<RowSpan>();
        for (var i = 1; i < cuts.Length; i++)
        {
            var (lo, hi) = (cuts[i - 1], cuts[i]);
            var mid = (lo + hi) / 2;
            if (!Inside(field, mid) || !Inside(material, mid))
                continue;
            if (spans.Count != 0 && lo - spans[^1].Hi.U <= OnEdge)
                spans[^1] = spans[^1] with { Hi = new(hi) };
            else
                spans.Add(new(new(lo), new(hi)));
        }
        for (var i = 0; i < spans.Count; i++)
            spans[i] = new(Identify(spans[i].Lo), Identify(spans[i].Hi));
        return spans;

        static bool Inside(Crossing[] hits, double x) => hits.Count(c => c.U < x) % 2 == 1;

        End Identify(End position)
        {
            var best = double.PositiveInfinity;
            var result = position;
            foreach (var candidate in material)
            {
                var distance = Math.Abs(candidate.U - position.U);
                if (distance <= OnEdge && distance < best)
                {
                    result = new(candidate.U, candidate.Chain);
                    best = distance;
                }
            }
            return result;
        }
    }

    private readonly record struct Band(double Lo, double Hi)
    {
        internal bool Contains(double x) => Lo < x && x < Hi;
        internal bool Overlaps(Band other) => Lo < other.Hi && other.Lo < Hi;
    }

    private static List<Band> Merge(IEnumerable<Band> source)
    {
        var result = new List<Band>();
        foreach (var band in source.Where(b => b.Lo < b.Hi).OrderBy(b => b.Lo))
        {
            if (result.Count == 0 || band.Lo > result[^1].Hi)
                result.Add(band);
            else
                result[^1] = new(result[^1].Lo, Math.Max(result[^1].Hi, band.Hi));
        }
        return result;
    }

    private static void AddClearance(List<Band> bands, Edge edge, double v, double reach)
    {
        var lo = double.PositiveInfinity;
        var hi = double.NegativeInfinity;
        if (edge.Arc is { } arc)
        {
            AddArcBands(bands, arc, v, reach);
            AddDisc(edge.A);
            AddDisc(edge.B);
            return;
        }

        if (edge.ChordEdge)
            reach += Chord;
        AddDisc(edge.A);
        AddDisc(edge.B);
        var (dx, dy) = edge.B.OffsetFrom(edge.A);
        var length = double.Hypot(dx, dy);
        if (length > 0)
        {
            // The horizontal section of the edge capsule is the hull of the
            // rectangle's section and the two end discs.
            var nx = -dy / length * reach;
            var ny = dx / length * reach;
            Span<Point2d> corners = [new(nx, ny), new(dx + nx, dy + ny), new(dx - nx, dy - ny), new(-nx, -ny)];
            var offset = v - edge.A.Y;
            for (var i = 0; i < corners.Length; i++)
            {
                var a = corners[i];
                var b = corners[(i + 1) % corners.Length];
                var y0 = a.Y - offset;
                var y1 = b.Y - offset;
                if (y0 == y1)
                {
                    if (y0 == 0)
                        Include(edge.A.X + Math.Min(a.X, b.X), edge.A.X + Math.Max(a.X, b.X));
                }
                else if ((y0 <= 0) != (y1 <= 0) || y0 == 0 || y1 == 0)
                {
                    var x = edge.A.X + (a.X + (b.X - a.X) * (y0 / (y0 - y1)));
                    Include(x, x);
                }
            }
        }
        if (lo < hi)
            bands.Add(new(lo, hi));

        void Include(double left, double right)
        {
            lo = Math.Min(lo, left);
            hi = Math.Max(hi, right);
        }

        void AddDisc(Point2d at)
        {
            var distance = Math.Abs(at.Y - v);
            if (distance >= reach)
                return;
            var half = Math.Sqrt((reach - distance) * (reach + distance));
            if (edge.Arc is null)
                Include(at.X - half, at.X + half);
            else
                bands.Add(new(at.X - half, at.X + half));
        }
    }

    private static void AddArcBands(List<Band> bands, ProfileArc arc, double v, double reach)
    {
        var dy = v - arc.Center.Y;
        var distance = Math.Abs(dy);
        var outer = arc.Radius + reach;
        if (distance >= outer)
            return;
        // Split the annulus at rays through the arc ends and at the vertical axis.
        // The angular test is constant in each resulting interval.
        var cuts = new List<double> { 0 };
        foreach (var angle in new[] { arc.StartAngleRadians, arc.StartAngleRadians + arc.SweepRadians })
        {
            var (sin, cos) = Math.SinCos(angle);
            if (sin != 0 && dy / sin > 0)
                cuts.Add(dy * cos / sin);
        }
        var extent = Math.Sqrt((outer - distance) * (outer + distance));
        var inner = arc.Radius - reach;
        if (inner > 0 && distance < inner)
        {
            var gap = Math.Sqrt((inner - distance) * (inner + distance));
            Add(-extent, -gap);
            Add(gap, extent);
        }
        else
            Add(-extent, extent);

        void Add(double left, double right)
        {
            var from = left;
            foreach (var to in cuts.Where(x => left < x && x < right).Order().Append(right))
            {
                if (from < to && Covers(arc, Math.Atan2(dy, (from + to) / 2)))
                    bands.Add(new(arc.Center.X + from, arc.Center.X + to));
                from = to;
            }
        }
    }

    private sealed record RowData(long Number, double V, List<RowSpan> Spans, List<Band> Zone);

    private static RowData PrepareRow(long row, double v, LivingHingeSpec spec, Edge[] field, Edge[] plate, Edge[] closed)
    {
        var hits = Crossings(plate, v);
        var spans = IntersectRow(field, hits, v);
        var border = new List<Band>();
        foreach (var edge in closed)
            AddClearance(border, edge, v, spec.Radius + spec.Margin);
        var occupied = new List<(int Chain, Band Range)>();
        var adjacent = new List<Band>();
        foreach (var edge in plate)
        {
            adjacent.Clear();
            AddClearance(adjacent, edge, v, spec.EdgeReach);
            foreach (var interval in adjacent)
                if (interval.Lo < interval.Hi)
                    occupied.Add((edge.Chain, interval));
        }
        for (var i = 0; i < spans.Count; i++)
            spans[i] = new(Clean(spans[i].Lo, true), Clean(spans[i].Hi, false));
        return new(row, v, spans, Merge(border.Concat(occupied.Select(pair => pair.Range))));

        End Clean(End end, bool airBelow)
        {
            if (end.Chain is not { } chain)
                return end;
            var own = Merge(occupied.Where(b => b.Chain == chain).Select(b => b.Range));
            var component = own.FirstOrDefault(range => range.Contains(end.U));
            var inward = airBelow ? component.Hi - end.U : end.U - component.Lo;
            if (!component.Contains(end.U) || inward > spec.EdgeReach / Math.Sin(Math.PI / 3) + Graze ||
                hits.Any(hit => Math.Abs(hit.U - end.U) > OnEdge && component.Contains(hit.U)) ||
                occupied.Any(b => b.Chain != chain && component.Overlaps(b.Range)) ||
                border.Any(component.Overlaps))
                return new(end.U);
            return end;
        }
    }

    private enum Side { Low, High, Through }
    private readonly record struct Claim(int Span, Side Side, double Distance);

    // Select one crossing per lattice slot. A pair of claims across a hole
    // takes precedence over a single run-out. Equal distances keep input order.
    private static Dictionary<long, Claim> Claims(Lattice lattice, RowData row, List<RowSpan> before, List<RowSpan> after)
    {
        var all = new Dictionary<long, List<Claim>>();
        var k = row.Number;
        for (var i = 0; i < row.Spans.Count; i++)
        {
            var span = row.Spans[i];
            var (first, last) = lattice.Meeting(k, span.Lo.U, span.Hi.U);
            var left = RunsOut(span.Lo, true);
            var right = RunsOut(span.Hi, false);
            if (!left && !right)
                continue;
            for (var j = first; j <= last; j++)
            {
                var (a, b) = lattice.Line(k, j);
                var center = lattice.Center(k, j);
                if (left && a <= span.Lo.U && span.Lo.U <= b)
                    Add(j, new(i, Side.Low, Math.Abs(center - span.Lo.U)));
                if (right && a <= span.Hi.U && span.Hi.U <= b)
                    Add(j, new(i, Side.High, Math.Abs(center - span.Hi.U)));
            }
        }
        var winners = new Dictionary<long, Claim>();
        foreach (var (index, candidates) in all)
        {
            Claim? hole = null;
            foreach (var a in candidates)
            {
                if (a.Side != Side.High)
                    continue;
                var opposite = candidates.FindIndex(b => b.Side == Side.Low && b.Span == a.Span + 1);
                if (opposite < 0)
                    continue;
                var distance = Math.Min(a.Distance, candidates[opposite].Distance);
                if (hole is null || distance < hole.Value.Distance)
                    hole = new(a.Span, Side.Through, distance);
            }
            winners.Add(index, hole ?? candidates.MinBy(c => c.Distance));
        }
        return winners;

        void Add(long index, Claim claim)
        {
            if (!all.TryGetValue(index, out var claims))
                all[index] = claims = [];
            claims.Add(claim);
        }

        double Delta(long at, double u)
        {
            var (first, last) = lattice.Meeting(at, u, u);
            var nearest = double.PositiveInfinity;
            for (var j = first; j <= last; j++)
                nearest = Math.Min(nearest, Math.Abs(lattice.Center(at, j) - u));
            return nearest;
        }

        bool RunsOut(End end, bool low)
        {
            if (!end.Open)
                return false;
            var own = Delta(k, end.U);
            return double.IsFinite(own) && Beats(k - 1, before) && Beats(k + 1, after);

            bool Beats(long neighbour, List<RowSpan> spans)
            {
                var offset = double.PositiveInfinity;
                var delta = double.PositiveInfinity;
                foreach (var span in spans)
                {
                    var next = low ? span.Lo : span.Hi;
                    if (!next.Open || next.Chain != end.Chain || Math.Abs(next.U - end.U) >= offset)
                        continue;
                    offset = Math.Abs(next.U - end.U);
                    delta = Delta(neighbour, next.U);
                }
                return own < delta || own == delta && k % 2 == 0;
            }
        }
    }

    private static LivingHingePlan PlanRows(LivingHingeSpec spec, Lattice lattice, Edge[] area,
        Edge[] plate, Edge[] closed, double band, CancellationToken token)
    {
        var slots = ImmutableArray.CreateBuilder<LivingHingeSlot>();
        var rows = 0;
        var leftOut = 0;
        var last = lattice.Last;
        var previous = new List<RowSpan>();
        RowData? next = null;
        for (var k = lattice.First; k <= last; k++)
        {
            token.ThrowIfCancellationRequested();
            var row = next ?? Read(k);
            next = k < last ? Read(k + 1) : null;
            Dictionary<long, Claim> claims = spec.Clip == HingeClip.RunOut ? Claims(lattice, row, previous, next?.Spans ?? []) : [];
            previous = row.Spans;
            var pieces = new List<LivingHingeSlot>();
            for (var i = 0; i < row.Spans.Count; i++)
            {
                var span = row.Spans[i];
                var (firstIndex, lastIndex) = lattice.Meeting(k, span.Lo.U, span.Hi.U);
                for (var j = firstIndex; j <= lastIndex; j++)
                {
                    token.ThrowIfCancellationRequested();
                    Claim? owner = claims.TryGetValue(j, out var assigned) ? assigned : null;
                    if (owner is { Side: Side.Through } hole && hole.Span + 1 == i)
                        continue;
                    var through = owner is { Side: Side.Through } merge && merge.Span == i;
                    var chosen = through ? new RowSpan(span.Lo, row.Spans[i + 1].Hi) : span;
                    var cut = Clip(spec, lattice, k, j, chosen, owner?.Span == i ? owner.Value.Side : null);
                    var count = pieces.Count;
                    if (cut is { } slot)
                        SplitAtClearance(slot, row.Zone, through ? span.Hi.U : slot.Crossing,
                            through ? row.Spans[i + 1].Lo.U : null, pieces);
                    if (pieces.Count == count)
                        leftOut++;
                }
            }
            var sorted = pieces.OrderBy(piece => piece.Start).ToArray();
            SeparateTips(spec, sorted);
            var startCount = slots.Count;
            foreach (var piece in sorted)
            {
                var inside = piece.CutLength + (piece.Crossing.HasValue ? spec.Radius : spec.SlotWidth);
                if (piece.End < piece.Start || spec.Clip == HingeClip.Whole && piece.Kind != HingeSlotKind.Whole ||
                    inside < Math.Min(spec.Bridge, spec.SlotLength) - Graze)
                    leftOut++;
                else
                    slots.Add(piece);
            }
            if (slots.Count > startCount)
                rows++;
        }
        var length = slots.Sum(s => s.CutLength);
        var halfCaps = slots.Count(slot => slot.Kind == HingeSlotKind.RunOut);
        var caps = slots.Count - halfCaps;
        var areaRemoved = length * spec.SlotWidth + Math.PI * spec.Radius * spec.Radius * (caps + halfCaps / 2d);
        var outline = 2 * length + Math.PI * spec.Radius * (2d * caps + halfCaps);
        return new(slots.ToImmutable(), rows, leftOut, band, length, areaRemoved, outline);

        RowData Read(long row) => PrepareRow(row, lattice.Height(row), spec, area, plate, closed);
    }

    private static LivingHingeSlot? Clip(LivingHingeSpec spec, Lattice lattice, long row, long index, RowSpan span, Side? side)
    {
        var (a, b) = lattice.Line(row, index);
        var lo = span.Lo.U + (span.Lo.Open ? spec.EdgeReach : spec.Radius + spec.Margin);
        var hi = span.Hi.U - (span.Hi.Open ? spec.EdgeReach : spec.Radius + spec.Margin);
        var start = side == Side.Low ? span.Lo.U - spec.EdgeReach : a < lo - Graze ? lo : a;
        var end = side == Side.High ? span.Hi.U + spec.EdgeReach : b > hi + Graze ? hi : b;
        if (end < start)
            return null;
        double? crossing = side switch { Side.Low => span.Lo.U, Side.High => span.Hi.U, _ => null };
        var kind = crossing.HasValue ? HingeSlotKind.RunOut :
            start != a || end != b ? HingeSlotKind.Shortened : HingeSlotKind.Whole;
        return new(row, index, lattice.Height(row), start, end, kind, crossing);
    }

    private static void SplitAtClearance(LivingHingeSlot slot, List<Band> zone, double? own, double? second,
        List<LivingHingeSlot> output)
    {
        var from = slot.Start;
        foreach (var band in zone)
        {
            if (own is { } a && band.Contains(a) || second is { } b && band.Contains(b))
                continue;
            if (band.Hi - Graze <= from || band.Hi <= band.Lo + 2 * Graze)
                continue;
            if (band.Lo + Graze >= slot.End)
                break;
            if (band.Lo + Graze > from)
                Add(from, Math.Min(band.Lo, slot.End));
            from = Math.Max(from, band.Hi);
        }
        if (from <= slot.End)
            Add(from, slot.End);

        void Add(double start, double end)
        {
            var same = Math.Abs(start - slot.Start) <= Graze && Math.Abs(end - slot.End) <= Graze;
            double? crossing = slot.Crossing is { } x && start <= x && x <= end ? x : null;
            var kind = crossing.HasValue ? HingeSlotKind.RunOut : same ? slot.Kind : HingeSlotKind.Shortened;
            output.Add(slot with { Start = start, End = end, Crossing = crossing, Kind = kind });
        }
    }

    private static void SeparateTips(LivingHingeSpec spec, LivingHingeSlot[] pieces)
    {
        for (var i = 1; i < pieces.Length; i++)
        {
            var left = pieces[i - 1];
            var right = pieces[i];
            if (left.Crossing.HasValue && !left.OpensLeft || right.OpensLeft)
                continue;
            var shortage = spec.LeastMaterial - (right.Start - left.End - spec.SlotWidth);
            if (shortage <= Graze)
                continue;
            pieces[i - 1] = left with { End = left.End - shortage / 2, Kind = Trim(left.Kind) };
            pieces[i] = right with { Start = right.Start + shortage / 2, Kind = Trim(right.Kind) };
        }

        static HingeSlotKind Trim(HingeSlotKind kind) => kind == HingeSlotKind.Whole ? HingeSlotKind.Shortened : kind;
    }

    /// <summary>Tests whether the field and plate share material wider and taller than .0001 mm.</summary>
    /// <param name="field">Field loops with even-odd fill.</param>
    /// <param name="plate">Plate loops with even-odd fill.</param>
    /// <param name="cancellationToken">Cancels the boundary and row searches.</param>
    /// <returns>True for a material overlap. Touches and curves outside the chording budget return false.</returns>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool MeetsPlate(ReadOnlySpan<PlanarProfileLoop> field, ReadOnlySpan<PlanarProfileLoop> plate,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        Edge[] a, b;
        try
        {
            a = ReadEdges(field, 0, cancellationToken);
            b = ReadEdges(plate, 0, cancellationToken);
        }
        catch (ArgumentException)
        {
            return false;
        }
        var levels = new SortedSet<double>();
        foreach (var edge in a.Concat(b))
        {
            levels.Add(edge.A.Y);
            levels.Add(edge.B.Y);
            if (edge.Arc is not { } arc)
                continue;
            if (Covers(arc, Math.PI / 2))
                levels.Add(arc.Center.Y + arc.Radius);
            if (Covers(arc, -Math.PI / 2))
                levels.Add(arc.Center.Y - arc.Radius);
        }
        foreach (var first in a)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var second in b)
                AddLevels(first, second, levels);
        }
        double? previous = null;
        foreach (var top in levels.Where(double.IsFinite))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (previous is { } bottom && top - bottom > OnEdge)
            {
                var mid = (bottom + top) / 2;
                if (IntersectRow(a, Crossings(b, mid), mid).Any(span => span.Hi.U - span.Lo.U > OnEdge))
                    return true;
            }
            previous = top;
        }
        return false;
    }

    // Only the supporting lines and circles are needed here. Their extra
    // intersections subdivide the bands without changing the inside test.
    private static void AddLevels(Edge a, Edge b, SortedSet<double> levels)
    {
        if (a.Arc is { } first && b.Arc is { } second)
        {
            var delta = second.Center.OffsetFrom(first.Center);
            var square = delta.LengthSquared;
            if (square <= Graze)
                return;
            var k = (first.Radius * first.Radius - second.Radius * second.Radius + square) / (2 * square);
            var middle = first.Center.Along(delta, k);
            AddCircle(middle, new(middle.X - delta.Y, middle.Y + delta.X), first);
        }
        else if (a.Arc is { } left)
            AddCircle(b.A, b.B, left);
        else if (b.Arc is { } right)
            AddCircle(a.A, a.B, right);
        else
        {
            var r = a.B.OffsetFrom(a.A);
            var s = b.B.OffsetFrom(b.A);
            var denominator = r.Cross(s);
            if (Math.Abs(denominator) > Graze)
            {
                var t = b.A.OffsetFrom(a.A).Cross(s) / denominator;
                levels.Add(a.A.Y + t * r.Y);
            }
        }

        void AddCircle(Point2d from, Point2d to, ProfileArc circle)
        {
            var d = to.OffsetFrom(from);
            var f = from.OffsetFrom(circle.Center);
            var qa = d.LengthSquared;
            if (qa <= 0)
                return;
            var qb = 2 * f.Dot(d);
            var qc = f.LengthSquared - circle.Radius * circle.Radius;
            var discriminant = qb * qb - 4 * qa * qc;
            if (discriminant < 0)
                return;
            var root = Math.Sqrt(discriminant);
            levels.Add(from.Y + (-qb - root) / (2 * qa) * d.Y);
            levels.Add(from.Y + (-qb + root) / (2 * qa) * d.Y);
        }
    }
}
