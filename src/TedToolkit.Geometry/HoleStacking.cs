// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the layout and comparison limits in solidcore/src/eval/hole_stacks.rs.

using System.Collections.Immutable;
using System.Numerics;

namespace TedToolkit.Geometry;

/// <summary>The transverse shape of an obround slot.</summary>
/// <param name="Length">The overall end-to-end length.</param>
/// <param name="Along">The unit direction along its length, perpendicular to the bore axis.</param>
public readonly record struct HoleStackSlot(double Length, Vector3d Along);

/// <summary>A round bore or obround slot and the extent of its wall.</summary>
/// <param name="Point">A reference point on the axis, at the midpoint across a slot.</param>
/// <param name="Axis">The unit axis in either direction.</param>
/// <param name="Diameter">The bore diameter or slot width.</param>
/// <param name="AxialSpan">The wall's signed range along the axis from the reference point.</param>
/// <param name="Slot">The obround shape, when present.</param>
public readonly record struct HoleStackBore(Point3d Point, Vector3d Axis, double Diameter, ParameterInterval AxialSpan,
    HoleStackSlot? Slot = null);

/// <summary>The tolerances for arranging bores across bodies.</summary>
/// <param name="TouchingTolerance">The largest gap between adjacent axial layers.</param>
/// <param name="AxisTolerance">The largest transverse offset allowed along one bolt line.</param>
public readonly record struct HoleStackTolerances(double TouchingTolerance, double AxisTolerance);

/// <summary>A continuous layer of one body along the stack.</summary>
/// <param name="Body">The original body index.</param>
/// <param name="Bore">The index of the narrowest bore in the body's input list.</param>
/// <param name="Diameter">The smallest opening diameter or width.</param>
/// <param name="AxialSpan">The layer's extent measured from the start of the stack.</param>
/// <param name="Slot">The slot shape of the narrowest bore, when present.</param>
public readonly record struct HoleStackLayer(int Body, int Bore, double Diameter, ParameterInterval AxialSpan, HoleStackSlot? Slot);

/// <summary>A line through bores in at least two touching bodies.</summary>
/// <param name="Axis">The canonical unit direction, with its largest component negative.</param>
/// <param name="Start">The measured start of the first layer.</param>
/// <param name="End">The measured end of the last layer.</param>
/// <param name="Grip">The length along the axis from start to end.</param>
/// <param name="Layers">The layers in traversal order.</param>
public sealed record HoleStack(Vector3d Axis, Point3d Start, Point3d End, double Grip, ImmutableArray<HoleStackLayer> Layers);

/// <summary>A bore outside the identified stacks, measured in the canonical direction.</summary>
/// <param name="Body">The original body index.</param>
/// <param name="Entry">The start of the bore.</param>
/// <param name="Axis">The unit direction from the entry toward the other end.</param>
/// <param name="Diameter">The bore diameter or slot width.</param>
/// <param name="Depth">The axial length of the bore wall.</param>
/// <param name="Slot">The obround shape, when present.</param>
public readonly record struct UnstackedBore(int Body, Point3d Entry, Vector3d Axis, double Diameter, double Depth, HoleStackSlot? Slot);

/// <summary>The stacks in lexicographic start order and the remaining bores in input order.</summary>
public sealed record HoleStackResult(ImmutableArray<HoleStack> Stacks, ImmutableArray<UnstackedBore> Unstacked);

/// <summary>Arranges round and obround bores into axial stacks.</summary>
public static class HoleStacking
{
    private const double Parallel = 1 - 1e-5;
    private const int MaximumComparisons = 4_000_000;
    private static readonly IComparer<double> CoordinateOrder = new TotalOrderIeee754Comparer<double>();

    /// <summary>Finds every stack of aligned bores and reports the remaining bores separately.</summary>
    /// <param name="bodies">The input bores grouped by their body index. Axes and slot directions must be unit vectors.</param>
    /// <param name="tolerances">The axial gap and transverse offset limits.</param>
    /// <param name="cancellationToken">Cancels the arrangement while it is running.</param>
    /// <returns>All stacks and bores outside the stacks.</returns>
    /// <remarks>Contiguous bores of the same body form one layer using its narrowest cross section.</remarks>
    /// <exception cref="ArgumentNullException">The body list is null.</exception>
    /// <exception cref="InvalidOperationException">The arrangement exceeded its comparison limit.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static HoleStackResult Arrange(IReadOnlyList<ImmutableArray<HoleStackBore>> bodies, HoleStackTolerances tolerances,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(bodies);
        cancellationToken.ThrowIfCancellationRequested();
        List<LocatedBore> bores = [];
        for (var b = 0; b < bodies.Count; b++)
        {
            var source = bodies[b];
            if (source.IsDefaultOrEmpty)
                continue;
            for (var i = 0; i < source.Length; i++)
                bores.Add(new(b, i, source[i]));
        }
        return new Arrangement([.. bores], tolerances, cancellationToken).Run();
    }

    private sealed class Arrangement(LocatedBore[] bores, HoleStackTolerances tolerances, CancellationToken cancellation)
    {
        private readonly int[] _parents = Enumerable.Range(0, bores.Length).ToArray();
        private int _comparisons;

        internal HoleStackResult Run()
        {
            List<int> rounds = [];
            List<int> slots = [];
            for (var i = 0; i < bores.Length; i++)
                (bores[i].Shape.Slot.HasValue ? slots : rounds).Add(i);

            JoinRoundLines(rounds);
            List<BoreLine> lines = [];
            var threaded = new bool[bores.Length];
            foreach (var members in Groups(rounds))
            {
                var first = bores[members[0]].Shape;
                var axis = Canonical(first.Axis);
                foreach (var id in slots)
                {
                    PayComparison();
                    var slot = bores[id].Shape;
                    if (!AreParallel(slot.Axis, axis) || !(Offset(first.Point, axis, slot) <= tolerances.AxisTolerance))
                        continue;
                    var span = Extent(slot, first.Point, axis);
                    if (!members.Any(m =>
                        {
                            var member = Extent(bores[m].Shape, first.Point, axis);
                            return member.Min <= span.Max + tolerances.TouchingTolerance &&
                                span.Min <= member.Max + tolerances.TouchingTolerance;
                        }))
                        continue;
                    members.Add(id);
                    threaded[id] = true;
                }
                lines.Add(new(first.Point, axis, members));
            }

            var free = slots.Where(id => !threaded[id]).ToArray();
            for (var i = 0; i < free.Length; i++)
                for (var j = i + 1; j < free.Length; j++)
                {
                    PayComparison();
                    if (SameSlotLine(bores[free[i]].Shape, bores[free[j]].Shape, tolerances.AxisTolerance))
                        Join(free[i], free[j]);
                }
            foreach (var members in Groups(free))
                AddSlotLines(members, lines);

            List<HoleStack> stacks = [];
            var inStack = new bool[bores.Length];
            foreach (var line in lines)
            {
                cancellation.ThrowIfCancellationRequested();
                AddStacks(line, inStack, stacks);
            }

            var unstacked = ImmutableArray.CreateBuilder<UnstackedBore>();
            for (var i = 0; i < bores.Length; i++)
            {
                if (inStack[i])
                    continue;
                var (body, _, bore) = bores[i];
                var axis = Canonical(bore.Axis);
                var start = axis.Dot(bore.Axis) >= 0 ? bore.AxialSpan.Min : -bore.AxialSpan.Max;
                unstacked.Add(new(body, bore.Point.Along(axis, start), axis, bore.Diameter,
                    bore.AxialSpan.Max - bore.AxialSpan.Min, bore.Slot));
            }
            return new([.. stacks.OrderBy(s => s.Start.X, CoordinateOrder).ThenBy(s => s.Start.Y, CoordinateOrder)
                .ThenBy(s => s.Start.Z, CoordinateOrder)], unstacked.ToImmutable());
        }

        private void JoinRoundLines(List<int> rounds)
        {
            var cellSize = double.IsNaN(tolerances.AxisTolerance) ? 1e-9 : Math.Max(1e-9, tolerances.AxisTolerance);
            var cells = new Dictionary<(long X, long Y, long Z), List<int>>();
            foreach (var id in rounds)
            {
                var bore = bores[id].Shape;
                var foot = Flatten(bore.Point.OffsetFrom(default), bore.Axis);
                if (!foot.IsFinite)
                    continue;
                var cell = (Bucket(foot.X / cellSize), Bucket(foot.Y / cellSize), Bucket(foot.Z / cellSize));
                if (!cells.TryGetValue(cell, out var items))
                    cells.Add(cell, items = []);
                items.Add(id);
            }
            foreach (var (cell, members) in cells)
            {
                cancellation.ThrowIfCancellationRequested();
                for (var dx = -1; dx <= 1; dx++)
                    for (var dy = -1; dy <= 1; dy++)
                        for (var dz = -1; dz <= 1; dz++)
                        {
                            if (!CanShift(cell.X, dx) || !CanShift(cell.Y, dy) || !CanShift(cell.Z, dz) ||
                                !cells.TryGetValue((cell.X + dx, cell.Y + dy, cell.Z + dz), out var others))
                                continue;
                            foreach (var i in members)
                                foreach (var j in others)
                                {
                                    if (i >= j)
                                        continue;
                                    PayComparison();
                                    var (a, b) = (bores[i].Shape, bores[j].Shape);
                                    if (AreParallel(a.Axis, b.Axis) && AxisSeparation(a, b) <= tolerances.AxisTolerance)
                                        Join(i, j);
                                }
                        }
            }

            static long Bucket(double x) => long.CreateSaturating(Math.Floor(x));
            static bool CanShift(long x, int step) => step switch { -1 => x > long.MinValue, 1 => x < long.MaxValue, _ => true };
        }

        private void AddSlotLines(List<int> members, List<BoreLine> lines)
        {
            var first = bores[members[0]].Shape;
            var axis = Canonical(first.Axis);
            var direction = first.Slot!.Value.Along;
            var spans = members.Select(id => (Center: bores[id].Shape.Point.OffsetFrom(first.Point).Dot(direction),
                Half: SlotHalf(bores[id].Shape, bores[id].Shape.Slot!.Value), Id: id)).OrderBy(x => x.Center, CoordinateOrder).ThenBy(x => x.Id);
            List<int> run = [];
            var lo = double.NegativeInfinity;
            var hi = double.PositiveInfinity;
            foreach (var (center, half, id) in spans)
            {
                if (Math.Max(lo, center - half) > Math.Min(hi, center + half) && run.Count > 0)
                {
                    AddLine();
                    (run, lo, hi) = ([], double.NegativeInfinity, double.PositiveInfinity);
                }
                run.Add(id);
                lo = Math.Max(lo, center - half);
                hi = Math.Min(hi, center + half);
            }
            if (run.Count > 0)
                AddLine();

            void AddLine() => lines.Add(new(first.Point.Along(direction, lo / 2 + hi / 2), axis, run));
        }

        private void AddStacks(BoreLine line, bool[] inStack, List<HoleStack> stacks)
        {
            var pieces = line.Members.Select(id => (Span: Extent(bores[id].Shape, line.Point, line.Axis), Id: id))
                .OrderBy(p => p.Span.Min, CoordinateOrder).ThenBy(p => p.Span.Max, CoordinateOrder).ToArray();
            var start = 0;
            var reach = double.NegativeInfinity;
            for (var i = 0; i < pieces.Length; i++)
            {
                var (span, _) = pieces[i];
                if (i > start && !(span.Min <= reach + tolerances.TouchingTolerance))
                {
                    WriteRun(start, i, reach);
                    start = i;
                    reach = span.Max;
                }
                else
                    reach = Math.Max(reach, span.Max);
            }
            if (pieces.Length > start)
                WriteRun(start, pieces.Length, reach);

            void WriteRun(int first, int stop, double lastLevel)
            {
                var body = bores[pieces[first].Id].Body;
                var isStack = false;
                for (var i = first + 1; i < stop; i++)
                    isStack |= bores[pieces[i].Id].Body != body;
                if (!isStack)
                    return;

                var startLevel = pieces[first].Span.Min;
                var layers = ImmutableArray.CreateBuilder<HoleStackLayer>();
                for (var i = first; i < stop; i++)
                {
                    var (span, id) = pieces[i];
                    var item = bores[id];
                    var layer = new HoleStackLayer(item.Body, item.Index, item.Shape.Diameter,
                        new(span.Min - startLevel, span.Max - startLevel), item.Shape.Slot);
                    inStack[id] = true;
                    if (layers.Count > 0 && layers[^1].Body == layer.Body)
                    {
                        var previous = layers[^1];
                        var extent = new ParameterInterval(previous.AxialSpan.Min, Math.Max(previous.AxialSpan.Max, layer.AxialSpan.Max));
                        layers[^1] = (layer.Diameter < previous.Diameter ? layer : previous) with { AxialSpan = extent };
                    }
                    else
                        layers.Add(layer);
                }
                stacks.Add(new(line.Axis, line.Point.Along(line.Axis, startLevel), line.Point.Along(line.Axis, lastLevel),
                    lastLevel - startLevel, layers.ToImmutable()));
            }
        }

        private void PayComparison()
        {
            if (++_comparisons > MaximumComparisons)
                throw new InvalidOperationException("Too many nearly coaxial holes for one hole stack query.");
            if ((_comparisons & 1023) == 0)
                cancellation.ThrowIfCancellationRequested();
        }

        private int Find(int id)
        {
            while (_parents[id] != id)
            {
                _parents[id] = _parents[_parents[id]];
                id = _parents[id];
            }
            return id;
        }

        private void Join(int a, int b)
        {
            var (ra, rb) = (Find(a), Find(b));
            _parents[Math.Max(ra, rb)] = Math.Min(ra, rb);
        }

        private IEnumerable<List<int>> Groups(IEnumerable<int> source)
        {
            var groups = new SortedDictionary<int, List<int>>();
            foreach (var id in source)
            {
                var root = Find(id);
                if (!groups.TryGetValue(root, out var members))
                    groups.Add(root, members = []);
                members.Add(id);
            }
            return groups.Values;
        }
    }

    private static bool SameSlotLine(HoleStackBore a, HoleStackBore b, double tolerance)
    {
        var sa = a.Slot!.Value;
        var sb = b.Slot!.Value;
        if (!AreParallel(a.Axis, b.Axis) || Math.Abs(sa.Along.Dot(sb.Along)) < 1 - 1e-4)
            return false;
        var flat = Flatten(b.Point.OffsetFrom(a.Point), a.Axis);
        var along = flat.Dot(sa.Along);
        return flat.Subtract(sa.Along.Scale(along)).Length <= tolerance && Math.Abs(along) <= SlotHalf(a, sa) + SlotHalf(b, sb) + tolerance;
    }

    private static double AxisSeparation(HoleStackBore a, HoleStackBore b)
    {
        var other = Extent(b, a.Point, a.Axis);
        return Math.Max(Math.Max(At(a.AxialSpan.Min), At(a.AxialSpan.Max)), Math.Max(At(other.Min), At(other.Max)));

        double At(double t) => Flatten(a.Point.Along(a.Axis, t).OffsetFrom(b.Point), b.Axis).Length;
    }

    private static double Offset(Point3d origin, Vector3d axis, HoleStackBore bore)
    {
        var flat = Flatten(bore.Point.OffsetFrom(origin), axis);
        if (bore.Slot is not { } slot)
            return flat.Length;
        var half = SlotHalf(bore, slot);
        return flat.Subtract(slot.Along.Scale(Math.Clamp(flat.Dot(slot.Along), -half, half))).Length;
    }

    private static double SlotHalf(HoleStackBore bore, HoleStackSlot slot) => Math.Max(0, (slot.Length - bore.Diameter) / 2);

    private static (double Min, double Max) Extent(HoleStackBore bore, Point3d origin, Vector3d axis)
    {
        var station = bore.Point.OffsetFrom(origin).Dot(axis);
        var sense = bore.Axis.Dot(axis);
        return sense >= 0 ? (station + bore.AxialSpan.Min * sense, station + bore.AxialSpan.Max * sense)
            : (station + bore.AxialSpan.Max * sense, station + bore.AxialSpan.Min * sense);
    }

    private static Vector3d Canonical(Vector3d axis)
    {
        var absolute = (X: Math.Abs(axis.X), Y: Math.Abs(axis.Y), Z: Math.Abs(axis.Z));
        var largest = absolute.X >= absolute.Y && absolute.X >= absolute.Z ? axis.X : absolute.Y >= absolute.Z ? axis.Y : axis.Z;
        return largest > 0 ? axis.Scale(-1) : axis;
    }

    private static Vector3d Flatten(Vector3d value, Vector3d axis) => value.Subtract(axis.Scale(value.Dot(axis)));
    private static bool AreParallel(Vector3d a, Vector3d b) => Math.Abs(a.Dot(b)) > Parallel;

    private readonly record struct LocatedBore(int Body, int Index, HoleStackBore Shape);
    private sealed record BoreLine(Point3d Point, Vector3d Axis, List<int> Members);
}
