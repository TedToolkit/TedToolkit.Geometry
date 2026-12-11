// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the calling-context tree and counters from solidcore/src/profile.rs.

using System.Collections.Immutable;
using System.Diagnostics;
using System.Text;

namespace TedToolkit.Geometry;

/// <summary>The six work counters in a SolidCore profile.</summary>
public enum KernelProfileCounter
{
    /// <summary>Evaluations on a procedural blend.</summary>
    Evaluations,
    /// <summary>Station solves.</summary>
    Solves,
    /// <summary>Newton iterations of station solves.</summary>
    NewtonSteps,
    /// <summary>Evaluations answered by the certified net.</summary>
    NetEvaluations,
    /// <summary>Fillet trace passes.</summary>
    TracePasses,
    /// <summary>Surface intersection march steps.</summary>
    MarchSteps,
}

public sealed partial class KernelGeometryContext
{
    /// <summary>Optional profiler shared by operations on this context. Assign the same instance to share a tree.</summary>
    public KernelProfiler? Profiler { get; set; }
}

public static partial class BrepPrimitives
{
    /// <summary>Creates a linear sweep and records its scope when the supplied context has a profiler.</summary>
    public static Brep CreateLinearSweep(KernelGeometryContext context, ReadOnlySpan<BSplineCurve> curves,
        Vector3d direction, double distance, int repetitions = 1, bool capEnds = true, double tolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(context);
        using var scope = context.Profiler?.OpenScope("sweep::linear");
        return CreateLinearSweep(curves, direction, distance, repetitions, capEnds, tolerance);
    }
}

/// <summary>Accumulates nested scopes for one sequential modeling operation and its callees.</summary>
public sealed class KernelProfiler
{
    private const int CounterCount = 6;
    private readonly object _gate = new();
    private readonly ulong[] _counters = new ulong[CounterCount];
    private readonly Func<ulong>? _nanoseconds;
    private readonly List<Node> _nodes = [];
    private readonly Dictionary<(int Parent, string Name), int> _paths = [];
    private readonly Stack<Frame> _stack = [];

    /// <summary>Creates a profiler with a monotonic clock or a counter-only profiler.</summary>
    public KernelProfiler(bool timed = true)
    {
        if (timed)
        {
            var start = Stopwatch.GetTimestamp();
            _nanoseconds = () => (ulong)((UInt128)(Stopwatch.GetTimestamp() - start) * 1_000_000_000 / (ulong)Stopwatch.Frequency);
        }
    }

    internal KernelProfiler(Func<ulong> nanoseconds) => _nanoseconds = nanoseconds;

    /// <summary>Opens a named child of the current scope. Dispose the guard to close it and its open children.</summary>
    public IDisposable OpenScope(string name)
    {
        ArgumentNullException.ThrowIfNull(name);
        lock (_gate)
        {
            int? parent = _stack.TryPeek(out var outer) ? outer.Node.Id : null;
            var key = (parent ?? -1, name);
            if (!_paths.TryGetValue(key, out var id))
            {
                id = _nodes.Count;
                _paths.Add(key, id);
                _nodes.Add(new(id, parent, _stack.Count, name));
            }
            var frame = new Frame(_nodes[id], _nanoseconds?.Invoke(), (ulong[])_counters.Clone());
            _stack.Push(frame);
            return new Guard(this, frame);
        }
    }

    /// <summary>Adds work to the cumulative counter, wrapping modulo 2 to the power of 64.</summary>
    public void Count(KernelProfileCounter counter, ulong amount = 1)
    {
        if ((uint)counter >= CounterCount)
            throw new ArgumentOutOfRangeException(nameof(counter));
        lock (_gate)
            _counters[(int)counter] = unchecked(_counters[(int)counter] + amount);
    }

    private void Close(Frame frame)
    {
        lock (_gate)
        {
            if (!frame.Active)
                return;
            var end = _nanoseconds?.Invoke();
            Frame current;
            do
            {
                current = _stack.Pop();
                current.Active = false;
                var node = current.Node;
                var elapsed = Difference(end.GetValueOrDefault(), current.Start.GetValueOrDefault());
                node.Start ??= current.Start;
                node.Calls = Add(node.Calls, 1);
                node.Total = Add(node.Total, elapsed);
                Node? parent = node.Parent is int id ? _nodes[id] : null;
                if (parent is not null)
                    parent.ChildrenTime = Add(parent.ChildrenTime, elapsed);
                for (int i = 0; i < CounterCount; i++)
                {
                    var delta = unchecked(_counters[i] - current.Counters[i]);
                    node.Counters[i] = Add(node.Counters[i], delta);
                    if (parent is not null)
                        parent.ChildrenCounters[i] = Add(parent.ChildrenCounters[i], delta);
                }
            } while (current != frame);
        }
    }

    /// <summary>Returns an immutable snapshot and starts a fresh tree. Open invocations have no closing record.</summary>
    public KernelProfile Take()
    {
        lock (_gate)
        {
            ulong? Time(ulong value) => _nanoseconds is null ? null : value;
            var scopes = ImmutableArray.CreateBuilder<KernelProfile.Scope>(_nodes.Count);
            var names = new Dictionary<string, Totals>(StringComparer.Ordinal);
            foreach (var node in _nodes)
            {
                var self = Difference(node.Total, node.ChildrenTime);
                scopes.Add(new(node.Id, node.Parent, node.Depth, node.Name, node.Calls, node.Start,
                    Time(node.Total), Time(self), [.. node.Counters]));
                if (!names.TryGetValue(node.Name, out var totals))
                    names.Add(node.Name, totals = new());
                var ancestor = node.Parent;
                while (ancestor is int id && _nodes[id].Name != node.Name)
                    ancestor = _nodes[id].Parent;
                if (ancestor is null)
                    totals.Total = Add(totals.Total, node.Total);
                totals.Self = Add(totals.Self, self);
                totals.Calls = Add(totals.Calls, node.Calls);
                for (int i = 0; i < CounterCount; i++)
                    totals.Counters[i] = Add(totals.Counters[i], Difference(node.Counters[i], node.ChildrenCounters[i]));
            }
            // Rust str ordering compares UTF-8 bytes, including for supplementary scalars.
            var summary = names.OrderByDescending(pair => pair.Value.Self)
                .ThenBy(pair => Encoding.UTF8.GetBytes(pair.Key), Comparer<byte[]>.Create((a, b) => a.AsSpan().SequenceCompareTo(b)))
                .Select(pair => new KernelProfile.NameSummary(pair.Key, pair.Value.Calls, Time(pair.Value.Total),
                    Time(pair.Value.Self), [.. pair.Value.Counters])).ToImmutableArray();
            foreach (var frame in _stack)
                frame.Active = false;
            _stack.Clear();
            _paths.Clear();
            _nodes.Clear();
            return new(scopes.MoveToImmutable(), summary);
        }
    }

    private static ulong Difference(ulong a, ulong b) => a > b ? a - b : 0;
    private static ulong Add(ulong a, ulong b) => ulong.MaxValue - a < b ? ulong.MaxValue : a + b;

    private sealed class Totals
    {
        internal ulong Total, Self, Calls;
        internal readonly ulong[] Counters = new ulong[CounterCount];
    }

    private sealed class Node(int id, int? parent, int depth, string name)
    {
        internal readonly int Id = id, Depth = depth;
        internal readonly int? Parent = parent;
        internal readonly string Name = name;
        internal ulong? Start;
        internal ulong Calls, Total, ChildrenTime;
        internal readonly ulong[] Counters = new ulong[CounterCount], ChildrenCounters = new ulong[CounterCount];
    }

    private sealed class Frame(Node node, ulong? start, ulong[] counters)
    {
        internal readonly Node Node = node;
        internal readonly ulong? Start = start;
        internal readonly ulong[] Counters = counters;
        internal bool Active = true;
    }

    private sealed class Guard(KernelProfiler profiler, Frame frame) : IDisposable
    {
        public void Dispose() => profiler.Close(frame);
    }
}
