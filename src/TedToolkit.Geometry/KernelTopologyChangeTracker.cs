// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts TrackTopologyChanges and TopologyChangeCallback from solidcore/src/topology/topology.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.KernelNotifyOperation;

namespace TedToolkit.Geometry;

/// <summary>A notification that updated a tracked topology object's change lists.</summary>
public readonly record struct KernelTopologyChangeEvent(KernelNotifyOperation Operation, KernelObjectReference Caller,
    KernelObjectReference? Data1, KernelObjectReference? Data2, KernelObjectReference? Data3);

/// <summary>Immutable change lists in first-insertion order. Removed keys may refer to retired topology.</summary>
public sealed record KernelTopologyChanges(ImmutableArray<ulong> Removed, ImmutableArray<ulong> Added,
    ImmutableArray<ulong> Changed, ImmutableArray<KernelTopologyChangeEvent> Events);

/// <summary>Why a geometry notification could not be resolved to an owning topology object.</summary>
public enum KernelTopologyTrackingFailure
{
    /// <summary>The geometry's owner, or an edge use's edge, has not been reported.</summary>
    OwnerLinkUnavailable,
    /// <summary>The walk crossed 64 owner links without arriving at topology.</summary>
    OwnerChainTooLong,
}

/// <summary>Collects topology edits delivered to the system observer of a modeling context.</summary>
/// <remarks>Start and stop the tracker on the thread that owns the context. Snapshots include direct notifications.</remarks>
public sealed class KernelTopologyChangeTracker : IDisposable
{
    private readonly KernelGeometryContext? _context;
    private readonly Observer _observer;
    private readonly object _gate = new();
    private KernelTopologyTrackingFailure? _failure;
    private readonly List<ulong> _removed = [], _added = [], _changed = [];
    private readonly List<KernelTopologyChangeEvent> _events = [];
    private readonly Dictionary<ulong, KernelObjectReference?> _owners = [];

    /// <summary>Creates a tracker and optionally installs its system observer. Both body and context are required for installation.</summary>
    public KernelTopologyChangeTracker(Brep? body, KernelGeometryContext? context, ulong key, bool startNow = false)
    {
        Body = body;
        Key = key;
        _context = context;
        _observer = new(this);
        if (startNow)
            Start();
    }

    /// <summary>The tracked body.</summary>
    public Brep? Body { get; }
    /// <summary>The caller's identifier for this tracker.</summary>
    public ulong Key { get; }
    /// <summary>Whether the context's system observer was occupied on the most recent installation attempt.</summary>
    public bool HadSystemObserver { get; private set; }
    /// <summary>Whether this tracker's own observer currently occupies the system slot.</summary>
    public bool IsTracking => Body is not null && ReferenceEquals(_context?.SystemNotifyCallback, _observer);
    /// <summary>The first unresolved capture since the latest reset, including failures ignored by the issuing object.</summary>
    public KernelTopologyTrackingFailure? Failure
    {
        get { lock (_gate) return _failure; }
    }

    /// <summary>Clears the current results and installs this tracker only when the system slot is empty.</summary>
    public void Start()
    {
        Reset();
        if (Body is null || _context is null)
            return;
        HadSystemObserver = _context.SystemNotifyCallback is not null;
        if (!HadSystemObserver)
            _context.SystemNotifyCallback = _observer;
    }

    /// <summary>Detaches this tracker's own observer and keeps the recorded changes.</summary>
    public void Stop()
    {
        if (IsTracking)
            _context!.SystemNotifyCallback = null;
    }

    /// <summary>Stops tracking.</summary>
    public void Dispose() => Stop();

    /// <summary>Returns a snapshot of the recorded topology keys and original notification arguments.</summary>
    public KernelTopologyChanges GetChanges()
    {
        lock (_gate)
            return new([.. _removed], [.. _added], [.. _changed], [.. _events]);
    }

    /// <summary>Clears all four lists and the capture failure while retaining reported owner links.</summary>
    public void Reset()
    {
        lock (_gate)
        {
            _removed.Clear();
            _added.Clear();
            _changed.Clear();
            _events.Clear();
            _failure = null;
        }
    }

    private sealed class Observer(KernelTopologyChangeTracker tracker) : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
            KernelObjectReference? data2, KernelObjectReference? data3)
        {
            lock (tracker._gate)
                return tracker.Capture(operation, caller, data1, data2, data3);
        }
        public void OwnerLink(ulong objectKey, KernelObjectReference? owner)
        {
            lock (tracker._gate)
                tracker._owners[objectKey] = owner;
        }
    }

    private bool Capture(KernelNotifyOperation op, KernelObjectReference caller, KernelObjectReference? a,
        KernelObjectReference? b, KernelObjectReference? c)
    {
        if (op == RegionPropagation)
            return true;
        var tracked = op switch { ChangeGeometry or PostEdit => caller, Split or Merge => c, _ => a };
        if ((op == PostEdit && IsGeometry(caller.TypeCode)) || op is Split or Merge)
        {
            int depth = 0;
            while (tracked is { } item && (IsGeometry(item.TypeCode) || item.TypeCode is 16005 or 16031))
            {
                if (depth++ >= 64)
                {
                    _failure ??= KernelTopologyTrackingFailure.OwnerChainTooLong;
                    return false;
                }
                if (!_owners.TryGetValue(item.Key, out tracked))
                {
                    _failure ??= KernelTopologyTrackingFailure.OwnerLinkUnavailable;
                    return false;
                }
            }
        }
        if (op == ChangeOwner)
            _owners[caller.Key] = a;
        if (op == Destruction && a is { } retired)
            _owners.Remove(retired.Key);
        if (tracked is not { TypeCode: 16002 or 16016 or 16021 or 16033 or 16034 } target)
            return true;
        if (op is AddToBrep or SplitInBrep or MergeInBrep or TrimNoSplitInBrep or RemoveFromBrep or ChangeGeometry or PostEdit or Split or Merge)
            _events.Add(new(op, caller, a, b, c));
        switch (op)
        {
            case AddToBrep:
                Add(_added, a);
                break;
            case SplitInBrep:
                Add(_removed, a);
                Forget(a);
                Add(_added, b);
                Add(_added, c);
                break;
            case MergeInBrep:
                Add(_removed, a);
                Add(_removed, b);
                Forget(a);
                Forget(b);
                Add(_added, a);
                break;
            case TrimNoSplitInBrep:
                Add(_removed, a);
                _changed.Remove(target.Key);
                Add(_added, a);
                break;
            case RemoveFromBrep:
                Add(_removed, a);
                Forget(a);
                break;
            case PostEdit when target == caller:
                Add(_removed, target);
                Add(_added, target);
                break;
            case PostEdit or ChangeGeometry or Split or Merge:
                Add(_changed, target);
                break;
            case Destruction:
                Forget(a);
                break;
        }
        return true;
    }

    private static bool IsGeometry(long type) => type is
        14001 or 14010 or >= 14020 and <= 14024 or >= 14032 and <= 14034 or 14036 or 14037 or 14045 or 14048 or 14050 or 14053 or
        15001 or 15002 or >= 15011 and <= 15015 or 15020 or 15030 or 15045 or 15218 or 15400 or 15410;

    private static void Add(List<ulong> keys, KernelObjectReference? value)
    {
        if (value is { } item && !keys.Contains(item.Key))
            keys.Add(item.Key);
    }

    private void Forget(KernelObjectReference? value)
    {
        if (value is not { } item)
            return;
        _added.Remove(item.Key);
        _changed.Remove(item.Key);
    }
}
