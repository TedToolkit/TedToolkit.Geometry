// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts profiled, current_call and the per-call profile lifetime in solidcore-ops/src/session.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Ops;

/// <summary>The scope tree and work counters of one synchronous model operation.</summary>
public sealed record BrepOperationProfile(string Call, KernelProfile Profile);

/// <summary>Runs synchronous kernel calls and collects the calls made on the current thread.</summary>
public static class BrepOperationSession
{
    [ThreadStatic] private static string? _current;
    [ThreadStatic] private static List<BrepOperationProfile>? _profiles;

    /// <summary>The active session call, or null outside a call on this thread.</summary>
    public static string? CurrentCall => _current;

    /// <summary>Runs a named synchronous operation with fresh kernel settings and the call's profiler when collecting.</summary>
    /// <exception cref="InvalidOperationException">A session call is already running on this thread.</exception>
    public static T Run<T>(string name, Func<KernelGeometryContext, T> operation)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(name);
        ArgumentNullException.ThrowIfNull(operation);
        using var call = Begin(name);
        return operation(new KernelGeometryContext { Profiler = call.Profiler });
    }

    /// <summary>Collects the named calls on this thread in completion order. Nested collections also contribute
    /// their entries to the outer collection, including calls that throw. Measure and Boolean participate directly.</summary>
    public static (T Value, ImmutableArray<BrepOperationProfile> Calls) Profile<T>(Func<T> operation)
    {
        ArgumentNullException.ThrowIfNull(operation);
        var enclosing = _profiles;
        var mine = new List<BrepOperationProfile>();
        _profiles = mine;
        try
        {
            var value = operation();
            return (value, [.. mine]);
        }
        finally
        {
            _profiles = enclosing;
            enclosing?.AddRange(mine);
        }
    }

    internal static Call Begin(string name, CancellationToken cancellationToken = default)
    {
        if (_current is not null)
            throw new InvalidOperationException($"A session call cannot reenter '{_current}' on its own thread.");
        cancellationToken.ThrowIfCancellationRequested();
        var call = new Call(name, _profiles);
        _current = name;
        return call;
    }

    internal readonly ref struct Call
    {
        private readonly string _name;
        private readonly List<BrepOperationProfile>? _collector;
        private readonly IDisposable? _scope;
        internal KernelProfiler? Profiler { get; }

        internal Call(string name, List<BrepOperationProfile>? collector)
        {
            _name = name;
            _collector = collector;
            Profiler = collector is null ? null : new KernelProfiler();
            _scope = Profiler?.OpenScope(name);
        }

        public void Dispose()
        {
            _current = null;
            _scope?.Dispose();
            if (Profiler is not null)
                _collector!.Add(new(_name, Profiler.Take()));
        }
    }
}
