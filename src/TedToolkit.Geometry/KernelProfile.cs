// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts scope records, summaries and JSON Lines from solidcore/src/profile.rs.

using System.Collections.Immutable;
using System.Text.Json;

namespace TedToolkit.Geometry;

/// <summary>An immutable snapshot of a kernel profiler, ordered by path creation and summary self time.</summary>
public sealed class KernelProfile
{
    /// <summary>One call path. Times are nanoseconds and counters include child scopes in enum order.</summary>
    public sealed record Scope(int Id, int? Parent, int Depth, string Name, ulong Calls, ulong? StartNanoseconds,
        ulong? DurationNanoseconds, ulong? SelfNanoseconds, ImmutableArray<ulong> Counters);

    /// <summary>All occurrences of a name. Total time excludes recursive double counting and self work excludes children.</summary>
    public sealed record NameSummary(string Name, ulong Count, ulong? TotalNanoseconds, ulong? SelfNanoseconds,
        ImmutableArray<ulong> SelfCounters);

    internal KernelProfile(ImmutableArray<Scope> scopes, ImmutableArray<NameSummary> summary)
    {
        Scopes = scopes;
        Summary = summary;
    }

    /// <summary>Call paths, with parents preceding children.</summary>
    public ImmutableArray<Scope> Scopes { get; }

    /// <summary>Names ordered by decreasing self time, then by name.</summary>
    public ImmutableArray<NameSummary> Summary { get; }

    /// <summary>Writes scope and summary records to the supplied stream as UTF-8 JSON Lines, leaving the stream open.</summary>
    public void WriteJsonLines(Stream output)
    {
        ArgumentNullException.ThrowIfNull(output);
        using var json = new Utf8JsonWriter(output);
        foreach (var scope in Scopes)
        {
            json.WriteStartObject();
            json.WriteString("type", "scope");
            json.WriteNumber("id", scope.Id);
            if (scope.Parent is int parent)
                json.WriteNumber("parent", parent);
            else
                json.WriteNull("parent");
            json.WriteNumber("depth", scope.Depth);
            json.WriteString("name", scope.Name);
            json.WriteNumber("calls", scope.Calls);
            WriteTime("start_ns", scope.StartNanoseconds);
            WriteTime("dur_ns", scope.DurationNanoseconds);
            WriteTime("self_ns", scope.SelfNanoseconds);
            FinishLine("counters", scope.Counters);
        }
        foreach (var name in Summary)
        {
            json.WriteStartObject();
            json.WriteString("type", "summary");
            json.WriteString("name", name.Name);
            json.WriteNumber("count", name.Count);
            WriteTime("total_ns", name.TotalNanoseconds);
            WriteTime("self_ns", name.SelfNanoseconds);
            FinishLine("self_counters", name.SelfCounters);
        }

        void WriteTime(string key, ulong? value)
        {
            if (value is ulong ns)
                json.WriteNumber(key, ns);
        }

        void FinishLine(string key, ImmutableArray<ulong> counters)
        {
            ReadOnlySpan<string> keys = ["evaluations", "solves", "newton_steps", "net_evaluations", "trace_passes", "march_steps"];
            json.WriteStartObject(key);
            for (int i = 0; i < keys.Length; i++)
                if (counters[i] != 0)
                    json.WriteNumber(keys[i], counters[i]);
            json.WriteEndObject();
            json.WriteEndObject();
            json.Flush();
            output.WriteByte(10);
            json.Reset(output);
        }
    }
}
