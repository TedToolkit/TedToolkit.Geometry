// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the aggregate, unwind and recursive call path examples of solidcore/src/profile.rs.

using System.Text;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelProfilerTests
{
    [Test]
    public async Task Repeated_paths_aggregate_across_early_returns_and_shared_contexts()
    {
        var context = new KernelGeometryContext { Profiler = new(false) };
        var profiler = context.Profiler;
        var other = new KernelGeometryContext { Profiler = profiler };
        Outer();
        Outer();
        profiler.OpenScope("inner").Dispose();
        var p = profiler.Take();
        await Assert.That(p.Scopes.Select(s => (s.Name, s.Parent, s.Depth, s.Calls))
            .SequenceEqual([("outer", (int?)null, 0, 2UL), ("inner", (int?)0, 1, 4UL), ("inner", (int?)null, 0, 1UL)])).IsTrue();
        await Assert.That(p.Scopes[0].Counters[0]).IsEqualTo(14UL);
        await Assert.That(p.Scopes[1].Counters[0]).IsEqualTo(12UL);
        await Assert.That(p.Summary[0].Name).IsEqualTo("inner");
        await Assert.That(p.Summary[0].Count).IsEqualTo(5UL);
        await Assert.That(p.Summary[1].SelfCounters[0]).IsEqualTo(2UL);
        await Assert.That(profiler.Take().Scopes.IsEmpty).IsTrue();
        var records = Json(p);
        await Assert.That(records.Length).IsEqualTo(5);
        await Assert.That(records[0].GetProperty("parent").ValueKind).IsEqualTo(JsonValueKind.Null);
        await Assert.That(records[1].GetProperty("counters").GetProperty("evaluations").GetUInt64()).IsEqualTo(12UL);
        await Assert.That(records.All(r => !r.EnumerateObject().Any(field => field.Name.EndsWith("_ns", StringComparison.Ordinal)))).IsTrue();

        void Outer()
        {
            using var outer = profiler.OpenScope("outer");
            Inner(false);
            Inner(true);
            profiler.Count(KernelProfileCounter.Evaluations);
        }
        void Inner(bool early)
        {
            using var inner = other.Profiler!.OpenScope("inner");
            profiler.Count(KernelProfileCounter.Evaluations, 3);
            if (early)
                return;
            other.DoingBoolean = !other.DoingBoolean;
        }
    }

    [Test]
    public async Task Recursion_only_counts_the_outermost_duration_and_closing_a_parent_unwinds_children()
    {
        ulong tick = 10;
        var profiler = new KernelProfiler(() => tick);
        var root = profiler.OpenScope("recursive");
        tick = 12;
        var child = profiler.OpenScope("recursive");
        tick = 15;
        var leaf = profiler.OpenScope("leaf");
        profiler.Count(KernelProfileCounter.Solves, 2);
        tick = 20;
        root.Dispose();
        tick = 100;
        child.Dispose();
        leaf.Dispose();
        var p = profiler.Take();
        await Assert.That(p.Scopes.Select(s => s.SelfNanoseconds.GetValueOrDefault()).SequenceEqual([2UL, 3UL, 5UL])).IsTrue();
        var recursive = p.Summary.Single(s => s.Name == "recursive");
        await Assert.That(recursive.TotalNanoseconds).IsEqualTo((ulong?)10);
        await Assert.That(recursive.SelfNanoseconds).IsEqualTo((ulong?)5);
        await Assert.That(recursive.Count).IsEqualTo(2UL);
        var records = Json(p);
        await Assert.That(records[0].GetProperty("start_ns").GetUInt64()).IsEqualTo(10UL);
        await Assert.That(records[1].GetProperty("dur_ns").GetUInt64()).IsEqualTo(8UL);
        await Assert.That(records[3].GetProperty("name").GetString()).IsEqualTo("leaf");
        await Assert.That(records[3].GetProperty("self_counters").GetProperty("solves").GetUInt64()).IsEqualTo(2UL);
    }

    [Test]
    public async Task Taking_an_open_tree_discards_stale_guards_and_preserves_counters_and_utf8_name_order()
    {
        var profiler = new KernelProfiler(false);
        var old = profiler.OpenScope("unfinished");
        profiler.Count(KernelProfileCounter.MarchSteps, ulong.MaxValue);
        var unfinished = profiler.Take();
        await Assert.That(unfinished.Scopes[0].Calls).IsEqualTo(0UL);
        using (profiler.OpenScope("\U00010000"))
        {
            old.Dispose();
            foreach (var counter in Enum.GetValues<KernelProfileCounter>())
                profiler.Count(counter, 2);
        }
        using (profiler.OpenScope("\U00010000"))
            profiler.Count(KernelProfileCounter.MarchSteps, ulong.MaxValue);
        const string privateUse = "\uE000\"\\\n";
        profiler.OpenScope(privateUse).Dispose();
        var p = profiler.Take();
        await Assert.That(p.Scopes[0].Calls).IsEqualTo(2UL);
        await Assert.That(p.Scopes[0].Counters.SequenceEqual([2UL, 2UL, 2UL, 2UL, 2UL, ulong.MaxValue])).IsTrue();
        var records = Json(p);
        await Assert.That(records[2].GetProperty("name").GetString()).IsEqualTo(privateUse);
        await Assert.That(records[0].GetProperty("counters").EnumerateObject().Select(k => k.Name).SequenceEqual(
            ["evaluations", "solves", "newton_steps", "net_evaluations", "trace_passes", "march_steps"])).IsTrue();
        await Assert.That(unfinished.Scopes[0].Counters[5]).IsEqualTo(0UL);
    }

    [Test]
    public async Task Linear_sweep_records_the_native_scope_on_success_and_on_invalid_geometry()
    {
        var context = new KernelGeometryContext { Profiler = new() };
        var line = new LineSegment3d(default, new(2, 0, 0)).ToBSplineCurve();
        var face = BrepPrimitives.CreateLinearSweep(context, [line], new(0, 0, 1), 3, capEnds: false);
        await Assert.That(face.Faces.Length).IsEqualTo(1);
        await Assert.That(() => BrepPrimitives.CreateLinearSweep(context, [line], default, 3, capEnds: false)).Throws<ArgumentException>();
        var scope = context.Profiler.Take().Scopes.Single();
        await Assert.That(scope.Name).IsEqualTo("sweep::linear");
        await Assert.That(scope.Calls).IsEqualTo(2UL);
        await Assert.That(scope.DurationNanoseconds.HasValue).IsTrue();
    }

    private static JsonElement[] Json(KernelProfile profile)
    {
        using var stream = new MemoryStream();
        profile.WriteJsonLines(stream);
        return Encoding.UTF8.GetString(stream.ToArray()).Split('\n', StringSplitOptions.RemoveEmptyEntries)
            .Select(line => { using var doc = JsonDocument.Parse(line); return doc.RootElement.Clone(); }).ToArray();
    }
}
