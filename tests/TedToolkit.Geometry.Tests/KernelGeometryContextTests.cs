// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the hand-authored SolidCore geom.context scripts and the saved Rust outputs.

using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelGeometryContextTests
{
    [Test]
    public async Task Should_replay_the_pinned_context_size_and_mark_lock_scripts()
    {
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var file = JsonDocument.Parse(await File.ReadAllBytesAsync(Path.Combine(reference, "solidcore-context-cases.json")));
        var scripts = file.RootElement.GetProperty("cases").EnumerateArray()
            .Where(entry => entry.GetProperty("name").GetString() != "mass_property_behavior")
            .ToDictionary(entry => entry.GetProperty("name").GetString()!, entry => entry.GetProperty("inputs"));
        var checkedNames = new HashSet<string>(StringComparer.Ordinal);
        foreach (var line in File.ReadLines(Path.Combine(reference, "solidcore-context-goldens.jsonl")))
        {
            using var expected = JsonDocument.Parse(line);
            var row = expected.RootElement;
            if (!row.TryGetProperty("case", out var key) || !scripts.TryGetValue(key.GetString()!, out var script))
                continue;
            var name = key.GetString()!;
            await Assert.That(checkedNames.Add(name)).IsTrue();
            var (integers, values) = Run(script);
            await Compare(row.GetProperty("ints").GetProperty("i"), integers, name, integersOnly: true);
            await Compare(row.GetProperty("values").GetProperty("f"), values, name, integersOnly: false);
        }
        await Assert.That(checkedNames.SetEquals(scripts.Keys)).IsTrue();
        await Assert.That(checkedNames.Count).IsEqualTo(12);
    }

    [Test]
    public async Task Should_release_a_scoped_mark_on_exception_or_cancellation()
    {
        var context = new KernelGeometryContext();
        using var outer = context.ClaimMark();
        using var cancel = new CancellationTokenSource();
        await Assert.That(() => context.WithMark<int>(KernelMarkType.AllMarks, mark =>
        {
            if (mark != KernelMarkType.Mark2 || !context.IsMarkLocked(mark))
                throw new InvalidOperationException("The nested scope must hold the next available mark.");
            throw new FormatException();
        })).Throws<FormatException>();
        await Assert.That(context.IsMarkLocked(KernelMarkType.Mark2)).IsFalse();
        await Assert.That(() => context.WithMark(KernelMarkType.Mark2, _ =>
        {
            cancel.Cancel();
            cancel.Token.ThrowIfCancellationRequested();
            return 0;
        }, cancel.Token)).Throws<OperationCanceledException>();
        var after = context.GetCurrentMark(KernelMarkType.Mark2);
        await Assert.That(() => context.WithMark(KernelMarkType.Mark2, _ => 0, cancel.Token)).Throws<OperationCanceledException>();
        await Assert.That(context.GetCurrentMark(KernelMarkType.Mark2)).IsEqualTo(after);
        await Assert.That(context.IsMarkLocked(KernelMarkType.Mark2)).IsFalse();
        await Assert.That(context.IsMarkLocked(outer.FirstMark)).IsTrue();
        await Assert.That(() => new KernelMarkLock().NewMark()).Throws<InvalidOperationException>();
    }

    [Test]
    public async Task Should_preserve_the_signed_model_size_and_table_boundaries()
    {
        var context = new KernelGeometryContext();
        await Assert.That(context.GetModelSizeEstimate(5000)).IsEqualTo(5000d);
        await Assert.That(context.ZoneTolerance).IsEqualTo(1e-5);
        foreach (var (size, zone) in new (double, double)[]
                 { (.5, 1e-5), (500, 1e-5), (.005, 1e-6), (50000, 1e-4), (5e6, 1e-3), (-.5, 1e-6), (0, 0) })
        {
            await Assert.That(context.SetModelSizeEstimate(size)).IsEqualTo(zone).Within(1e-18);
            await Assert.That(context.StoredModelSizeEstimate).IsEqualTo(size);
        }
    }

    [Test]
    public async Task Should_resolve_incident_and_result_zone_sentinels_against_the_system_tolerance()
    {
        var context = new KernelGeometryContext();
        await Assert.That(context.GetGapZoneTolerance(0, 0, KernelGeometryContext.UseDefault)).IsEqualTo(1e-5);
        await Assert.That(context.GetGapZoneTolerance(0, 0, KernelGeometryContext.UseDefault, .025)).IsEqualTo(.025);
        await Assert.That(context.GetGapZoneTolerance(0, 0, -.25, .025)).IsEqualTo(.25);
        await Assert.That(context.GetGapZoneTolerance(2 * KernelGeometryContext.UseDefault, 0,
            systemZoneTolerance: .025, gapGain: 1)).IsEqualTo(.025);
        await Assert.That(context.GetGapZoneTolerance(0, 0, systemZoneTolerance: 1.23456e-61)).IsEqualTo(1.23456e-61);
    }

    [Test]
    public async Task Should_compare_gap_measurements_in_native_edge_and_vertex_order()
    {
        var context = new KernelGeometryContext();
        await Assert.That(context.GetGapZoneTolerance(double.NaN, 1)).IsEqualTo(1.1 - context.ZoneTolerance);
        await Assert.That(context.GetGapZoneTolerance(double.NaN, 1, 2)).IsEqualTo(2d);
        await Assert.That(double.IsNaN(context.GetGapZoneTolerance(1, double.NaN, 2))).IsTrue();
    }

    private static (List<double> Integers, List<double> Values) Run(JsonElement input)
    {
        var contexts = input.TryGetProperty("contexts", out var requested)
            ? requested.EnumerateArray().Select(pair => new KernelGeometryContext(pair[0].GetDouble(), pair[1].GetDouble())).ToArray()
            : [new KernelGeometryContext()];
        var systemSize = input.TryGetProperty("sys_model", out var setting) ? setting.GetDouble() : 50;
        var system = new KernelGeometryContext(systemSize);
        var slots = new KernelMarkLock?[input.TryGetProperty("slots", out var count) ? count.GetInt32() : 4];
        KernelGeometryContext? api = null;
        var ints = new List<double>();
        var floats = new List<double>();
        foreach (var step in input.GetProperty("steps").EnumerateArray())
        {
            var op = Int("op");
            var index = Int("ctx");
            var context = index < 0 ? system : contexts[index];
            var slot = Int("slot");
            var mark = (KernelMarkType)Int("m");
            var pair = contexts[Int("ctx2")];
            switch (op)
            {
                case 0:
                    ints.Add(context.GetCurrentMark(mark));
                    break;
                case 1:
                    ints.Add(context.IsMarkLocked(mark) ? 1 : 0);
                    break;
                case 2:
                case 3:
                    slots[slot]?.Dispose();
                    var claimed = slots[slot] = op == 2 ? context.ClaimMark(mark) : new KernelMarkLock(context, pair);
                    ints.Add((int)claimed.FirstMark);
                    if (op == 3)
                        ints.Add((int)claimed.SecondMark);
                    break;
                case 4:
                    slots[slot]?.Dispose();
                    slots[slot] = new KernelMarkLock();
                    break;
                case 5:
                    if (slots[slot] is { FirstContext: not null } bound)
                    {
                        bound.NewMark();
                        ints.Add(1);
                    }
                    else
                        ints.Add(-1);
                    break;
                case 6:
                case 7:
                    var rebound = slots[slot] ??= new KernelMarkLock();
                    ints.Add((int)(op == 6 ? rebound.SetContext(context, mark) : rebound.SetContext(context, pair)));
                    break;
                case 8:
                    slots[slot]?.Dispose();
                    slots[slot] = null;
                    break;
                case 9:
                    if (slots[slot] is { } info)
                        ints.AddRange([(int)info.FirstMark, (int)info.FirstMark, (int)info.SecondMark,
                            Array.IndexOf(contexts, info.FirstContext), Array.IndexOf(contexts, info.SecondContext)]);
                    else
                        ints.Add(-2);
                    break;
                case 10:
                    context.DoingBoolean = Int("m") != 0;
                    ints.Add(context.DoingBoolean ? 1 : 0);
                    break;
                case 11:
                    var actualSize = context.GetModelSizeEstimate(system.GetModelSizeEstimate());
                    floats.AddRange([actualSize, actualSize]);
                    break;
                case 12:
                    floats.Add(context.SetModelSizeEstimate(step.GetProperty("x")[0].GetDouble()));
                    break;
                case 13:
                    context.StoredLargeSmallSizeRatio = step.GetProperty("x")[0].GetDouble();
                    break;
                case 14:
                    var zone = context.ZoneTolerance;
                    floats.AddRange([zone, zone / 2, 2 * zone, zone]);
                    break;
                case 15:
                case 16:
                    var operands = step.GetProperty("x");
                    floats.Add(context.GetGapZoneTolerance(operands[0].GetDouble(), operands[1].GetDouble(),
                        Int("flag") == 0 ? null : operands[2].GetDouble(), system.ZoneTolerance));
                    break;
                case 17:
                    var callback = Int("m") == 0 ? null : new PresentCallback();
                    if (Int("flag") != 0)
                        context.UserNotifyCallback = callback;
                    else
                        context.SystemNotifyCallback = callback;
                    ints.Add(context.SystemNotifyCallback is null ? 0 : 1);
                    ints.Add(context.UserNotifyCallback is null ? 0 : 1);
                    break;
                case 19:
                    var original = KernelGeometryContext.GetOrCreate(ref api);
                    ints.AddRange([1, ReferenceEquals(original, KernelGeometryContext.GetOrCreate(ref api)) ? 1 : 0]);
                    break;
                default:
                    throw new InvalidOperationException($"Unexpected context operation {op}.");
            }
            Snapshot();

            int Int(string key) => step.TryGetProperty(key, out var value) ? value.GetInt32() : 0;
        }
        foreach (var held in slots)
            held?.Dispose();
        Snapshot();
        return (ints, floats);

        void Snapshot()
        {
            foreach (var ctx in contexts)
            {
                foreach (var bit in Enum.GetValues<KernelMarkType>())
                {
                    ints.Add(ctx.GetCurrentMark(bit));
                    ints.Add(ctx.IsMarkLocked(bit) ? 1 : 0);
                }
                ints.AddRange([ctx.DoingBoolean ? 1 : 0, ctx.SystemNotifyCallback is null ? 0 : 1,
                    ctx.UserNotifyCallback is null ? 0 : 1]);
                floats.AddRange([ctx.StoredModelSizeEstimate, ctx.StoredLargeSmallSizeRatio, ctx.ZoneTolerance]);
            }
        }
    }

    private sealed class PresentCallback : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
            KernelObjectReference? data2, KernelObjectReference? data3) => true;
    }

    private static async Task Compare(JsonElement expected, List<double> values, string name, bool integersOnly)
    {
        if (expected.ValueKind == JsonValueKind.Array)
        {
            await Assert.That(values.Count).IsEqualTo(expected.GetArrayLength());
            for (var i = 0; i < values.Count; i++)
                await Check(values[i], expected[i].GetDouble());
            return;
        }
        await Assert.That(values.Count).IsEqualTo(expected.GetProperty("n").GetInt32());
        var blocks = expected.GetProperty("blocks");
        var index = 0;
        foreach (var group in values.Chunk(256))
        {
            var sum = group.Sum();
            var weighted = group.Select((value, i) => (i + 1) * value).Sum();
            var block = blocks[index++];
            await Check(sum, block[0].GetDouble());
            if (!integersOnly)
                await Check(group.Sum(Math.Abs), block[1].GetDouble());
            await Check(weighted, block[integersOnly ? 1 : 2].GetDouble());
        }
        await Assert.That(index).IsEqualTo(blocks.GetArrayLength());

        async Task Check(double value, double stored)
        {
            if (integersOnly)
                await Assert.That(value).IsEqualTo(stored).Because(name);
            else
                await Assert.That(value).IsEqualTo(stored).Within(Math.Max(1e-18, Math.Abs(stored) * 4e-15)).Because(name);
        }
    }
}
