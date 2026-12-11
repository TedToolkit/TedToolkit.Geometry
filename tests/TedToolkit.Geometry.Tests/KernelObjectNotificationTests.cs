// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned geom.object notification scripts and their Rust golden outputs.

using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelObjectNotificationTests
{
    [Test]
    public async Task Should_replay_the_native_user_and_system_notification_sequences()
    {
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var file = JsonDocument.Parse(await File.ReadAllBytesAsync(Path.Combine(reference, "solidcore-object-cases.json")));
        var scripts = file.RootElement.GetProperty("cases").EnumerateArray()
            .Where(row => row.GetProperty("inputs").GetProperty("kind").GetString() == "notify")
            .ToDictionary(row => row.GetProperty("name").GetString()!, row => row.GetProperty("inputs").GetProperty("steps"));
        var seen = new HashSet<string>(StringComparer.Ordinal);
        foreach (var line in File.ReadLines(Path.Combine(reference, "solidcore-object-goldens.jsonl")))
        {
            using var output = JsonDocument.Parse(line);
            var row = output.RootElement;
            if (!row.TryGetProperty("case", out var key) || !scripts.TryGetValue(key.GetString()!, out var script))
                continue;
            var name = key.GetString()!;
            await Assert.That(seen.Add(name)).IsTrue();
            await Assert.That(row.GetProperty("error").ValueKind).IsEqualTo(JsonValueKind.Null);
            var observations = Run(script);
            var expected = row.GetProperty("ints").GetProperty("i");
            if (expected.ValueKind == JsonValueKind.Array)
            {
                await Assert.That(observations.SequenceEqual(expected.EnumerateArray().Select(item => item.GetInt64()))).IsTrue().Because(name);
                continue;
            }
            await Assert.That(observations.Count).IsEqualTo(expected.GetProperty("n").GetInt32());
            var blocks = expected.GetProperty("blocks");
            var index = 0;
            foreach (var block in observations.Chunk(256))
            {
                await Assert.That(block.Sum()).IsEqualTo(blocks[index][0].GetInt64()).Because(name);
                await Assert.That(block.Select((value, i) => (i + 1) * value).Sum()).IsEqualTo(blocks[index][1].GetInt64()).Because(name);
                index++;
            }
            await Assert.That(index).IsEqualTo(blocks.GetArrayLength());
        }
        await Assert.That(seen.SetEquals(scripts.Keys)).IsTrue();
        await Assert.That(seen.Count).IsEqualTo(6);
    }

    private static List<long> Run(JsonElement steps)
    {
        var result = new List<long>();
        var calls = new List<long>();
        var context = new KernelGeometryContext();
        foreach (var step in steps.EnumerateArray())
        {
            calls.Clear();
            context.UserNotifyCallback = step.GetProperty("user").GetBoolean() ? new Recorder(1, calls) : null;
            context.SystemNotifyCallback = step.GetProperty("sys").GetBoolean() ? new Recorder(2, calls) : null;
            var data = step.GetProperty("data");
            KernelObjectNotifications.Notify(step.GetProperty("has_context").GetBoolean() ? context : null,
                (KernelNotifyOperation)step.GetProperty("op").GetInt32(), new(11001, step.GetProperty("caller").GetUInt64()),
                ObjectAt(0), ObjectAt(1), ObjectAt(2));
            result.Add(calls.Count / 7);
            result.AddRange(calls);

            KernelObjectReference? ObjectAt(int slot)
            {
                var key = data[slot].GetInt32();
                return key >= 0 ? new(11001, (ulong)key) : null;
            }
        }
        return result;
    }

    private sealed class Recorder(long tag, List<long> calls) : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
            KernelObjectReference? data2, KernelObjectReference? data3)
        {
            calls.AddRange([tag, (int)operation, (long)caller.Key, caller.TypeCode, Index(data1), Index(data2), Index(data3)]);
            return false;
        }

        private static long Index(KernelObjectReference? value) => value is { } item ? (long)item.Key : -1;
    }

    [Test]
    public async Task Should_deliver_owner_links_and_distinct_typed_operands_only_to_their_context()
    {
        var calls = new List<Delivery>();
        var context = new KernelGeometryContext { UserNotifyCallback = new OwnerObserver(1, calls), SystemNotifyCallback = new OwnerObserver(2, calls) };
        KernelObjectReference caller = new(11001, 55), edge = new(20030, 27), face = new(20031, 27);

        KernelObjectNotifications.ReportOwnerLink(null, caller.Key, edge);
        KernelObjectNotifications.ReportOwnerLink(new(), caller.Key, face);
        KernelObjectNotifications.ReportOwnerLink(context, caller.Key, edge);
        KernelObjectNotifications.Notify(context, KernelNotifyOperation.ChangeOwner, caller, face, null, edge);
        KernelObjectNotifications.ReportOwnerLink(context, caller.Key, null);

        await Assert.That(() => KernelObjectNotifications.Notify(context, (KernelNotifyOperation)17, caller)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(calls.SequenceEqual([
            new OwnerLink(1, caller.Key, edge), new OwnerLink(2, caller.Key, edge),
            new Operation(1, KernelNotifyOperation.ChangeOwner, caller, face, null, edge),
            new Operation(2, KernelNotifyOperation.ChangeOwner, caller, face, null, edge),
            new OwnerLink(1, caller.Key, null), new OwnerLink(2, caller.Key, null)])).IsTrue();
    }

    private abstract record Delivery(int Tag);
    private sealed record OwnerLink(int Tag, ulong Key, KernelObjectReference? Owner) : Delivery(Tag);
    private sealed record Operation(int Tag, KernelNotifyOperation Kind, KernelObjectReference Caller,
        KernelObjectReference? First, KernelObjectReference? Second, KernelObjectReference? Third) : Delivery(Tag);

    private sealed class OwnerObserver(int tag, List<Delivery> calls) : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
            KernelObjectReference? data2, KernelObjectReference? data3)
        {
            calls.Add(new Operation(tag, operation, caller, data1, data2, data3));
            return false;
        }

        public void OwnerLink(ulong objectKey, KernelObjectReference? owner) => calls.Add(new OwnerLink(tag, objectKey, owner));
    }

    [Test]
    public async Task Should_read_the_system_callback_after_the_user_callback_returns()
    {
        var calls = new List<long>();
        var replaced = new Recorder(2, calls);
        var current = new Recorder(3, calls);
        var context = new KernelGeometryContext { SystemNotifyCallback = replaced };
        context.UserNotifyCallback = new UserAction(() => context.SystemNotifyCallback = current);
        KernelObjectNotifications.Notify(context, KernelNotifyOperation.PostEdit, new(11001, 5));
        await Assert.That(calls.SequenceEqual([3L, 11, 5, 11001, -1, -1, -1])).IsTrue();
    }

    [Test]
    public async Task Should_unwind_a_user_exception_before_delivery_to_the_system_observer()
    {
        var calls = new List<long>();
        var context = new KernelGeometryContext
        {
            UserNotifyCallback = new UserAction(() => throw new InvalidOperationException("User observer unwound.")),
            SystemNotifyCallback = new Recorder(2, calls),
        };
        await Assert.That(() => KernelObjectNotifications.Notify(context, KernelNotifyOperation.PreEdit, new(11001, 5)))
            .Throws<InvalidOperationException>();
        await Assert.That(calls.Count).IsEqualTo(0);
    }

    private sealed class UserAction(Action action) : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
            KernelObjectReference? data2, KernelObjectReference? data3)
        {
            action();
            return false;
        }
    }
}
