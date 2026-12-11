// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned topology.topology tracker scripts through the public observer dispatch.

using System.Text.Json;
using static TedToolkit.Geometry.KernelNotifyOperation;

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelTopologyChangeTrackerTests
{
    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);

    [Test]
    public async Task Should_replay_the_eight_saved_topology_tracking_scripts()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var file = JsonDocument.Parse(File.ReadAllBytes(Path.Combine(directory, "solidcore-topology-cases.json")));
        var scripts = file.RootElement.GetProperty("cases").EnumerateArray()
            .Where(entry => entry.GetProperty("name").GetString()!.StartsWith("track", StringComparison.Ordinal))
            .ToDictionary(entry => entry.GetProperty("name").GetString()!, entry => entry.GetProperty("inputs"));
        var seen = new HashSet<string>();
        foreach (var line in File.ReadLines(Path.Combine(directory, "solidcore-topology-goldens.jsonl")))
        {
            using var output = JsonDocument.Parse(line);
            var row = output.RootElement;
            if (!row.TryGetProperty("case", out var key) || !scripts.TryGetValue(key.GetString()!, out var script))
                continue;
            var name = key.GetString()!;
            await Assert.That(seen.Add(name)).IsTrue();
            var actual = Replay(script);
            var expected = row.GetProperty("ints").GetProperty("i");
            await Assert.That(actual.Count).IsEqualTo(expected.GetProperty("n").GetInt32()).Because(name);
            var blocks = expected.GetProperty("blocks");
            var index = 0;
            foreach (var block in actual.Chunk(256))
            {
                var pair = blocks[index++];
                await Assert.That(block.Sum()).IsEqualTo(pair[0].GetInt64()).Because(name);
                await Assert.That(block.Select((value, i) => (i + 1) * value).Sum()).IsEqualTo(pair[1].GetInt64()).Because(name);
            }
            await Assert.That(index).IsEqualTo(blocks.GetArrayLength()).Because(name);
        }
        await Assert.That(seen.SetEquals(scripts.Keys)).IsTrue();
        await Assert.That(seen.Count).IsEqualTo(8);
    }

    [Test]
    public async Task Should_preserve_event_objects_and_walk_reported_geometry_owners()
    {
        var context = new KernelGeometryContext();
        using var tracker = new KernelTopologyChangeTracker(Box(), context, 42, true);
        KernelObjectReference curve = new(14021, 3), use = new(16031, 5), edge = new(16016, 7), face = new(16021, 9);
        KernelObjectNotifications.ReportOwnerLink(context, curve.Key, use);
        KernelObjectNotifications.Notify(context, ChangeOwner, use, edge);
        KernelObjectNotifications.Notify(context, PostEdit, curve, face, curve, edge);
        KernelObjectNotifications.Notify(context, Split, face, edge, face, curve);
        KernelObjectNotifications.Notify(context, Merge, face, face, edge, use);
        KernelObjectNotifications.Notify(context, RegionPropagation, face, edge, face, curve);
        KernelObjectNotifications.Notify(context, ChangeGeometry, new(14025, 10));
        var changes = tracker.GetChanges();
        await Assert.That(changes.Changed.SequenceEqual([edge.Key])).IsTrue();
        await Assert.That(changes.Events.SequenceEqual([
            new KernelTopologyChangeEvent(PostEdit, curve, face, curve, edge),
            new KernelTopologyChangeEvent(Split, face, edge, face, curve),
            new KernelTopologyChangeEvent(Merge, face, face, edge, use)
        ])).IsTrue();
        await Assert.That(tracker.Failure).IsNull();
        tracker.Reset();
        KernelObjectNotifications.Notify(context, PostEdit, curve);
        await Assert.That(tracker.GetChanges().Changed.SequenceEqual([edge.Key])).IsTrue();
        KernelObjectNotifications.Notify(context, Destruction, face, curve);
        KernelObjectNotifications.Notify(context, PostEdit, curve);
        await Assert.That(tracker.Failure).IsEqualTo(KernelTopologyTrackingFailure.OwnerLinkUnavailable);
        KernelObjectNotifications.ReportOwnerLink(context, curve.Key, null);
        tracker.Reset();
        KernelObjectNotifications.Notify(context, PostEdit, curve);
        KernelObjectNotifications.Notify(context, PostEdit, new(14025, 11));
        await Assert.That(tracker.Failure).IsNull();
        await Assert.That(tracker.GetChanges().Events.Length).IsEqualTo(0);
        await Assert.That(changes.Events.Length).IsEqualTo(3);
    }

    [Test]
    public async Task Should_accept_sixty_four_owner_links_and_latch_the_first_failure()
    {
        var context = new KernelGeometryContext();
        using var tracker = new KernelTopologyChangeTracker(Box(), context, 0, true);
        KernelObjectReference edge = new(16016, 100), root = new(15014, 0);
        for (ulong key = 0; key < 64; ++key)
            KernelObjectNotifications.ReportOwnerLink(context, key, key == 63 ? edge : new(16005, key + 1));
        KernelObjectNotifications.Notify(context, PostEdit, root);
        await Assert.That(tracker.GetChanges().Changed.SequenceEqual([edge.Key])).IsTrue();
        await Assert.That(tracker.Failure).IsNull();
        KernelObjectNotifications.ReportOwnerLink(context, 63, new(16005, 64));
        KernelObjectNotifications.ReportOwnerLink(context, 64, edge);
        KernelObjectNotifications.Notify(context, PostEdit, root);
        await Assert.That(tracker.Failure).IsEqualTo(KernelTopologyTrackingFailure.OwnerChainTooLong);
        KernelObjectNotifications.Notify(context, PostEdit, new(14001, 300));
        await Assert.That(tracker.Failure).IsEqualTo(KernelTopologyTrackingFailure.OwnerChainTooLong);
        await Assert.That(tracker.GetChanges().Events.Length).IsEqualTo(1);
        tracker.Reset();
        KernelObjectNotifications.Notify(context, PostEdit, new(14001, 300));
        KernelObjectNotifications.ReportOwnerLink(context, 0, root);
        KernelObjectNotifications.Notify(context, PostEdit, root);
        await Assert.That(tracker.Failure).IsEqualTo(KernelTopologyTrackingFailure.OwnerLinkUnavailable);
        await Assert.That(tracker.GetChanges().Events.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_distinguish_equal_tracker_keys_and_detach_only_the_installed_observer()
    {
        var context = new KernelGeometryContext();
        var otherContext = new KernelGeometryContext();
        var body = Box();
        using var first = new KernelTopologyChangeTracker(body, context, 7, true);
        using var other = new KernelTopologyChangeTracker(body, otherContext, 7, true);
        using var nested = new KernelTopologyChangeTracker(body, context, 7, true);
        using var detached = new KernelTopologyChangeTracker(body, null, 7, true);
        await Assert.That(nested.IsTracking).IsFalse();
        await Assert.That(nested.HadSystemObserver).IsTrue();
        await Assert.That(detached.IsTracking).IsFalse();
        var replacement = new Recorder(2, []);
        context.SystemNotifyCallback = replacement;
        first.Stop();
        await Assert.That(ReferenceEquals(context.SystemNotifyCallback, replacement)).IsTrue();
        await Assert.That(other.IsTracking).IsTrue();
        KernelObjectNotifications.Notify(otherContext, ChangeGeometry, new(16002, 18));
        await Assert.That(other.GetChanges().Changed.SequenceEqual([18ul])).IsTrue();
        await Assert.That(first.GetChanges().Events.Length).IsEqualTo(0);
    }

    private sealed class Recorder(long tag, List<long> calls) : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation op, KernelObjectReference caller, KernelObjectReference? a,
            KernelObjectReference? b, KernelObjectReference? c)
        {
            calls.AddRange([tag, (int)op, (long)caller.Key, caller.TypeCode, Index(a), Index(b), Index(c)]);
            return false;
        }
    }

    private static long Index(KernelObjectReference? obj) => obj.HasValue ? (long)obj.Value.Key : -1;

    private static List<long> Replay(JsonElement script)
    {
        var context = new KernelGeometryContext();
        var body = Box();
        var kinds = Enumerable.Repeat(16001, script.GetProperty("n_objs").GetInt32()).ToArray();
        var calls = new List<long>();
        if (script.GetProperty("user_cb").GetBoolean())
            context.UserNotifyCallback = new Recorder(1, calls);
        var trackers = new List<KernelTopologyChangeTracker?>();
        var result = new List<long>();
        foreach (var instruction in script.GetProperty("ops").EnumerateArray())
        {
            var row = instruction.EnumerateArray().Select(cell => cell.GetInt32()).ToArray();
            var values = new List<long>();
            if (row[0] is >= 16 and <= 21 &&
                (trackers[row[1]] is not { } current || row[0] == 21 && current.IsTracking && current.HadSystemObserver))
            {
                result.AddRange([-2, 0]);
                continue;
            }
            switch (row[0])
            {
                case 12:
                    calls.Clear();
                    KernelObjectNotifications.Notify(context, (KernelNotifyOperation)row[1], new(kinds[row[2]], (ulong)row[2]),
                        Operand(row[3]), Operand(row[4]), Operand(row[5]));
                    values.Add(calls.Count / 7);
                    values.AddRange(calls);
                    break;
                case 15:
                    var key = trackers.Count;
                    trackers.Add(new(row[2] != 0 ? body : null, context, (ulong)key, row[1] != 0));
                    values.Add(key);
                    break;
                case 16: trackers[row[1]]!.Start(); break;
                case 17: trackers[row[1]]!.Stop(); break;
                case 18: values.Add(trackers[row[1]]!.IsTracking ? 1 : 0); break;
                case 19:
                    var changes = trackers[row[1]]!.GetChanges();
                    foreach (var keys in new[] { changes.Removed, changes.Added, changes.Changed })
                    {
                        values.Add(keys.Length);
                        values.AddRange(keys.Select(k => (long)k));
                    }
                    values.Add(changes.Events.Length);
                    foreach (var ev in changes.Events)
                        values.AddRange([(long)ev.Operation, Index(ev.Caller), Index(ev.Data1), Index(ev.Data2), Index(ev.Data3)]);
                    break;
                case 20: trackers[row[1]]!.Reset(); break;
                case 21:
                    trackers[row[1]]!.Dispose();
                    trackers[row[1]] = null;
                    break;
                case 22: context.SystemNotifyCallback = row[1] == 0 ? null : new Recorder(2, calls); break;
                case 24: kinds[row[1]] = row[2]; break;
                default: throw new InvalidDataException($"Unexpected tracker script opcode {row[0]}.");
            }
            result.AddRange([0, values.Count]);
            result.AddRange(values);
        }
        // The common native harness appends all default records after the script. These eight scripts only
        // set notification types; all records keep their initial flags, marks, user fields and intrusive links.
        foreach (var _ in kinds)
            result.AddRange([1, 0, 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, -1]);
        foreach (var mark in new KernelMarkType[] { 0, (KernelMarkType)1, (KernelMarkType)2, (KernelMarkType)4,
                     (KernelMarkType)8, (KernelMarkType)16, (KernelMarkType)31 })
            result.Add((long)context.GetCurrentMark(mark));
        foreach (var mark in new[] { 1, 2, 4, 8, 16 })
            result.Add(context.IsMarkLocked((KernelMarkType)mark) ? 1 : 0);
        result.Add(context.SystemNotifyCallback is Recorder ? 1 : 0);
        result.Add(16001);
        foreach (var kind in script.GetProperty("kind_ts").EnumerateArray())
            result.Add(kind.GetInt32() == 16001 ? 1 : 0);
        var className = KernelAssertLabels.GetTypeName(16001);
        foreach (var name in new[] { className + "_TYPE", className })
        {
            result.Add(name.Length);
            result.AddRange(name.Select(c => (long)c));
        }
        foreach (var tracker in trackers)
            tracker?.Dispose();
        return result;

        KernelObjectReference? Operand(int index) => index < 0 ? null : new(kinds[index], (ulong)index);
    }
}
