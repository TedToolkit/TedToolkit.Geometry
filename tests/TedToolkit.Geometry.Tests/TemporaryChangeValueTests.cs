// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the TemporaryChangeValue scripts in the pinned geom.object fixtures.

using System.Numerics;
using System.Runtime.CompilerServices;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class TemporaryChangeValueTests
{
    [Test]
    public async Task Should_replay_native_nested_temporary_changes_for_all_three_scalar_types()
    {
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var file = JsonDocument.Parse(await File.ReadAllBytesAsync(Path.Combine(reference, "solidcore-object-cases.json")));
        var cases = file.RootElement.GetProperty("cases").EnumerateArray()
            .Where(row => row.GetProperty("inputs").GetProperty("kind").GetString() == "tcv")
            .ToDictionary(row => row.GetProperty("name").GetString()!, row => row.GetProperty("inputs"));
        var seen = new HashSet<string>(StringComparer.Ordinal);
        foreach (var line in File.ReadLines(Path.Combine(reference, "solidcore-object-goldens.jsonl")))
        {
            using var document = JsonDocument.Parse(line);
            var row = document.RootElement;
            if (!row.TryGetProperty("case", out var id) || !cases.TryGetValue(id.GetString()!, out var input))
                continue;
            var name = id.GetString()!;
            await Assert.That(seen.Add(name)).IsTrue();
            await Assert.That(row.GetProperty("error").ValueKind).IsEqualTo(JsonValueKind.Null);
            var actual = input.GetProperty("ty").GetInt32() switch
            {
                0 => Run<double>(input),
                1 => Run<int>(input),
                2 => Run<ulong>(input),
                _ => throw new InvalidDataException("Unknown temporary change scalar type."),
            };
            var expected = row.GetProperty("values").GetProperty("v");
            await Assert.That(actual.Count).IsEqualTo(expected.GetArrayLength()).Because(name);
            for (var i = 0; i < actual.Count; i++)
            {
                var wanted = ReadNumber(expected[i]);
                if (double.IsNaN(wanted))
                    await Assert.That(double.IsNaN(actual[i])).IsTrue().Because(name);
                else
                    await Assert.That(BitConverter.DoubleToInt64Bits(actual[i])).IsEqualTo(BitConverter.DoubleToInt64Bits(wanted)).Because(name);
            }
        }
        await Assert.That(seen.SetEquals(cases.Keys)).IsTrue();
        await Assert.That(seen.Count).IsEqualTo(10);
    }

    private static List<double> Run<T>(JsonElement input) where T : struct, INumberBase<T>
    {
        var value = new StrongBox<T>(T.CreateSaturating(ReadNumber(input.GetProperty("init"))));
        var values = new List<double> { double.CreateChecked(value.Value) };
        var guards = new Stack<TemporaryChangeValue<T>>();
        foreach (var step in input.GetProperty("steps").EnumerateArray())
        {
            var operand = T.CreateSaturating(ReadNumber(step[1]));
            switch (step[0].GetInt32())
            {
                case 0:
                    guards.Push(new(value, operand));
                    break;
                case 1:
                    var guard = new TemporaryChangeValue<T>();
                    guard.Set(value, operand);
                    guards.Push(guard);
                    break;
                case 2: guards.Pop().Dispose(); break;
                case 3: guards.Peek().Clear(); break;
                case 4: guards.Peek().UseOriginalValue(); break;
                case 5: guards.Peek().UseTemporaryValue(); break;
                case 6: guards.Peek().SetNewValue(operand); break;
                case 7: (guards.Count == 0 ? value : guards.Peek().Target!).Value = operand; break;
                default: throw new InvalidDataException("Unknown temporary change operation.");
            }
            values.Add(double.CreateChecked(value.Value));
        }
        while (guards.TryPop(out var pending))
        {
            pending.Dispose();
            values.Add(double.CreateChecked(value.Value));
        }
        return values;
    }

    private static double ReadNumber(JsonElement atom) => atom.ValueKind != JsonValueKind.String ? atom.GetDouble() : atom.GetString() switch
    {
        "NaN" => double.NaN, "inf" => double.PositiveInfinity, "-inf" => double.NegativeInfinity,
        _ => throw new InvalidDataException("Unknown floating-point fixture value."),
    };

    [Test]
    public async Task Should_release_the_previous_location_on_set_and_keep_clear_bound_for_explicit_writes()
    {
        var first = new StrongBox<bool>(false);
        var second = new StrongBox<bool>(true);
        var guard = new TemporaryChangeValue<bool>();
        guard.UseOriginalValue();
        guard.SetNewValue(true);
        guard.UseTemporaryValue();
        await Assert.That(guard.Target).IsNull();
        guard.Set(first, true);
        guard.Set(second, false);
        guard.Clear();
        guard.UseOriginalValue();
        await Assert.That(second.Value).IsTrue();
        guard.UseTemporaryValue();
        guard.Dispose();
        await Assert.That(second.Value).IsFalse();
        await Assert.That(first.Value).IsTrue();
        await Assert.That(guard.IsEnabled).IsFalse();
        await Assert.That(guard.Target).IsNull();
    }

    [Test]
    public async Task Should_keep_the_callers_component_equality_across_rebinding_and_reuse()
    {
        const long firstNan = 0x7ff8000000000011, secondNan = 0x7ff8000000000022;
        var firstValue = (X: BitConverter.Int64BitsToDouble(firstNan), Y: 5d);
        var secondValue = (X: BitConverter.Int64BitsToDouble(secondNan), Y: 5d);
        var first = new StrongBox<(double X, double Y)>(firstValue);
        var second = new StrongBox<(double X, double Y)>(secondValue);
        var scope = new TemporaryChangeValue<(double X, double Y)>((a, b) => a.X == b.X && a.Y == b.Y);
        scope.Set(first, secondValue);
        await Assert.That(BitConverter.DoubleToInt64Bits(first.Value.X)).IsEqualTo(secondNan);
        scope.Set(second, firstValue);
        await Assert.That(BitConverter.DoubleToInt64Bits(second.Value.X)).IsEqualTo(firstNan);
        scope.Dispose();
        await Assert.That(BitConverter.DoubleToInt64Bits(second.Value.X)).IsEqualTo(secondNan);
        scope.Set(first, firstValue);
        await Assert.That(BitConverter.DoubleToInt64Bits(first.Value.X)).IsEqualTo(firstNan);
        scope.Dispose();
        await Assert.That(BitConverter.DoubleToInt64Bits(first.Value.X)).IsEqualTo(secondNan);
    }

    [Test]
    public async Task Should_install_and_restore_distinct_nan_payloads_on_exception()
    {
        const long original = 0x7ff8000000000001, temporary = 0x7ff8000000000002;
        var target = new StrongBox<double>(BitConverter.Int64BitsToDouble(original));
        var seen = 0L;
        await Assert.That(() =>
        {
            using var scope = new TemporaryChangeValue<double>(target, BitConverter.Int64BitsToDouble(temporary));
            seen = BitConverter.DoubleToInt64Bits(target.Value);
            throw new InvalidOperationException("The operation unwound.");
        }).Throws<InvalidOperationException>();
        await Assert.That(seen).IsEqualTo(temporary);
        await Assert.That(BitConverter.DoubleToInt64Bits(target.Value)).IsEqualTo(original);
    }
}
