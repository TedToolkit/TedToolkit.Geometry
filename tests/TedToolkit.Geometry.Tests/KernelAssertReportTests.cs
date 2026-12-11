// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned geom.assert_array golden driver and its saved inputs.

using System.Globalization;
using System.Text;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelAssertReportTests
{
    [Test]
    public async Task Should_match_all_original_label_reports_and_saved_sequences()
    {
        var fixtures = new Dictionary<string, JsonElement>(StringComparer.Ordinal);
        foreach (var file in new[] { "solidcore-assert-cases.json", "solidcore-assert-fuzz.json" })
        {
            using var cases = JsonDocument.Parse(File.ReadAllBytes(Reference(file)));
            foreach (var item in cases.RootElement.GetProperty("cases").EnumerateArray())
                fixtures.Add(item.GetProperty("name").GetString()!, item.GetProperty("inputs").Clone());
        }

        var tables = 0;
        var reports = 0;
        var sequences = 0;
        foreach (var line in File.ReadLines(Reference("solidcore-assert-goldens.jsonl")))
        {
            using var document = JsonDocument.Parse(line);
            var result = document.RootElement;
            if (!result.TryGetProperty("case", out var caseName))
                continue;
            var name = caseName.GetString()!;
            if (fixtures.Remove(name, out var inputs))
            {
                if (inputs.GetProperty("op").GetString() == "sequence")
                {
                    await CheckSequence(name, inputs.GetProperty("ops"), result.GetProperty("ints"));
                    sequences++;
                }
                else
                {
                    var report = new KernelAssertReport(ReadSpec(inputs.GetProperty("spec"), true));
                    if (inputs.TryGetProperty("set_value", out var value) && value.ValueKind == JsonValueKind.Number)
                        report.Value = value.GetDouble();
                    if (inputs.TryGetProperty("owner_param", out var param) && param.ValueKind == JsonValueKind.Array)
                        report.OwnerParameter = new(param[0].GetDouble(), param[1].GetDouble());
                    await CheckReport(name, report, result);
                    reports++;
                }
            }
            else if (name.StartsWith("table_", StringComparison.Ordinal))
            {
                var fields = name.Split('_');
                var code = long.Parse(fields[1], CultureInfo.InvariantCulture);
                var spec = new KernelAssertReportSpec
                {
                    Reporter = 1, Owner = 1, OwnerType = code, OtherTypeName = "NULL", ReportingType = code,
                    ListIndex = ulong.Parse(fields[2], CultureInfo.InvariantCulture), TestIndex = ulong.Parse(fields[3], CultureInfo.InvariantCulture),
                    Tolerance = 0, Value = 0,
                };
                await CheckReport(name, new KernelAssertReport(spec), result);
                tables++;
            }
        }
        await Assert.That(fixtures.Count).IsEqualTo(0);
        await Assert.That(reports).IsEqualTo(12);
        await Assert.That(sequences).IsEqualTo(4);
        await Assert.That(tables).IsEqualTo(720);
    }

    [Test]
    public async Task Duplicate_identity_and_reporter_search_should_follow_their_respective_object_fields()
    {
        var spec = new KernelAssertReportSpec { ReportingType = 16011, TestIndex = 21, Reporter = 5, Owner = 7 };
        var warning = new KernelAssertReport(spec);
        var duplicate = new KernelAssertReport(spec with { Reporter = 9, Message = "Another report", Tolerance = 4 }) { Value = 5 };
        var passed = new KernelAssertReport(spec) { Passed = true };
        var pair = new KernelAssertReport(spec with { Other = 0 });
        var set = new KernelAssertReportSet();
        await Assert.That(warning.IsWarning).IsTrue();
        await Assert.That(warning.Passed).IsFalse();
        await Assert.That(duplicate == warning).IsTrue();
        await Assert.That(set.Add(warning)).IsTrue();
        await Assert.That(set.Add(duplicate)).IsFalse();
        await Assert.That(set.Add(passed)).IsTrue();
        await Assert.That(set.Add(pair)).IsTrue();
        await Assert.That(set.Contains(duplicate)).IsTrue();
        await Assert.That(set.Find(9, 21, 16011, 7, null)).IsNull();
        await Assert.That(set.Find(5, 21, 16011, 7, null)).IsEqualTo((int?)0);
        await Assert.That(set.Find(5, 21, 16011, 7, 0)).IsEqualTo((int?)2);
        await Assert.That(ReferenceEquals(set.RemoveAt(0), warning)).IsTrue();
        await Assert.That(set.LastAdd).IsTrue();
        await Assert.That(set.Contains(duplicate)).IsFalse();
        await Assert.That(set.Add(duplicate)).IsTrue();
        await Assert.That(set.Find(9, 21, 16011, 7, null)).IsEqualTo((int?)2);
        await Assert.That(set.Get(-1)).IsNull();
        await Assert.That(set.RemoveAt(3)).IsNull();
        await Assert.That(new KernelAssertReport(spec with { TestIndex = 20 }).IsWarning).IsFalse();
        await Assert.That(() => new KernelAssertReport(spec with { TestIndex = ulong.MaxValue })).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Log_should_distinguish_missing_values_and_match_native_significant_digits()
    {
        var spec = new KernelAssertReportSpec { ReportingType = 14021, Message = "check" };
        await Assert.That(new KernelAssertReport(spec).FormatLogMessage()).IsEqualTo("check");
        await Assert.That(new KernelAssertReport(spec with { Tolerance = 1e-6 }).FormatLogMessage()).IsEqualTo("check (tolerance= 1e-06)");
        await Assert.That(new KernelAssertReport(spec with { Tolerance = 1e-6, Value = .5 }).FormatLogMessage())
            .IsEqualTo("check (offset=   0.5, tolerance= 1e-06)");
        var report = new KernelAssertReport(spec);
        foreach (var (number, text) in new (double, string)[]
                 {
                     (-0d, "    -0"), (1e-5, " 1e-05"), (.0001, "0.0001"), (123456789, "1.2345679e+08"),
                     (12345678, "12345678"), (-2.5, "  -2.5"), (1d / 3, "0.33333333"), (double.PositiveInfinity, "   inf"),
                     (double.NegativeInfinity, "  -inf"), (double.Abs(double.NaN), "   nan"), (double.CopySign(double.NaN, -1), "  -nan")
                 })
        {
            report.Value = number;
            await Assert.That(report.FormatLogMessage()).IsEqualTo($"check (offset={text})");
        }
        var custom = new KernelAssertReport(spec with { Message = "" }, [new(KernelAssertCategory.Unknown, "custom", null, "file")]);
        await Assert.That(custom.FormatLogMessage()).IsEqualTo("?");
        await Assert.That(custom.MessageForFile).IsEqualTo("file");
    }

    private static async Task CheckSequence(string name, JsonElement operations, JsonElement expected)
    {
        var set = new KernelAssertReportSet();
        var results = new List<long>();
        var lastAdd = new List<long>();
        foreach (var operation in operations.EnumerateArray())
        {
            var (key, data) = (operation.EnumerateObject().First().Name, operation.EnumerateObject().First().Value);
            var result = false;
            if (key == "set_last_add")
                set.LastAdd = data.GetBoolean();
            else
            {
                // The native sequence harness omits message and type names, including invalid name indices.
                var report = new KernelAssertReport(ReadSpec(data, false));
                result = key == "add" ? set.Add(report) : set.Contains(report);
            }
            results.Add(result ? 1 : 0);
            lastAdd.Add(set.LastAdd ? 1 : 0);
        }
        await CheckIntegers(name + " count", expected.GetProperty("n_results"), [results.Count]);
        await CheckIntegers(name + " results", expected.GetProperty("results"), results.ToArray());
        await CheckIntegers(name + " flags", expected.GetProperty("last_add"), lastAdd.ToArray());
        await CheckIntegers(name + " ordered reports", expected.GetProperty("elems"), set.Reports.SelectMany(ReportIntegers).ToArray());
    }

    private static KernelAssertReportSpec ReadSpec(JsonElement spec, bool useNames)
    {
        long Number(string name) => spec.TryGetProperty(name, out var v) ? v.GetInt64() : 0;
        ulong? Key(string name) => Number(name) is var key && key != 0 ? unchecked((ulong)key) : null;
        string? TypeName(string name) => useNames && spec.TryGetProperty(name, out var v) && v.ValueKind == JsonValueKind.Number
            ? TypeNames[v.GetInt32()] : null;
        return new()
        {
            Reporter = Key("reporter"), Owner = Key("owner"), Other = Key("other"), OwnerType = Number("owner_type"),
            OtherType = Number("other_type"), OwnerTypeName = TypeName("owner_ts"), OtherTypeName = TypeName("other_ts"),
            ReportingType = Number("test_class"), ListIndex = (ulong)Number("list_index"), TestIndex = (ulong)Number("test_index"),
            Tolerance = spec.TryGetProperty("tol", out var tolerance) ? Math.Abs(tolerance.GetDouble()) : KernelAssertReport.Undefined,
            Value = spec.TryGetProperty("value", out var value) ? value.GetDouble() : KernelAssertReport.Undefined,
            Message = useNames && spec.TryGetProperty("message", out var message) ? message.GetString() : null,
        };
    }

    private static readonly string[] TypeNames = ["SmCircle", "SmBrep", "NULL", "", "SmFace", "Sm Edge use"];
    private static string Reference(string file) => Path.Combine(AppContext.BaseDirectory, "Reference", file);

    private static long[] ReportIntegers(KernelAssertReport r) =>
    [
        r.Passed ? 1L : 0, unchecked((long)(r.Spec.Reporter ?? 0)), r.Spec.ReportingType, (long)r.Spec.ListIndex, (long)r.Spec.TestIndex,
        (long)r.Category, unchecked((long)(r.Spec.Owner ?? 0)), r.Spec.OwnerType, unchecked((long)(r.Spec.Other ?? 0)), r.Spec.OtherType,
    ];

    private static async Task CheckReport(string name, KernelAssertReport report, JsonElement result)
    {
        var expected = result.GetProperty("ints");
        var spec = report.Spec;
        await CheckIntegers(name + " list length", expected.GetProperty("list_len"), [KernelAssertLabels.Get(spec.ReportingType, spec.ListIndex).Length]);
        await CheckIntegers(name + " report", expected.GetProperty("r"), ReportIntegers(report));
        await CheckText("name", report.Name);
        await CheckText("message", report.Message);
        await CheckText("message_for_file", report.MessageForFile);
        await CheckText("owner_type_string", spec.OwnerTypeName);
        await CheckText("other_type_string", spec.OtherTypeName);
        var values = new[] { spec.Tolerance, report.Value, report.OwnerParameter.X, report.OwnerParameter.Y,
            report.OtherParameter.X, report.OtherParameter.Y, report.Distance };
        var savedBits = result.GetProperty("values").GetProperty("d").EnumerateArray().Select(n => BitConverter.DoubleToInt64Bits(n.GetDouble()));
        await Assert.That(values.Select(BitConverter.DoubleToInt64Bits).SequenceEqual(savedBits)).IsTrue().Because(name);
        Task CheckText(string key, string? value) => CheckIntegers(name + " " + key, expected.GetProperty(key),
            value is null ? [-1L] : Encoding.UTF8.GetBytes(value).Select(b => (long)b).ToArray());
    }

    private static async Task CheckIntegers(string name, JsonElement expected, long[] values)
    {
        if (expected.ValueKind == JsonValueKind.Array)
        {
            await Assert.That(values.SequenceEqual(expected.EnumerateArray().Select(n => n.GetInt64()))).IsTrue().Because(name);
            return;
        }
        await Assert.That(values.Length).IsEqualTo(expected.GetProperty("n").GetInt32()).Because(name);
        var blocks = expected.GetProperty("blocks");
        var index = 0;
        foreach (var block in values.Chunk(256))
        {
            long sum = 0, weighted = 0;
            for (var j = 0; j < block.Length; j++)
            {
                sum = unchecked(sum + block[j]);
                weighted = unchecked(weighted + (j + 1L) * block[j]);
            }
            await Assert.That(sum).IsEqualTo(blocks[index][0].GetInt64()).Because(name);
            await Assert.That(weighted).IsEqualTo(blocks[index++][1].GetInt64()).Because(name);
        }
        await Assert.That(index).IsEqualTo(blocks.GetArrayLength()).Because(name);
    }
}
