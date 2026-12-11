// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Runs the checked-in scanner examples against the C# port of the test-only error ratchets.

using System.Security.Cryptography;
using System.Text;

namespace TedToolkit.Geometry.Tests;

internal sealed class RustErrorScanTests
{
    private static readonly string Root = Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-error-scan");

    private static string NativeSource(string file, string digest)
    {
        var text = File.ReadAllText(Path.Combine(Root, "inputs", file)).Replace("\r\n", "\n", StringComparison.Ordinal);
        var actual = System.Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(text)));
        if (actual != digest) throw new InvalidDataException($"Pinned {file} has digest {actual}.");
        return text;
    }

    private static string Bare => NativeSource("bare_scan.rs", "B74E4DB067A37FA011D1FAE56AD9A110041FE625857412CD3D9055866A9B3796");
    private static string StageExamples => NativeSource("site_scan.rs", "1F2D631A4D378B6EEA943D1C9AB2E4A867FF41707BCCB115F01259B0BDAD131C");
    private static string Phrase => NativeSource("phrase_sites.rs", "6A64C570107759E9A0B9723F5A59D9B14EFCDC2C43C374355BCC7447141200CF");

    private static string Fixture(string source, string function, string opening, string closing)
    {
        var start = source.IndexOf("fn " + function + "()", StringComparison.Ordinal);
        if (start < 0) throw new InvalidDataException(function);
        start = source.IndexOf(opening, start, StringComparison.Ordinal);
        if (start < 0) throw new InvalidDataException(opening);
        start += opening.Length;
        var end = source.IndexOf(closing, start, StringComparison.Ordinal);
        return end < 0 ? throw new InvalidDataException(closing) : source[start..end];
    }

    private static string[] Lines(string source, RustErrorScan scan) =>
        RustErrorSites.Find(new RustLibrarySource(source).Code, scan).Select(s => $"{s.Line} {s.Via}").ToArray();

    [Test]
    public async Task Should_mask_test_items_comments_literals_and_lifetimes_at_native_offsets()
    {
        var input = Fixture(Bare, "library_code_sees_past_every_test_item", "r##\"", "\n\"##")
            .Replace("{B}", "SolidError::sm_err(OP)", StringComparison.Ordinal)
            .Replace("{{", "{", StringComparison.Ordinal).Replace("}}", "}", StringComparison.Ordinal) + "\n";
        foreach (var text in new[] { input, input.Replace("\n", "\r\n", StringComparison.Ordinal) })
        {
            var unit = new RustLibrarySource(text);
            await Assert.That(unit.TestModules.SequenceEqual(["exact"])).IsTrue();
            await Assert.That(unit.Text.Contains("a string SolidError::sm_err(OP)", StringComparison.Ordinal)).IsTrue();
            await Assert.That(unit.Text.Contains("fn t()", StringComparison.Ordinal)).IsFalse();
            await Assert.That(unit.Code.Count(c => c == '{')).IsEqualTo(unit.Code.Count(c => c == '}'));
            await Assert.That(Encoding.UTF8.GetByteCount(unit.Code)).IsEqualTo(Encoding.UTF8.GetByteCount(input));
            await Assert.That(RustErrorSites.Find(unit.Code, RustErrorScan.Bare).Select(s => s.Via).SequenceEqual(
                ["SolidError::sm_err", "SolidError::null_pointer", "SolidError::Upstream", "SolidError::nl_ser"])).IsTrue();
        }
        var unicode = "fn x<'a>(b: &'a str) { let a = ('😃', b'{', '\\u{7b}', '\\x7b'); Sold(); } // é\n";
        var stripped = new RustLibrarySource(unicode).Code;
        await Assert.That(Encoding.UTF8.GetByteCount(stripped)).IsEqualTo(Encoding.UTF8.GetByteCount(unicode));
        await Assert.That(stripped.Contains("fn x<'a>(b: &'a str)", StringComparison.Ordinal)).IsTrue();
        await Assert.That(new RustLibrarySource("#![cfg(test)]\nfn x() { SolidError::sm_err(OP) }").Code.Trim()).IsEmpty();
    }

    [Test]
    public async Task Should_replay_each_bare_status_and_phrase_wrapper_at_its_native_line()
    {
        var bare = Fixture(Bare, "a_local_wrapper_counts_at_each_call", "let fixture = r\"", "\n\";");
        var expected = new[] {
            "7 ner (wraps SolidError::null_pointer)", "10 SolidError::sm_err", "13 SolidError::Upstream",
            "17 err (wraps SolidError::sm_err)", "17 err (wraps SolidError::sm_err)",
            "17 sm_err (wraps SolidError::sm_err)", "17 sm_err (wraps SolidError::sm_err)",
            "17 sm_err_of (wraps SolidError::sm_err)", "18 ner (wraps SolidError::null_pointer)",
            "21 bare (wraps SolidError::nl_ser)", "22 SolidError::sm_err", "24 SolidError::sm_err",
        };
        var actual = Lines(bare, RustErrorScan.Bare);
        await Assert.That(actual.SequenceEqual(expected)).IsTrue().Because(string.Join("\n", actual));
        var phrase = Fixture(Phrase, "the_scan_counts_sites_not_patterns_or_wrappers", "let fixture = r#\"", "\n\"#;");
        var phrases = Lines(phrase, RustErrorScan.BlendPhrase);
        await Assert.That(phrases.SequenceEqual(new[] {
            "2 BlendFailure::Failed", "3 blend_missing", "10 wrap (wraps blend_failed)", "10 wrap (wraps blend_failed)",
            "13 nul (wraps blend_missing)", "14 nul (wraps blend_missing)", "16 blend_failed",
            "18 null (wraps blend_missing)", "20 outer (wraps wrap (wraps blend_failed))",
            "21 BlendFailure::PassedOn", "22 blend_missing",
        })).IsTrue().Because(string.Join("\n", phrases));
        await Assert.That(() => Lines("pub fn fail(what: &'static str) -> E { SolidError::blend_failed(OP, what) }",
            RustErrorScan.BlendPhrase)).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_count_stage_values_guards_and_shadowed_calls_at_the_pinned_lines()
    {
        var samples = new Dictionary<string, string[]>
        {
            ["a_matches_pattern_is_excluded_with_any_delimiter_up_to_its_guard"] = ["4 CurveFailure::StageFailed"],
            ["a_closure_shadowed_by_a_new_binding_is_not_called_after_it"] =
                ["4 err (wraps CurveFailure::StageFailed)", "9 err (wraps CurveFailure::StageFailed)"],
            ["a_wrapper_passed_by_name_is_a_site"] =
                ["5 fail (wraps CurveFailure::StageFailed)", "6 stage (wraps CurveFailure::StageFailed)", "8 stage (wraps CurveFailure::StageFailed)"],
            ["a_let_of_the_same_name_hides_a_wrapper_fn"] = ["8 missing (wraps CurveFailure::StageFailed)"],
            ["a_free_fn_named_as_a_helper_is_a_wrapper"] =
                ["3 curve_stage_failed (wraps CurveFailure::StageFailed)", "3 curve_stage_failed (wraps CurveFailure::StageFailed)", "9 curve_stage_failed"],
        };
        foreach (var (function, expected) in samples)
        {
            var input = Fixture(StageExamples, function, "let fixture = \"", "\n\";").Replace("\\\"", "\"", StringComparison.Ordinal);
            var actual = Lines(input, RustErrorScan.Stage);
            await Assert.That(actual.SequenceEqual(expected)).IsTrue().Because($"{function}: {string.Join("\n", actual)}");
        }
        foreach (var use in new[] { "use crate::CurveFailure as CF;", "use crate::CurveFailure::*;", "use crate::CurveFailure::StageFailed;" })
            await Assert.That(() => Lines(use, RustErrorScan.Stage)).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_scan_native_configurations_and_the_pinned_production_mass_area()
    {
        var stage = NativeSource("stage_sites.rs", "75D0AD3DD6F6E0117403C2939306FD60BB46ADAE4A6788577A0A269CBF87698E");
        var root = Path.Combine(Root, "production");
        var files = RustLibrarySource.LibraryFiles(root, 5);
        await Assert.That(files.Keys.SequenceEqual(new[] {
            "mass.rs", "mass/enclosure.rs", "mass/integrator.rs", "mass/integrator/properties.rs", "mass/loop_area.rs",
        })).IsTrue();
        foreach (var scan in Enum.GetValues<RustErrorScan>())
            await Assert.That(RustSitePins.Find(files, scan).Count).IsEqualTo(0);
        var config = new RustLibrarySource(stage).Code;
        await Assert.That(config.Contains("const STAGE: Scan", StringComparison.Ordinal)).IsTrue();
        await Assert.That(config.Contains("fn the_unreviewed_stage_failure_sites_only_shrink", StringComparison.Ordinal)).IsFalse();

        // Exercise every stage constructor and qualified helper named in the pinned configuration.
        var names = System.Text.RegularExpressions.Regex.Matches(stage, """Builder::Variant\("(\w+)", "StageFailed"\)""");
        var helpers = System.Text.RegularExpressions.Regex.Matches(stage, """Builder::Method\("(\w+)", """);
        var lines = names.Select(m => m.Groups[1].Value + "::StageFailed").Concat(
            helpers.Select(m => "Self::" + m.Groups[1].Value + "(OP)")).ToArray();
        var found = Lines(string.Join(";\n", lines), RustErrorScan.Stage);
        await Assert.That(names.Count).IsEqualTo(7);
        await Assert.That(helpers.Count).IsEqualTo(5);
        await Assert.That(found.Length).IsEqualTo(12);
        for (var i = 0; i < lines.Length; i++)
            await Assert.That(found[i]).IsEqualTo($"{i + 1} " + lines[i].Replace("Self::", "").Replace("(OP)", ""));

        if (Environment.GetEnvironmentVariable("TEDTOOLKIT_SOLIDCORE_ERROR_CRATES") is { Length: > 0 } crates)
            RustSitePins.CheckCrates(crates);
    }

    [Test]
    public async Task Should_report_per_file_pin_changes_even_when_the_total_is_unchanged()
    {
        var temp = Directory.CreateTempSubdirectory("solidcore-error-sites-");
        try
        {
            var pins = Path.Combine(temp.FullName, "pins");
            var src = temp.CreateSubdirectory("src").FullName;
            var original = Fixture(StageExamples, "a_matches_pattern_is_excluded_with_any_delimiter_up_to_its_guard",
                "let fixture = \"", "\n\";");
            File.WriteAllText(Path.Combine(src, "lib.rs"), "pub mod a;\npub mod b;\n#[cfg(test)] pub(crate) mod hidden;");
            File.WriteAllText(Path.Combine(src, "a.rs"), original);
            File.WriteAllText(Path.Combine(src, "b.rs"), "");
            File.WriteAllText(Path.Combine(src, "hidden.rs"), original);
            Directory.CreateDirectory(Path.Combine(src, "hidden"));
            File.WriteAllText(Path.Combine(src, "hidden", "sub.rs"), original);
            var files = RustLibrarySource.LibraryFiles(src);
            await Assert.That(files.Keys.SequenceEqual(new[] { "a.rs", "b.rs", "lib.rs" })).IsTrue();
            var first = RustSitePins.Find(files, RustErrorScan.Stage);
            var missing = Failure(() => RustSitePins.Check("stage", pins, first));
            await Assert.That(missing.Contains("create a.rs.pin holding 1", StringComparison.Ordinal)).IsTrue();
            var dir = Directory.CreateDirectory(Path.Combine(pins, "stage")).FullName;
            var pin = Path.Combine(dir, "a.rs.pin");
            File.WriteAllText(pin, "1\n");
            RustSitePins.Check("stage", pins, first);
            File.WriteAllText(Path.Combine(src, "a.rs"), original.Replace("accepts(CurveFailure::StageFailed)", "true", StringComparison.Ordinal));
            File.WriteAllText(Path.Combine(src, "b.rs"), original);
            var moved = RustSitePins.Find(RustLibrarySource.LibraryFiles(src), RustErrorScan.Stage);
            var difference = Failure(() => RustSitePins.Check("stage", pins, moved));
            foreach (var fragment in new[] { "pinned 1, found 1", "the total is unchanged", "delete a.rs.pin (was 1)",
                "create b.rs.pin holding 1", "b.rs:4  CurveFailure::StageFailed" })
                await Assert.That(difference.Contains(fragment, StringComparison.Ordinal)).IsTrue().Because(difference);
            File.WriteAllText(pin, "2");
            await Assert.That(Failure(() => RustSitePins.Check("stage", pins, first)).Contains("a.rs.pin: 2 -> 1", StringComparison.Ordinal)).IsTrue();
            File.WriteAllText(pin, "0");
            await Assert.That(() => RustSitePins.Read(dir)).Throws<InvalidDataException>();
            File.WriteAllText(pin, "bad");
            await Assert.That(() => RustSitePins.Read(dir)).Throws<InvalidDataException>();
            File.Move(pin, Path.Combine(dir, "a.rs"));
            await Assert.That(() => RustSitePins.Read(dir)).Throws<InvalidDataException>();
        }
        finally { temp.Delete(true); }
    }

    [Test]
    public async Task Should_preserve_the_native_text_rules_and_typed_closure_body()
    {
        var stages = Lines("fn x(){ let _=CurveFailure :: StageFailed; }", RustErrorScan.Stage);
        await Assert.That(stages.Length).IsEqualTo(0);
        var bare = Lines("fn x(){ let _=AliasSolidError::sm_err(OP); }", RustErrorScan.Bare);
        await Assert.That(bare.SequenceEqual(["1 SolidError::sm_err"])).IsTrue();
        var closure = "fn x(){ let err = || -> E { touch(); SolidError::sm_err(OP) }; err(); err(); }";
        await Assert.That(Lines(closure, RustErrorScan.Bare).SequenceEqual(["1 SolidError::sm_err"])).IsTrue();
    }
    private static string Failure(Action check)
    {
        try { check(); }
        catch (InvalidDataException ex) { return ex.Message; }
        throw new InvalidOperationException("A changed file count must produce its pin report.");
    }
}
