// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts error/site_scan.rs, error/phrase_sites.rs and error/stage_sites.rs.

using System.Text.RegularExpressions;

namespace TedToolkit.Geometry.Tests;

internal enum RustErrorScan { Bare, BlendPhrase, Stage }

internal readonly record struct RustErrorSite(int Line, string Via);

internal sealed partial class RustErrorSites
{
    private enum DefinitionKind { Function, Closure, Macro }
    private sealed record Definition(DefinitionKind Kind, string Name, int NameAt, int Start, int End,
        int ScopeStart, int ScopeEnd, string[] Parameters, bool Thin, bool Public, bool Helper);
    private sealed record Occurrence(int At, string Via, string[] Phrases, bool Wrapped = false, bool Pattern = false);
    private readonly record struct Token(string Text, int Start, int Line);

    private static readonly HashSet<string> PhraseVariants = ["Failed", "Missing", "InvalidValue", "Inconsistent",
        "BadIntersections", "NotConverged", "OutsideDomain", "NotWithinTolerance", "PassedOn"];
    private static readonly HashSet<string> StageAreas = ["BlendFailure", "BooleanFailure", "BSplineFailure", "CurveFailure",
        "GeomFailure", "IntersectFailure", "OffsetFailure"];
    private static readonly HashSet<string> PhraseHelpers = ["blend_failed", "blend_missing", "blend_invalid_value"];
    private static readonly HashSet<string> StageHelpers = ["boolean_stage_failed", "curve_stage_failed",
        "geom_stage_failed", "intersect_stage_failed", "offset_stage_failed"];
    private static readonly string[] BareTexts = ["SolidError::sm_err(", "SolidError::null_pointer(",
        "SolidError::Upstream {", "SolidError::nl_ser("];

    private readonly string _code;
    private readonly RustErrorScan _scan;
    private readonly Token[] _tokens;
    private readonly int[] _after;
    private readonly int[] _blockEnd;
    private readonly List<Definition> _definitions = [];

    private RustErrorSites(string code, RustErrorScan scan)
    {
        _code = code;
        _scan = scan;
        var list = new List<Token>();
        int line = 1, end = 0;
        foreach (Match m in TokenPattern().Matches(code))
        {
            line += code.AsSpan(end, m.Index - end).Count('\n');
            list.Add(new(m.Value, m.Index, line));
            end = m.Index + m.Length;
        }
        _tokens = list.ToArray();
        _after = new int[list.Count];
        _blockEnd = new int[list.Count];
        var groups = new Stack<int>();
        var block = list.Count;
        for (var i = list.Count - 1; i >= 0; i--)
        {
            var token = At(i);
            _after[i] = i + 1;
            if (token is ")" or "]" or "}")
                groups.Push(i);
            if (IsOpen(i))
                _after[i] = groups.TryPop(out var close) ? close + 1 : list.Count;
            _blockEnd[i] = block;
            if (token == "}") block = i;
            if (token == "{") block = _after[i] < list.Count ? _blockEnd[_after[i] - 1] : list.Count;
        }
    }

    internal static IReadOnlyList<RustErrorSite> Find(string libraryCode, RustErrorScan scan)
    {
        // The pinned library has large files without a single candidate. Avoid tokenizing them.
        var candidates = scan switch
        {
            RustErrorScan.Bare => BareTexts.Any(libraryCode.Contains),
            RustErrorScan.Stage => StageAreas.Any(libraryCode.Contains) || StageHelpers.Any(libraryCode.Contains),
            _ => libraryCode.Contains("BlendFailure", StringComparison.Ordinal) || PhraseHelpers.Any(libraryCode.Contains),
        };
        return candidates ? new RustErrorSites(libraryCode, scan).ReadSites() : [];
    }

    private string At(int i) => (uint)i < (uint)_tokens.Length ? _tokens[i].Text : "";
    private bool IsOpen(int i) => At(i) is "(" or "[" or "{";
    private bool IsIdentifier(int i) => At(i) is { Length: > 0 } s && (s[0] == '_' || char.IsAsciiLetter(s[0]));
    private int Skip(int i) => IsOpen(i) ? _after[i] : i + 1;

    private string[] Pieces(int start, int end, bool parameters = false)
    {
        var result = new List<string>();
        var from = start;
        for (var i = from; i <= end;)
        {
            if (i == end || At(i) == ",")
            {
                var text = string.Concat(_tokens.AsSpan(from, i - from).ToArray().Select(t => t.Text));
                if (parameters)
                {
                    var name = Enumerable.Range(from, i - from).TakeWhile(n => At(n) != ":")
                        .LastOrDefault(n => IsIdentifier(n), -1);
                    text = At(name);
                }
                if (text.Length > 0)
                    result.Add(text);
                from = ++i;
            }
            else i = Skip(i);
        }
        return result.ToArray();
    }

    private string[] Arguments(int open) => IsOpen(open) ? Pieces(open + 1, _after[open] - 1) : [];

    private bool Thin(int start, int end)
    {
        if (At(start) == "->")
        {
            var open = start + 1;
            while (open < end && At(open) != "{") open++;
            if (open < end && _after[open] == end) start = open;
        }
        if (start < end && At(start) == "{" && _after[start] == end) { start++; end--; }
        for (var i = start; i < end; i++)
            if (At(i) is "let" or "if" or "match" or "loop" or "while" or "for" or "return")
                return false;
        for (var i = start; i < end; i = Skip(i))
            if (At(i) == ";") return false;
        return true;
    }

    private void ReadDefinitions()
    {
        for (var i = 0; i < _tokens.Length; i++)
        {
            if (At(i) == "fn" && IsIdentifier(i + 1))
            {
                var name = i + 1;
                var args = name + 1;
                if (At(args) == "<")
                {
                    var depth = 1;
                    while (++args < _tokens.Length && depth > 0)
                    {
                        if (At(args) == "<") depth++;
                        if (At(args) == ">") depth--;
                        if (depth == 0) { args++; break; }
                    }
                }
                if (At(args) != "(") continue;
                var body = _after[args];
                while (body < _tokens.Length && At(body) is not ("{" or ";")) body = Skip(body);
                if (At(body) != "{") continue;
                var prefix = i;
                while (prefix > 0 && At(prefix - 1) is not (";" or "{" or "}")) prefix--;
                var visible = Enumerable.Range(prefix, i - prefix).Any(j => At(j) == "pub");
                var helper = _scan == RustErrorScan.BlendPhrase && PhraseHelpers.Contains(At(name)) ||
                    _scan == RustErrorScan.Stage && StageHelpers.Contains(At(name)) && InSolidErrorImpl(i);
                _definitions.Add(new(DefinitionKind.Function, At(name), name, body, _after[body], 0, _tokens.Length,
                    Pieces(args + 1, _after[args] - 1, true), Thin(body, _after[body]), visible, helper));
            }
            else if (At(i) == "let")
            {
                var name = At(i + 1) == "mut" ? i + 2 : i + 1;
                if (!IsIdentifier(name) || At(name + 1) != "=") continue;
                var open = At(name + 2) == "move" ? name + 3 : name + 2;
                if (At(open) is not ("||" or "|")) continue;
                var close = open;
                if (At(open) == "|") while (++close < _tokens.Length && At(close) != "|") { }
                if (close >= _tokens.Length) continue;
                var start = close + 1;
                var end = start;
                while (end < _tokens.Length && At(end) is not (";" or "}")) end = Skip(end);
                _definitions.Add(new(DefinitionKind.Closure, At(name), name, start, end,
                    end, _blockEnd[i], open == close ? [] : Pieces(open + 1, close, true), Thin(start, end), false, false));
            }
            else if (At(i) == "macro_rules" && At(i + 1) == "!" && IsIdentifier(i + 2) && IsOpen(i + 3))
            {
                var body = i + 3;
                var args = Enumerable.Range(body, _after[body] - body)
                    .Where(n => At(n) == "$" && IsIdentifier(n + 1) && At(n + 2) == ":").Select(n => At(n + 1)).ToArray();
                _definitions.Add(new(DefinitionKind.Macro, At(i + 2), i + 2, body, _after[body],
                    _after[body], _tokens.Length, args, true, false, false));
            }
        }
    }

    private bool InSolidErrorImpl(int i)
    {
        for (var n = i - 1; n >= 0; n--)
        {
            if (At(n) != "{" || _after[n] <= i) continue;
            var hasType = false;
            for (var j = n - 1; j >= 0 && At(j) is not ("{" or "}" or ";"); j--)
            {
                if (At(j) == "SolidError") hasType = true;
                if (At(j) == "impl") return hasType;
            }
            return false;
        }
        return false;
    }

    private IReadOnlyList<RustErrorSite> ReadSites()
    {
        var occurrences = FindOccurrences();
        if (occurrences.Count == 0) return [];
        ReadDefinitions();
        var queue = new Stack<Occurrence>(occurrences);
        var processed = new Dictionary<Definition, bool>();
        var result = new List<RustErrorSite>();
        while (queue.TryPop(out var site))
        {
            var enclosing = _definitions.Where(d => d.Start <= site.At && site.At < d.End)
                .OrderByDescending(d => d.Start).ToArray();
            if (_scan != RustErrorScan.BlendPhrase && enclosing.FirstOrDefault() is { Helper: true })
                continue;
            var (wrapper, param) = Forwarded(enclosing, site);
            if (wrapper is null)
            {
                result.Add(new(_tokens[site.At].Line, site.Via));
                continue;
            }
            if (wrapper.Helper) continue;
            if (!processed.TryGetValue(wrapper, out var wasCalled))
            {
                if (wrapper.Public)
                    throw new InvalidDataException($"{wrapper.Name} wraps {site.Via} and is visible outside its file");
                var calls = Calls(wrapper, param, site.Via).ToArray();
                wasCalled = calls.Length > 0;
                processed.Add(wrapper, wasCalled);
                foreach (var call in calls) queue.Push(call);
            }
            if (!wasCalled && _scan != RustErrorScan.BlendPhrase)
                result.Add(new(_tokens[site.At].Line, site.Via));
        }
        return result.OrderBy(s => s.Line).ThenBy(s => s.Via, StringComparer.Ordinal).ToArray();
    }

    private (Definition?, int) Forwarded(Definition[] enclosing, Occurrence site)
    {
        if (_scan != RustErrorScan.BlendPhrase)
        {
            var d = enclosing.FirstOrDefault();
            return (d is { Thin: true, Public: false } && !site.Pattern &&
                (!site.Wrapped || d.Kind == DefinitionKind.Macro) ? d : null, -1);
        }
        foreach (var d in enclosing)
        foreach (var phrase in site.Phrases)
        {
            var macro = d.Kind == DefinitionKind.Macro;
            var n = Array.IndexOf(d.Parameters, macro && phrase.StartsWith('$') ? phrase[1..] : phrase);
            if (n >= 0 && (!macro || phrase.StartsWith('$'))) return (d, macro ? -1 : n);
        }
        return (null, -1);
    }

    private IEnumerable<Occurrence> Calls(Definition d, int parameter, string cause)
    {
        for (var i = d.ScopeStart; i < d.ScopeEnd; i++)
        {
            if (i == d.NameAt || At(i) != d.Name) continue;
            var next = i + 1;
            if (d.Kind == DefinitionKind.Macro)
            {
                if (At(next++) != "!") continue;
            }
            else
            {
                if (At(i - 1) == "fn" || d.Kind == DefinitionKind.Closure && At(i - 1) is "." or "::" ||
                    At(i - 1) == "::" && At(i - 2) == "SolidError" || Rebound(d, i))
                    continue;
            }
            var args = Arguments(next);
            if (!IsOpen(next) && (_scan == RustErrorScan.BlendPhrase ||
                At(next) is not (")" or "," or ";") || At(i - 1) is "." or "::" or "|" or "fn" or "let" or
                    "mut" or "struct" or "enum" or "const" or "static" or "type" or "use" or "as" or "ref"))
                continue;
            var phrases = parameter >= 0 ? args.Skip(parameter).Take(1).ToArray() : args;
            yield return new(i, $"{d.Name} (wraps {cause})", phrases, true);
        }
    }

    private bool Rebound(Definition d, int at)
    {
        for (var i = d.ScopeStart; i < at; i++)
        {
            if (At(i) != "let" || _blockEnd[i] < at) continue;
            var name = At(i + 1) == "mut" ? i + 2 : i + 1;
            if (name < at && At(name) == d.Name) return true;
        }
        return false;
    }

    private List<Occurrence> FindOccurrences()
    {
        var result = new List<Occurrence>();
        var patterns = new List<(int Start, int End)>();
        var useEnd = -1;
        for (var i = 0; i < _tokens.Length; i++)
        {
            if (At(i) == "use")
            {
                useEnd = i + 1;
                while (useEnd < _tokens.Length && At(useEnd) != ";") useEnd++;
            }
            if (At(i) == "matches" && At(i + 1) == "!" && IsOpen(i + 2))
            {
                var end = _after[i + 2] - 1;
                var comma = i + 3;
                while (comma < end && At(comma) != ",") comma = Skip(comma);
                var guard = comma + 1;
                while (guard < end && At(guard) != "if") guard = Skip(guard);
                patterns.Add((comma, guard));
            }
            var area = At(i);
            var helper = _scan == RustErrorScan.BlendPhrase ? PhraseHelpers.Contains(area) :
                _scan == RustErrorScan.Stage && StageHelpers.Contains(area) && At(i - 1) == "::" && At(i - 2) is "SolidError" or "Self";
            if (helper && At(i - 1) != "fn")
            {
                var args = Arguments(i + 1);
                var p = _scan == RustErrorScan.BlendPhrase ? 1 : area == "boolean_stage_failed" ? 2 : -1;
                result.Add(new(i, area, p < 0 ? [] : args.Skip(p).Take(1).ToArray()));
            }
            if (_scan == RustErrorScan.Bare)
            {
                if (!area.EndsWith("SolidError", StringComparison.Ordinal)) continue;
                var start = _tokens[i].Start + area.Length - "SolidError".Length;
                foreach (var bare in BareTexts)
                    if (_code.AsSpan(start).StartsWith(bare, StringComparison.Ordinal))
                        result.Add(new(i, bare.TrimEnd('(', '{', ' '), [], Pattern: InPattern(i, i + 3, patterns)));
                continue;
            }
            if (!(_scan == RustErrorScan.Stage ? StageAreas.Contains(area) : area == "BlendFailure")) continue;
            var variant = At(i + 2);
            var counted = At(i + 1) == "::" && _tokens[i + 1].Start == _tokens[i].Start + area.Length &&
                i + 2 < _tokens.Length && _tokens[i + 2].Start == _tokens[i + 1].Start + 2 &&
                (_scan == RustErrorScan.Stage ? variant == "StageFailed" : PhraseVariants.Contains(variant));
            if (i < useEnd && (counted || At(i + 1) == "as" || At(i + 1) == "::" && variant == "*"))
                throw new InvalidDataException($"A use imports a counted variant, alias or glob for {area} at line {_tokens[i].Line}");
            if (!counted || InPattern(i, i + 3, patterns)) continue;
            var fields = Arguments(i + 3);
            var phrases = At(i + 3) == "{" ? fields.Where(s => s.StartsWith("what:", StringComparison.Ordinal) || s == "what")
                .Select(s => s.StartsWith("what:", StringComparison.Ordinal) ? s[5..] : s).ToArray() : fields.Take(1).ToArray();
            result.Add(new(i, area + "::" + variant, phrases));
        }
        return result;
    }

    private bool InPattern(int i, int open, List<(int Start, int End)> patterns)
    {
        if (patterns.Any(p => p.Start <= i && i < p.End)) return true;
        var tail = open;
        if (IsOpen(open))
        {
            if (Arguments(open).Any(a => a is "_" or ".." || a.EndsWith(":_", StringComparison.Ordinal))) return true;
            tail = _after[open];
        }
        while (At(tail) is ")" or "]") tail++;
        return At(tail) is "=>" or "=" or "|" or "if";
    }

    [GeneratedRegex(@"[A-Za-z0-9_]+|::|->|=>|==|\|\||&&|\.\.|[^\s]")]
    private static partial Regex TokenPattern();
}
