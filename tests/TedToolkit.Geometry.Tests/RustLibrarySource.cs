// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts library_code, library_text and library_files_at from error/bare_scan.rs.

using System.Text;
using System.Text.RegularExpressions;

namespace TedToolkit.Geometry.Tests;

/// <summary>Preserves UTF-8 offsets and lines while separating pinned Rust library code from its tests.</summary>
internal sealed partial class RustLibrarySource
{
    internal string Code { get; }
    internal string Text { get; }
    internal IReadOnlyList<string> TestModules { get; }

    internal RustLibrarySource(string source)
    {
        var original = Encoding.UTF8.GetBytes(source.Replace("\r\n", "\n", StringComparison.Ordinal));
        var code = (byte[])original.Clone();
        MaskLiterals(code);
        var lexical = Encoding.Latin1.GetString(code);
        var modules = new List<string>();
        for (var i = lexical.IndexOf('#'); i >= 0; i = lexical.IndexOf('#', i))
        {
            var start = i++;
            var inner = i < lexical.Length && lexical[i] == '!';
            if (inner)
                i++;
            if (i >= lexical.Length || lexical[i] != '[')
                continue;
            var end = MatchClose(lexical, i);
            var cfg = Whitespace().Replace(lexical[(i + 1)..Math.Max(i + 1, end - 1)], "");
            if (!(cfg is "cfg(test)" or "cfg(all(test))" || cfg.StartsWith("cfg(all(test,", StringComparison.Ordinal)))
                continue;
            if (inner)
            {
                Blank(code, 0, code.Length);
                Blank(original, 0, original.Length);
                break;
            }
            var body = SkipAttributes(lexical, end);
            end = ItemEnd(lexical, body);
            var module = OutOfLineModule().Match(lexical[body..end]);
            if (module.Success)
                modules.Add(module.Groups[1].Value);
            Blank(code, start, end);
            Blank(original, start, end);
            i = end;
        }
        Code = Encoding.UTF8.GetString(code);
        Text = Encoding.UTF8.GetString(original);
        TestModules = modules;
    }

    internal static SortedDictionary<string, RustLibrarySource> LibraryFiles(string root, int minimum = 0)
    {
        var files = new SortedDictionary<string, RustLibrarySource>(StringComparer.Ordinal);
        var excluded = new HashSet<string>(StringComparer.Ordinal);
        foreach (var path in Directory.EnumerateFiles(root, "*.rs", SearchOption.AllDirectories))
        {
            var relative = Path.GetRelativePath(root, path).Replace('\\', '/');
            var unit = new RustLibrarySource(File.ReadAllText(path));
            files.Add(relative, unit);
            var stem = relative[..^3];
            var parent = stem switch
            {
                "lib" or "main" => "",
                _ when stem.EndsWith("/mod", StringComparison.Ordinal) => stem[..^3],
                _ => stem + "/",
            };
            foreach (var name in unit.TestModules)
                excluded.Add(parent + name);
        }
        if (files.Count < minimum)
            throw new InvalidDataException($"Expected at least {minimum} Rust files under {root}, found {files.Count}.");
        foreach (var relative in files.Keys.ToArray())
        {
            var stem = relative[..^3];
            if (relative.EndsWith("/tests.rs", StringComparison.Ordinal) || relative.EndsWith("_tests.rs", StringComparison.Ordinal) ||
                relative.Contains("/tests/", StringComparison.Ordinal) ||
                excluded.Any(m => stem == m || stem.StartsWith(m + "/", StringComparison.Ordinal)))
                files.Remove(relative);
        }
        return files;
    }

    private static int SkipAttributes(string s, int i)
    {
        while (i < s.Length)
        {
            if (char.IsAscii(s[i]) && char.IsWhiteSpace(s[i]))
                i++;
            else if (s.AsSpan(i).StartsWith("#["))
                i = MatchClose(s, i + 1);
            else
                break;
        }
        return i;
    }

    internal static int MatchClose(string text, int open)
    {
        var depth = 0;
        for (var i = open; i < text.Length; i++)
        {
            if (text[i] is '(' or '[' or '{')
                depth++;
            else if (text[i] is ')' or ']' or '}' && --depth <= 0)
                return i + 1;
        }
        return text.Length;
    }

    private static int ItemEnd(string s, int start)
    {
        for (var i = start; i < s.Length; i++)
        {
            switch (s[i])
            {
                case '{': return MatchClose(s, i);
                case '(' or '[': i = MatchClose(s, i) - 1; break;
                case ';' or ',': return i + 1;
                case ')' or ']' or '}': return i;
            }
        }
        return s.Length;
    }

    private static void MaskLiterals(byte[] bytes)
    {
        // Latin-1 gives each original UTF-8 byte one addressable character.
        var s = Encoding.Latin1.GetString(bytes);
        for (var i = 0; i < s.Length;)
        {
            var start = i;
            var c = s[i++];
            if (c == '/' && i < s.Length && s[i] == '/')
            {
                i = s.IndexOf('\n', i);
                if (i < 0) i = s.Length;
                Blank(bytes, start, i);
            }
            else if (c == '/' && i < s.Length && s[i] == '*')
            {
                var depth = 1;
                for (i++; i < s.Length && depth > 0;)
                {
                    if (s.AsSpan(i).StartsWith("/*")) { depth++; i += 2; }
                    else if (s.AsSpan(i).StartsWith("*/")) { depth--; i += 2; }
                    else i++;
                }
                Blank(bytes, start, i);
            }
            else if (c is 'r' or 'b' && (start == 0 || !Identifier(s[start - 1])) &&
                RawOpening(s, start, out var body, out var hashes))
            {
                var closer = "\"" + new string('#', hashes);
                var end = s.IndexOf(closer, body, StringComparison.Ordinal);
                Blank(bytes, body, end < 0 ? Math.Max(body, s.Length - closer.Length) : end);
                i = end < 0 ? s.Length : end + closer.Length;
            }
            else if (c == '"')
            {
                var contentStart = i;
                while (i < s.Length && s[i] != '"')
                    i += s[i] == '\\' ? 2 : 1;
                Blank(bytes, contentStart, Math.Min(i, s.Length));
                i++;
            }
            else if (c == '\'' && CharEnd(s, i) is int quote)
            {
                Blank(bytes, i, quote);
                i = quote + 1;
            }
        }
    }

    private static bool RawOpening(string s, int start, out int body, out int hashes)
    {
        var i = s[start] == 'b' ? start + 1 : start;
        hashes = 0;
        body = start;
        if (i >= s.Length || s[i++] != 'r')
            return false;
        while (i < s.Length && s[i] == '#') { hashes++; i++; }
        body = i + 1;
        return i < s.Length && s[i] == '"';
    }

    private static int? CharEnd(string s, int contentStart)
    {
        var i = contentStart;
        if (i >= s.Length || s[i] is '\'' or '\n') return null;
        if (s[i] == '\\')
        {
            if (++i >= s.Length) return null;
            if (s[i] == 'u')
            {
                i = s.IndexOf('}', i + 1);
                if (i < 0) return null;
                i++;
            }
            else
                i += s[i] == 'x' ? 3 : 1;
        }
        else
        {
            i++;
            while (i < s.Length && (s[i] & 0xc0) == 0x80) i++;
        }
        return i < s.Length && s[i] == '\'' ? i : null;
    }

    private static bool Identifier(char c) => char.IsAsciiLetterOrDigit(c) || c == '_';

    private static void Blank(byte[] bytes, int start, int end)
    {
        for (var i = start; i < end; i++)
            if (bytes[i] != '\n') bytes[i] = (byte)' ';
    }

    [GeneratedRegex(@"[ \t\r\n\f\v]+")]
    private static partial Regex Whitespace();

    [GeneratedRegex(@"^\s*(?:pub(?:\s*\([^)]*\))?\s*)?mod\s+([A-Za-z0-9_]+)\s*;\s*$")]
    private static partial Regex OutOfLineModule();
}
