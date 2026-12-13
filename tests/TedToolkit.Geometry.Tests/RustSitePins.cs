// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts pins, crate_sites, pin_report and assert_pins in error/site_scan.rs.

using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry.Tests;

internal static class RustSitePins
{
    internal static SortedDictionary<string, ulong> Read(string directory)
    {
        var pins = new SortedDictionary<string, ulong>(StringComparer.Ordinal);
        if (!Directory.Exists(directory))
        {
            if (File.Exists(directory))
                throw new InvalidDataException($"Expected a pin directory at {directory}.");
            return pins;
        }
        foreach (var path in Directory.EnumerateFiles(directory, "*", SearchOption.AllDirectories))
        {
            var relative = Path.GetRelativePath(directory, path).Replace('\\', '/');
            if (!relative.EndsWith(".pin", StringComparison.Ordinal))
                throw new InvalidDataException($"{relative} is not a .pin file.");
            var number = File.ReadAllText(path).Trim();
            if (!ulong.TryParse(number, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out var n) || n == 0)
                throw new InvalidDataException($"{relative} must contain a positive count.");
            pins.Add(relative[..^4], n);
        }
        return pins;
    }

    internal static SortedDictionary<string, IReadOnlyList<RustErrorSite>> Find(
        IEnumerable<KeyValuePair<string, RustLibrarySource>> files, RustErrorScan scan)
    {
        var found = new SortedDictionary<string, IReadOnlyList<RustErrorSite>>(StringComparer.Ordinal);
        foreach (var (file, source) in files)
        {
            var sites = RustErrorSites.Find(source.Code, scan);
            if (sites.Count > 0)
                found.Add(file, sites);
        }
        return found;
    }

    internal static void Check(string kind, string pinRoot, IReadOnlyDictionary<string, IReadOnlyList<RustErrorSite>> found)
    {
        var pins = Read(Path.Combine(pinRoot, kind));
        var detail = new StringBuilder();
        var changes = new StringBuilder();
        ulong totalExpected = 0;
        ulong totalActual = 0;
        foreach (var file in pins.Keys.Union(found.Keys, StringComparer.Ordinal).Order(StringComparer.Ordinal))
        {
            pins.TryGetValue(file, out var expected);
            found.TryGetValue(file, out var sites);
            var count = (ulong)(sites?.Count ?? 0);
            totalExpected = checked(totalExpected + expected);
            totalActual = checked(totalActual + count);
            if (expected == count) continue;
            detail.AppendLine($"{file}: pinned {expected}, found {count}");
            if (sites is not null)
                foreach (var site in sites)
                    detail.AppendLine($"    {file}:{site.Line}  {site.Via}");
            if (count == 0)
                changes.AppendLine($"    delete {file}.pin (was {expected})");
            else if (expected == 0)
                changes.AppendLine($"    create {file}.pin holding {count}");
            else
                changes.AppendLine($"    {file}.pin: {expected} -> {count}");
        }
        if (detail.Length == 0) return;
        var report = new StringBuilder().AppendLine($"{kind}: pinned {totalExpected}, found {totalActual}");
        if (totalExpected == totalActual)
            report.AppendLine("the total is unchanged: if code moved between files, update both pins");
        report.Append(detail).AppendLine($"the pins to change in {kind}/:").Append(changes);
        throw new InvalidDataException(report.ToString());
    }

    // The pinned upstream ratchets cover both production crates. The caller may also pass an
    // archived subset explicitly for the self-contained fixture replay.
    internal static void CheckCrates(string crates)
    {
        var sources = new Dictionary<string, RustLibrarySource>(StringComparer.Ordinal);
        foreach (var (name, minimum) in new[] { ("solidcore", 400), ("solidcore-ops", 20) })
        {
            var files = RustLibrarySource.LibraryFiles(Path.Combine(crates, name, "src"), minimum);
            foreach (var (relative, source) in files)
                sources.Add($"{name}/src/{relative}", source);
        }
        var pinRoot = Path.Combine(crates, "solidcore", "src", "error", "pins");
        Check("stage", pinRoot, Find(sources, RustErrorScan.Stage));
        Check("phrase", pinRoot, Find(sources, RustErrorScan.BlendPhrase));
    }
}
