// Validate the ordinary passing TUnit v1 lane without allocating its per-case
// trace metadata or constructing hundreds of thousands of identity strings.
// Mixed lanes and all rechecks use the receipt writer's full identity rules.
using System;
using System.Text.Json;

namespace TedToolkit.Geometry.Build;

public static class PassedLane
{
    public static string ReadSummary(byte[] json, string assemblyName)
    {
        using var document = JsonDocument.Parse(json);
        var root = document.RootElement;
        if (root.GetProperty("schemaVersion").GetInt32() != 1 ||
            root.GetProperty("assemblyName").GetString() != assemblyName)
            return null;

        var summary = root.GetProperty("summary");
        var count = summary.GetProperty("total").GetInt32();
        if (count <= 0 || summary.GetProperty("passed").GetInt32() != count ||
            summary.GetProperty("failed").GetInt32() != 0 ||
            summary.GetProperty("skipped").GetInt32() != 0 ||
            summary.GetProperty("timedOut").GetInt32() != 0 ||
            (summary.TryGetProperty("cancelled", out var cancelled) && cancelled.GetInt32() != 0))
            return null;

        var rows = 0;
        foreach (var group in root.GetProperty("groups").EnumerateArray())
        {
            if (string.IsNullOrEmpty(group.GetProperty("namespace").GetString()) ||
                string.IsNullOrEmpty(group.GetProperty("className").GetString()))
                return null;
            foreach (var test in group.GetProperty("tests").EnumerateArray())
            {
                if (!test.GetProperty("status").ValueEquals("passed") ||
                    string.IsNullOrEmpty(test.GetProperty("methodName").GetString()) ||
                    string.IsNullOrEmpty(test.GetProperty("displayName").GetString()))
                    return null;
                rows++;
            }
        }
        return rows == count ? summary.GetRawText() : null;
    }
}
