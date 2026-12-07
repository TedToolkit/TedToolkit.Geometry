// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the metric and ISO 2902 tool callouts from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class ThreadCatalogue
{
    private const ulong MillionthsPerMillimetre = 1_000_000;

    private static bool TryReadExtendedMetricDesignation(string text, bool isLeftHanded, out ThreadDesignationReading reading)
    {
        var compact = ThreadCatalogueParsing.Compact(text).Replace('×', 'X').Replace(',', '.');
        var classAt = compact.LastIndexOf('-');
        var size = (classAt < 0 ? compact : compact[..classAt]).ToUpperInvariant();
        if (size.StartsWith('M'))
            return TryReadMetricCallout(compact, size, classAt, isLeftHanded, out reading);
        if (size.StartsWith("TR", StringComparison.Ordinal) || size.StartsWith('S'))
            return TryReadPlanCallout(size, classAt, isLeftHanded, out reading);
        reading = default;
        return false;
    }

    private static bool TryReadMetricCallout(string compact, string size, int classAt, bool isLeftHanded, out ThreadDesignationReading reading)
    {
        reading = default;
        string? className = null;
        if (classAt >= 0)
        {
            if (!MetricThreadToleranceClass.TryParse(compact.AsSpan(classAt + 1), out var toleranceClass))
                return false;
            className = toleranceClass.ToString();
        }

        var isMj = size.StartsWith("MJ", StringComparison.Ordinal);
        var body = size.AsSpan(isMj ? 2 : 1);
        var separator = body.IndexOf('X');
        if (separator < 0)
        {
            if (!MetricThreadCatalogue.TryParseDesignation(size, out var coarse) || !ListedDesignations.Value.TryGetValue(coarse.ToString(), out var entry))
                return false;
            reading = new(entry, IsListed: true, isLeftHanded, Starts: 1, className);
            return true;
        }
        if (!TryReadMillionths(body[..separator], out var major))
            return false;

        var step = body[(separator + 1)..];
        var starts = 1;
        ulong pitch;
        if (step.StartsWith("PH", StringComparison.Ordinal))
        {
            var p = step[2..].IndexOf('P');
            if (p < 0 || !TryReadLeadAndPitch(step.Slice(2, p), step[(p + 3)..], out pitch, out starts))
                return false;
        }
        else if (!TryReadMillionths(step, out pitch))
            return false;

        var diameterMillimetres = major / (double)MillionthsPerMillimetre;
        var pitchMillimetres = pitch / (double)MillionthsPerMillimetre;
        var form = isMj ? MetricThreadForm.Mj : MetricThreadForm.M;
        if (MetricThreadCatalogue.TryFind(form, diameterMillimetres, pitchMillimetres, out var listed) && ListedDesignations.Value.TryGetValue(listed.ToString(), out var match))
        {
            reading = new(match, IsListed: true, isLeftHanded, starts, className);
            return true;
        }
        try
        {
            var basic = MetricThreadGeometry.GetBasicDimensions(form, diameterMillimetres, pitchMillimetres);
            var item = isMj ? ThreadCatalogueItem.Mj : ThreadCatalogueItem.IsoMetricFine;
            var canonical = FormatMetricSize(isMj ? "MJ" : "M", diameterMillimetres, pitchMillimetres);
            reading = new(new(item, canonical, basic.MajorDiameter, basic.Pitch), IsListed: false, isLeftHanded, starts, className);
            return true;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryReadPlanCallout(string size, int dashAt, bool isLeftHanded, out ThreadDesignationReading reading)
    {
        reading = default;
        var trapezoidal = size.StartsWith("TR", StringComparison.Ordinal);
        var body = size.AsSpan(trapezoidal ? 2 : 1);
        if (dashAt >= 0 || body.IsEmpty || !char.IsAsciiDigit(body[0]))
            return false;

        var separator = body.IndexOf('X');
        if (!TryReadMillionths(separator < 0 ? body : body[..separator], out var major))
            return false;
        var diameterMillimetres = major / (double)MillionthsPerMillimetre;
        var starts = 1;
        double pitchMillimetres;
        if (separator < 0)
        {
            if (major % MillionthsPerMillimetre != 0 || diameterMillimetres > ushort.MaxValue ||
                !TrapezoidalThreadCatalogue.TryGetPlanLine((ushort)diameterMillimetres, out var line))
                return false;
            pitchMillimetres = line.Preferred.Millimetres;
        }
        else
        {
            var step = body[(separator + 1)..];
            var parenthesis = step.IndexOf("(P", StringComparison.Ordinal);
            ulong pitch;
            if (parenthesis >= 0)
            {
                if (!step.EndsWith(")", StringComparison.Ordinal) || !TryReadLeadAndPitch(step[..parenthesis], step[(parenthesis + 2)..^1], out pitch, out starts))
                    return false;
            }
            else if (!TryReadMillionths(step, out pitch))
                return false;
            pitchMillimetres = pitch / (double)MillionthsPerMillimetre;
        }

        var canonical = FormatMetricSize(trapezoidal ? "Tr " : "S", diameterMillimetres, pitchMillimetres);
        if (ListedDesignations.Value.TryGetValue(canonical, out var listed))
        {
            reading = new(listed, IsListed: true, isLeftHanded, starts);
            return true;
        }
        if (separator < 0)
            return false;

        try
        {
            if (trapezoidal)
            {
                if (!TrapezoidalPitch.TryFromMillimetres(pitchMillimetres, out var planPitch) || pitchMillimetres != planPitch.Millimetres)
                    return false;
                _ = TrapezoidalThreadGeometry.GetBasicDimensions(diameterMillimetres, planPitch);
            }
            else
                _ = ButtressThreadGeometry.GetMetricBasicDimensions(diameterMillimetres, pitchMillimetres);
        }
        catch (ArgumentException)
        {
            return false;
        }

        var item = trapezoidal ? ThreadCatalogueItem.Trapezoidal : ThreadCatalogueItem.ButtressMetric;
        reading = new(new(item, canonical, diameterMillimetres, pitchMillimetres), IsListed: false, isLeftHanded, starts);
        return true;
    }

    private static string FormatMetricSize(string symbol, double diameter, double pitch) => FormattableString.Invariant($"{symbol}{diameter:0.######}x{pitch:0.######}");

    private static bool TryReadLeadAndPitch(ReadOnlySpan<char> leadText, ReadOnlySpan<char> pitchText, out ulong pitch, out int starts)
    {
        pitch = 0;
        starts = 0;
        if (!TryReadMillionths(leadText, out var lead) || !TryReadMillionths(pitchText, out pitch) || lead % pitch != 0 || lead / pitch is < 1 or > 8)
            return false;
        starts = (int)(lead / pitch);
        return true;
    }

    private static bool TryReadMillionths(ReadOnlySpan<char> text, out ulong units) => TryReadDesignationNumber(text, 6, out units);

    private static bool TryReadDesignationNumber(ReadOnlySpan<char> text, int decimalPlaces, out ulong units)
    {
        units = 0;
        var separator = text.IndexOf('.');
        var whole = separator < 0 ? text : text[..separator];
        var fraction = separator < 0 ? default : text[(separator + 1)..].TrimEnd('0');
        if (whole.Length > 9 || fraction.Length > decimalPlaces || whole.ContainsAnyExceptInRange('0', '9') || fraction.ContainsAnyExceptInRange('0', '9'))
            return false;
        foreach (var digit in whole)
            units = units * 10 + (uint)(digit - '0');
        foreach (var digit in fraction)
            units = units * 10 + (uint)(digit - '0');
        for (var digits = fraction.Length; digits < decimalPlaces; digits++)
            units *= 10;
        return units != 0;
    }
}
