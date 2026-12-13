// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the inch tool callouts from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class ThreadCatalogue
{
    private static bool TryReadExtendedInchDesignation(string text, bool isLeftHanded, out ThreadDesignationReading reading)
    {
        var upper = string.Join(' ', text.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries)).ToUpperInvariant();
        var lastWord = upper.LastIndexOf(' ');
        if (lastWord >= 0)
        {
            var dash = upper.IndexOf('-', lastWord + 1);
            var symbol = dash < 0 ? upper[(lastWord + 1)..] : upper[(lastWord + 1)..dash];
            if (symbol is "UNC" or "UNF" or "UNEF" or "UN" or "UNS")
            {
                var className = dash < 0 ? null : upper[(dash + 1)..];
                if (className is null or "1A" or "2A" or "3A" or "1B" or "2B" or "3B")
                    return TryReadInchSize(upper[..lastWord], ThreadCatalogueItem.Uns, className, isLeftHanded, out reading);
                reading = default;
                return false;
            }
        }

        var acmeCallout = RemoveClassSuffix(upper, 'G', 'C', out var acmeClass);
        if (acmeCallout.EndsWith("ACME", StringComparison.Ordinal))
        {
            var stub = acmeCallout.EndsWith("STUB ACME", StringComparison.Ordinal);
            var head = acmeCallout[..^(stub ? 9 : 4)].Trim().TrimEnd('-').Trim();
            head = RemoveClassSuffix(head, 'G', 'C', out var precedingClass);
            return TryReadInchSize(head, stub ? ThreadCatalogueItem.StubAcme : ThreadCatalogueItem.Acme, acmeClass ?? precedingClass, isLeftHanded, out reading);
        }

        var buttressCallout = RemoveClassSuffix(upper, 'A', 'B', out var buttressClass);
        if (buttressCallout.EndsWith("BUTT", StringComparison.Ordinal))
        {
            var suffixLength = buttressCallout.EndsWith("PUSH-BUTT", StringComparison.Ordinal) || buttressCallout.EndsWith("PULL-BUTT", StringComparison.Ordinal)
                ? 9 : buttressCallout.EndsWith("N BUTT", StringComparison.Ordinal) ? 6 : 4;
            var head = buttressCallout[..^suffixLength].Trim().TrimEnd('-').Trim();
            head = RemoveClassSuffix(head, 'A', 'B', out var precedingClass);
            var className = (buttressClass ?? precedingClass)?[..1];
            // A preferred H28 pitch keeps the family designation even when the size is unlisted.
            if (!ButtressThreadCatalogue.TryParseDesignation(head + " BUTT", out var size))
                return TryReadInchSize(head, ThreadCatalogueItem.ButtressInch, className, isLeftHanded, out reading);

            try
            {
                var basic = size.GetBasicDimensions();
                var designation = size.ToString();
                var isListed = ListedDesignations.Value.TryGetValue(designation, out var entry);
                if (!isListed)
                    entry = Inches(ThreadCatalogueItem.ButtressInch, designation, basic.MajorDiameter, basic.Pitch);
                reading = new(entry, isListed, isLeftHanded, ClassName: className);
                return true;
            }
            catch (ArgumentException)
            {
                reading = default;
                return false;
            }
        }
        reading = default;
        return false;
    }

    private static bool TryReadInchSize(string text, ThreadCatalogueItem item, string? className, bool isLeftHanded, out ThreadDesignationReading reading)
    {
        reading = default;
        var dash = text.LastIndexOf('-');
        if (dash < 0)
            return false;
        var preceding = text[..dash];
        var pitchText = text[(dash + 1)..].Trim();
        if (pitchText.Contains('/') && !pitchText.Contains(' '))
        {
            var previousDash = preceding.LastIndexOf('-');
            if (previousDash < 0)
                return false;
            pitchText = preceding[(previousDash + 1)..].Trim() + " " + pitchText;
            preceding = preceding[..previousDash];
        }
        if (!UnifiedThreadNominalSize.TryParse(preceding, out var nominal) || !TryReadPitchCount(pitchText, out var count))
            return false;

        var countValue = count / 100.0;
        var diameter = nominal.Inches;
        string designation;
        if (item == ThreadCatalogueItem.Uns)
        {
            designation = UnifiedThreadCatalogue.TryFind(diameter, countValue, out var unified)
                ? unified.ToString() : $"{nominal.Format()}-{FormatPitchCount(count)} UNS";
        }
        else if (item == ThreadCatalogueItem.ButtressInch)
        {
            designation = FormatInchSize(nominal, count, "BUTT", hyphenated: true);
        }
        else
        {
            var series = item == ThreadCatalogueItem.Acme ? AcmeThreadSeries.GeneralPurpose : AcmeThreadSeries.Stub;
            designation = AcmeThreadCatalogue.TryFind(series, diameter, countValue, out var size) ? size.ToString()
                : FormatInchSize(nominal, count, series == AcmeThreadSeries.Stub ? "Stub ACME" : "ACME", hyphenated: false);
        }
        if (item != ThreadCatalogueItem.ButtressInch && ListedDesignations.Value.TryGetValue(designation, out var listed))
        {
            reading = new(listed, IsListed: true, isLeftHanded, ClassName: className);
            return true;
        }

        try
        {
            var pitch = item switch
            {
                ThreadCatalogueItem.Uns => UnifiedThreadGeometry.GetBasicDimensions(diameter, countValue).Pitch,
                ThreadCatalogueItem.ButtressInch => ButtressThreadGeometry.GetInchBasicDimensions(diameter, countValue).Pitch,
                _ => AcmeThreadGeometry.GetBasicDimensions(item == ThreadCatalogueItem.Acme ? AcmeThreadSeries.GeneralPurpose : AcmeThreadSeries.Stub, diameter, countValue).Pitch,
            };
            reading = new(Inches(item, designation, diameter, pitch), IsListed: false, isLeftHanded, ClassName: className)
            {
                IsSpecialButtress = item == ThreadCatalogueItem.ButtressInch,
            };
            return true;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryReadPitchCount(string text, out ulong hundredths)
    {
        if (!text.Contains('/'))
            return TryReadDesignationNumber(text, 2, out hundredths) && hundredths <= uint.MaxValue;
        hundredths = 0;
        if (!UnifiedThreadNominalSize.TryParse(text, out var fraction) || fraction.TenThousandths % 2500 != 0)
            return false;
        hundredths = fraction.TenThousandths / 100;
        return hundredths > 0;
    }

    private static string FormatPitchCount(ulong hundredths) => hundredths % 100 == 50
        ? FormattableString.Invariant($"{hundredths / 100} 1/2")
        : FormattableString.Invariant($"{hundredths / 100.0:0.##}");

    private static string FormatInchSize(UnifiedThreadNominalSize nominal, ulong count, string symbol, bool hyphenated)
    {
        var name = nominal.TenThousandths % 625 == 0
            ? new PipeNominalSize(nominal.TenThousandths / 625).Format(hyphenated)
            : nominal.Inches.ToString(hyphenated && nominal.TenThousandths % 10 == 0 ? "F3" : "F4", System.Globalization.CultureInfo.InvariantCulture);
        return $"{name}-{FormatPitchCount(count)} {symbol}";
    }

    private static string RemoveClassSuffix(string text, char first, char second, out string? className)
    {
        className = null;
        var dash = text.LastIndexOf('-');
        if (dash < 0)
            return text;
        var candidate = text[(dash + 1)..].Trim();
        if (candidate.Length != 2 || !char.IsAsciiDigit(candidate[0]) || (candidate[1] != first && candidate[1] != second))
            return text;
        className = candidate;
        return text[..dash].TrimEnd();
    }
}
