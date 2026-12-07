// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the thread descriptors and class table membership in solidcore/src/threads/unified.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A tolerance class of a Unified inch thread. A classes are external and B classes are internal.</summary>
public enum UnifiedThreadClass
{
    /// <summary>External class 1A.</summary>
    A1,
    /// <summary>Internal class 1B.</summary>
    B1,
    /// <summary>External class 2A.</summary>
    A2,
    /// <summary>Internal class 2B.</summary>
    B2,
    /// <summary>External class 3A.</summary>
    A3,
    /// <summary>Internal class 3B.</summary>
    B3,
}

/// <summary>Gets the names and thread sides of Unified tolerance classes.</summary>
public static class UnifiedThreadClasses
{
    private static readonly string[] Names = ["1A", "1B", "2A", "2B", "3A", "3B"];

    /// <summary>Gets the class label used in a Unified thread specification.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The class is unrecognized.</exception>
    public static string GetName(UnifiedThreadClass toleranceClass) => InRange(toleranceClass)
        ? Names[(int)toleranceClass]
        : throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The Unified thread class is unrecognized.");

    /// <summary>Parses a class such as <c>2A</c>, ignoring surrounding whitespace and case.</summary>
    public static bool TryParse(string? text, out UnifiedThreadClass toleranceClass)
    {
        var candidate = text.AsSpan().Trim();
        toleranceClass = default;
        if (candidate.Length != 2 || candidate[0] is < '1' or > '3' || candidate[1] is not ('A' or 'a' or 'B' or 'b'))
            return false;
        toleranceClass = (UnifiedThreadClass)((candidate[0] - '1') * 2 + (candidate[1] is 'B' or 'b' ? 1 : 0));
        return true;
    }

    /// <summary>Gets the thread side associated with a recognized tolerance class.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The class is unrecognized.</exception>
    public static ThreadSide GetSide(UnifiedThreadClass toleranceClass) => toleranceClass switch
    {
        UnifiedThreadClass.A1 or UnifiedThreadClass.A2 or UnifiedThreadClass.A3 => ThreadSide.External,
        UnifiedThreadClass.B1 or UnifiedThreadClass.B2 or UnifiedThreadClass.B3 => ThreadSide.Internal,
        _ => throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The Unified thread class is unrecognized."),
    };

    private static bool InRange(UnifiedThreadClass toleranceClass) => (uint)toleranceClass < (uint)Names.Length;
}

/// <summary>A published Unified thread size with its series, exact diameter, and exact threads per inch.</summary>
public readonly record struct UnifiedThreadSize
{
    private static readonly ImmutableArray<UnifiedThreadClass> CommonClasses =
        [UnifiedThreadClass.A2, UnifiedThreadClass.B2, UnifiedThreadClass.A3, UnifiedThreadClass.B3];

    private static readonly ImmutableArray<UnifiedThreadClass> AllClasses =
        [UnifiedThreadClass.A1, UnifiedThreadClass.B1, .. CommonClasses];

    private static readonly (uint Units, uint Halves)[] SpecialClass3Sizes =
        [(5_000, 24), (10_000, 28), (20_625, 32), (21_875, 32), (23_125, 32), (24_375, 32)];

    internal UnifiedThreadSize(UnifiedThreadSeries series, UnifiedThreadNominalSize nominal, UnifiedThreadTpi tpi)
    {
        Series = series;
        Nominal = nominal;
        Tpi = tpi;
    }

    /// <summary>The series that contains the size.</summary>
    public UnifiedThreadSeries Series { get; }

    /// <summary>The nominal major diameter.</summary>
    public UnifiedThreadNominalSize Nominal { get; }

    /// <summary>The exact threads per inch.</summary>
    public UnifiedThreadTpi Tpi { get; }

    /// <summary>Computes the basic dimensions in inches for this size.</summary>
    public UnifiedThreadBasicDimensions GetBasicDimensions() => UnifiedThreadGeometry.GetBasicDimensions(Nominal.Inches, Tpi.Value);

    /// <summary>Computes diameter limits in inches for the supplied class at this size.</summary>
    public UnifiedThreadClassLimits GetClassLimits(UnifiedThreadClass toleranceClass, double? engagementLength = null,
        UnifiedThreadLimitMode mode = UnifiedThreadLimitMode.Handbook) =>
        UnifiedThreadGeometry.GetClassLimits(Nominal.Inches, Tpi.Value, Series, toleranceClass, engagementLength, mode);

    /// <summary>Builds the basic or class-modelled cutting groove in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side, UnifiedThreadClass? toleranceClass = null) =>
        UnifiedThreadGeometry.GetGroove(Nominal.Inches, Tpi.Value, Series, side, toleranceClass);

    /// <summary>Gets the standard fit classes available for this size.</summary>
    public ImmutableArray<UnifiedThreadClass> GetAvailableClasses() =>
        (Series is UnifiedThreadSeries.Unc or UnifiedThreadSeries.Unf) && Nominal.TenThousandths >= 2_500 ? AllClasses : CommonClasses;

    /// <summary>Indicates whether table 2.21 omits the size of a standard-series thread.</summary>
    public bool IsOmittedFromStandardLimitsTable => Series switch
    {
        UnifiedThreadSeries.Un4 => Nominal.TenThousandths > 25_000 && Nominal.TenThousandths % 2_500 != 0,
        UnifiedThreadSeries.Un6 => Nominal.TenThousandths > 50_000,
        UnifiedThreadSeries.Un8 => Nominal.TenThousandths > 40_000,
        _ => false,
    };

    /// <summary>Indicates whether the handbook prints the size and tolerance class in its standard or special limits table.</summary>
    public bool IsPrintedInLimitsTable(UnifiedThreadClass toleranceClass)
    {
        if (Series != UnifiedThreadSeries.Uns)
            return !IsOmittedFromStandardLimitsTable && GetAvailableClasses().Contains(toleranceClass);
        return toleranceClass switch
        {
            UnifiedThreadClass.A2 or UnifiedThreadClass.B2 => true,
            UnifiedThreadClass.A3 or UnifiedThreadClass.B3 => SpecialClass3Sizes.Contains((Nominal.TenThousandths, Tpi.Halves)),
            _ => false,
        };
    }

    /// <summary>Formats a designation such as <c>1/4-20 UNC</c>.</summary>
    /// <param name="hyphenated">Whether to use hyphens between whole and fractional dimensions.</param>
    public string FormatDesignation(bool hyphenated = false) => Nominal.TenThousandths == 0
        ? string.Empty
        : $"{Nominal.Format(hyphenated)}-{Tpi.Format(hyphenated)} {UnifiedThreadCatalogue.GetDesignationSymbol(Series)}";

    /// <summary>Formats the standard Unified designation with spaces in mixed fractions.</summary>
    public override string ToString() => FormatDesignation();
}
