// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts layout and width variation from SolidCore's tab_slot.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Specifies how the tabs occupy a single stretch of a plate joint.</summary>
public abstract record TabSlotLayout
{
    private TabSlotLayout() { }

    /// <summary>Chooses the tab count from the usable length and caps it at the minimum gap.</summary>
    public sealed record Automatic : TabSlotLayout;

    /// <summary>Places exactly the requested number of tabs if they fit.</summary>
    /// <param name="Count">The positive number of tabs.</param>
    public sealed record FixedCount(int Count) : TabSlotLayout;

    /// <summary>Centers the maximum number of tabs at a fixed pitch.</summary>
    /// <param name="Pitch">The finite positive spacing between tab starts.</param>
    public sealed record FixedPitch(double Pitch) : TabSlotLayout;
}

/// <summary>A tab's start and width in the longitudinal coordinates of its stretch.</summary>
/// <param name="Start">The longitudinal start of the tab.</param>
/// <param name="Width">The width after any requested variation.</param>
public readonly record struct TabPlacement(double Start, double Width)
{
    /// <summary>Gets the longitudinal end of the tab.</summary>
    public double End => Start + Width;
}

/// <summary>The reason a valid tab specification leaves a stretch without tabs.</summary>
public abstract record TabStretchSkip
{
    private TabStretchSkip() { }

    /// <summary>The stretch cannot fit the required tabs with the requested end distance and gap.</summary>
    /// <param name="Length">The stretch length.</param>
    /// <param name="RequiredLength">The length needed to fit the selected layout.</param>
    /// <param name="MostTabs">The maximum count that the minimum gap permits.</param>
    public sealed record TooShort(double Length, double RequiredLength, long MostTabs) : TabStretchSkip;

    /// <summary>The pitch would leave too little space between neighboring tabs.</summary>
    /// <param name="Gap">The gap left by the requested pitch.</param>
    /// <param name="MinimumGap">The required gap.</param>
    public sealed record PitchTooSmall(double Gap, double MinimumGap) : TabStretchSkip;
}

/// <summary>A placed tab layout or its geometric reason for having no tabs.</summary>
/// <param name="Tabs">The placed tabs in increasing longitudinal order.</param>
/// <param name="Skip">The reason for an empty layout, or null on success.</param>
public sealed record TabStretchPlan(ImmutableArray<TabPlacement> Tabs, TabStretchSkip? Skip);

/// <summary>Places tabs in the usable stretch of a geometric plate joint.</summary>
public static partial class TabSlotPlanner
{
    private const int MaximumTabs = 100_000;
    private const double LengthSlack = 1e-9;

    /// <summary>Calculates the minimum longitudinal gap for neighboring laser-cut slots.</summary>
    /// <param name="clearance">The finite nonnegative clearance at each longitudinal end of each slot.</param>
    /// <param name="minimumLand">The finite nonnegative material width to keep between slots.</param>
    /// <returns>The minimum gap between the tabs whose slots will be cut.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An input is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">The gap cannot be represented.</exception>
    public static double GetMinimumLaserGap(double clearance, double minimumLand)
    {
        CheckNonnegative(clearance, nameof(clearance));
        CheckNonnegative(minimumLand, nameof(minimumLand));
        var gap = 2 * clearance + minimumLand;
        return double.IsFinite(gap) ? gap : throw new ArithmeticException("The required gap exceeds double precision.");
    }

    /// <summary>Creates the tab layout for one stretch of a plate joint.</summary>
    /// <param name="stretch">The finite longitudinal limits of the stretch.</param>
    /// <param name="layout">The automatic, count, or pitch rule.</param>
    /// <param name="width">The finite positive nominal tab width.</param>
    /// <param name="endDistance">The finite nonnegative clear length at each end of the stretch.</param>
    /// <param name="minimumGap">The finite nonnegative gap to reserve between tabs.</param>
    /// <param name="widthVariation">The maximum finite nonnegative variation from the nominal width.</param>
    /// <param name="seed">The deterministic seed for the width variation of this stretch.</param>
    /// <returns>The placed tabs or the geometric reason why the stretch was skipped.</returns>
    /// <exception cref="ArgumentNullException">The layout is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A numeric input is invalid or the layout exceeds 100,000 tabs.</exception>
    /// <exception cref="ArithmeticException">The selected positions or lengths cannot be represented.</exception>
    public static TabStretchPlan Plan(ParameterInterval stretch, TabSlotLayout layout, double width, double endDistance,
        double minimumGap, double widthVariation = 0, ulong seed = 0)
    {
        ArgumentNullException.ThrowIfNull(layout);
        var length = stretch.Length;
        if (!(length >= 0 && double.IsFinite(length) && double.IsFinite(stretch.Min) && double.IsFinite(stretch.Max)))
            throw new ArgumentOutOfRangeException(nameof(stretch));
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArgumentOutOfRangeException(nameof(width));
        CheckNonnegative(endDistance, nameof(endDistance));
        CheckNonnegative(minimumGap, nameof(minimumGap));
        CheckNonnegative(widthVariation, nameof(widthVariation));
        if (layout is TabSlotLayout.FixedCount { Count: <= 0 })
            throw new ArgumentOutOfRangeException(nameof(layout));
        if (layout is TabSlotLayout.FixedPitch requestedPitch)
        {
            if (!(requestedPitch.Pitch > 0 && double.IsFinite(requestedPitch.Pitch)))
                throw new ArgumentOutOfRangeException(nameof(layout));
            var gap = requestedPitch.Pitch - width;
            if (gap < minimumGap)
                return new([], new TabStretchSkip.PitchTooSmall(gap, minimumGap));
        }

        var usable = length - 2 * endDistance;
        if (usable < width)
            return TooShort(width + 2 * endDistance, 0);
        var availableWithGap = usable + minimumGap;
        var widthWithGap = width + minimumGap;
        var capacity = double.IsFinite(availableWithGap) && double.IsFinite(widthWithGap)
            ? availableWithGap / widthWithGap
            : (.5 * usable + .5 * minimumGap) / (.5 * width + .5 * minimumGap);
        var most = Math.Max(1, Whole(capacity));
        var usableStart = stretch.Min + endDistance;
        if (layout is TabSlotLayout.FixedPitch fixedPitch)
        {
            var pitch = fixedPitch.Pitch;
            var room = usable - width;
            var quotient = room / pitch;
            if (quotient >= MaximumTabs)
                throw new ArgumentOutOfRangeException(nameof(layout), "The stretch would contain more than 100,000 tabs.");
            var gaps = (int)quotient;
            while (gaps > 0 && !FitsPitchCount(gaps, pitch, room))
                gaps--;
            while (gaps < MaximumTabs && FitsPitchCount(gaps + 1, pitch, room))
                gaps++;
            var first = usableStart + (usable - (gaps * pitch + width)) / 2;
            return BuildPlan(first, pitch, gaps + 1);
        }

        var nominalCount = double.IsFinite(usable + 3 * width) && double.IsFinite(4 * width)
            ? (usable + 3 * width) / (4 * width)
            : .25 * (usable / width) + .75;
        var count = layout is TabSlotLayout.FixedCount counted
            ? counted.Count
            : Math.Min(most, Math.Max(1, Whole(Math.Round(nominalCount, MidpointRounding.AwayFromZero))));
        if (count == 1)
            return BuildPlan(stretch.Min + (length - width) / 2, default, 1);
        var spacing = (usable - count * width) / (count - 1);
        if (layout is TabSlotLayout.FixedCount && spacing < minimumGap)
            return TooShort((count - 1) * minimumGap + count * width + 2 * endDistance, most);
        return BuildPlan(usableStart, width + spacing, count);

        TabStretchPlan TooShort(double required, long maximum)
        {
            if (!double.IsFinite(required))
                throw new ArithmeticException("The required stretch length exceeds double precision.");
            return new([], new TabStretchSkip.TooShort(length, required, maximum));
        }

        TabStretchPlan BuildPlan(double first, double pitch, long count)
        {
            if (count > MaximumTabs)
                throw new ArgumentOutOfRangeException(nameof(layout), "The stretch would contain more than 100,000 tabs.");
            var tabs = ImmutableArray.CreateBuilder<TabPlacement>((int)count);
            var state = seed;
            for (var i = 0; i < count; i++)
            {
                var start = first + i * pitch;
                var end = start + width;
                var tab = widthVariation == 0 ? new TabPlacement(start, width) : VaryTab(i, start, end);
                if (!double.IsFinite(tab.End) || !(tab.Start < tab.End) || (i > 0 && tabs[i - 1].End > tab.Start))
                    throw new ArithmeticException("The tab positions cannot be represented without overlap.");
                tabs.Add(tab);
            }
            return new(tabs.MoveToImmutable(), null);

            TabPlacement VaryTab(int index, double start, double end)
            {
                state = MixSeed(state);
                var draw = 2 * ((state >> 11) / 9007199254740992d) - 1;
                var desired = Math.Max(.1 * width, width + draw * widthVariation);
                var low = index == 0 ? usableStart :
                    start - Math.Max(0, start - (first + (index - 1) * pitch + width) - minimumGap) / 2;
                var high = index == count - 1 ? stretch.Max - endDistance :
                    end + Math.Max(0, first + (index + 1) * pitch - end - minimumGap) / 2;
                low = Math.Min(low, start);
                high = Math.Max(high, end);
                var varied = Math.Min(desired, high - low);
                var placed = Math.Max(low, Math.Min(start + (width - varied) / 2, high - varied));
                return new(placed, varied);
            }
        }
    }

    /// <summary>Derives the deterministic width-variation seed of an indexed stretch.</summary>
    /// <param name="jointSeed">The fixed seed of the whole plate joint.</param>
    /// <param name="stretchIndex">The zero-based ordinal in the joint's ordered stretches.</param>
    /// <returns>A seed independent of the number of tabs in any other stretch.</returns>
    public static ulong GetStretchSeed(ulong jointSeed, ulong stretchIndex) =>
        MixSeed(jointSeed ^ MixSeed(stretchIndex ^ 0xA5A55A5A12345678UL));

    private static bool FitsPitchCount(int count, double pitch, double room)
    {
        var span = count * pitch;
        return double.IsFinite(span) && span - room <= LengthSlack * Math.Max(room, span);
    }

    private static long Whole(double value) => value >= (double)long.MaxValue ? long.MaxValue : (long)value;

    private static void CheckNonnegative(double value, string name)
    {
        if (!(value >= 0 && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static ulong MixSeed(ulong value)
    {
        unchecked
        {
            var z = value + 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }
    }
}
