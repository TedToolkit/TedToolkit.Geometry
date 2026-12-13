// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts catalogue tolerance-class names and sequencing from solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The canonical name and side of a catalogue tolerance class.</summary>
/// <param name="Name">The published class name within its thread family.</param>
/// <param name="Side">The thread side to which the class applies.</param>
public readonly record struct ThreadCatalogueClass(string Name, ThreadSide Side);

public static partial class ThreadCatalogue
{
    private static readonly ImmutableArray<ThreadCatalogueClass> UnifiedCommonClasses =
        [new("2A", ThreadSide.External), new("2B", ThreadSide.Internal), new("3A", ThreadSide.External), new("3B", ThreadSide.Internal)];
    private static readonly ImmutableArray<ThreadCatalogueClass> InchButtressClasses = ClassesForBothSides(["1", "2", "3"]);

    /// <summary>Gets the tolerance classes for a designation in the standard's order.</summary>
    /// <returns>True for a recognized thread. The result for a family without classes is empty.</returns>
    public static bool TryGetClasses(string? designation, out ImmutableArray<ThreadCatalogueClass> classes)
    {
        classes = [];
        if (!TryReadDesignation(designation, out var reading))
            return false;
        classes = GetClasses(reading);
        return true;
    }

    private static ImmutableArray<ThreadCatalogueClass> GetClasses(ThreadDesignationReading reading)
    {
        var thread = reading.Thread;
        var family = GetItem(thread.Item).Family;
        return family switch
        {
            ThreadCatalogueFamily.Metric when MetricThreadCatalogue.TryParseDesignation(thread.Designation, out var metric) =>
                [.. metric.GetAvailableClasses().Select(c => new ThreadCatalogueClass(c.ToString(), c.Side))],
            ThreadCatalogueFamily.Metric => GetSpecialMetricClasses(thread),
            ThreadCatalogueFamily.Unified when UnifiedThreadCatalogue.TryParseDesignation(thread.Designation, out var unified) =>
                [.. unified.GetAvailableClasses().Select(c => new ThreadCatalogueClass(UnifiedThreadClasses.GetName(c), UnifiedThreadClasses.GetSide(c)))],
            ThreadCatalogueFamily.Unified => [.. UnifiedCommonClasses.Where(c => TryCalculateClassLimits(thread, c, out _))],
            ThreadCatalogueFamily.Unj => [new("3A", ThreadSide.External), new("3B", ThreadSide.Internal)],
            ThreadCatalogueFamily.Pipe => GetPipeClasses(thread),
            ThreadCatalogueFamily.Hose when HoseThreadCatalogue.TryParseDesignation(thread.Designation, out var hose) && hose.HasHandbookLimits =>
                [new("nipple", ThreadSide.External), new("coupling", ThreadSide.Internal)],
            ThreadCatalogueFamily.Acme => GetAcmeClasses(thread),
            ThreadCatalogueFamily.Buttress when thread.Item == ThreadCatalogueItem.ButtressInch && reading.IsSpecialButtress =>
                [.. InchButtressClasses.Where(c => TryCalculateClassLimits(thread, c, out _, specialButtress: true))],
            ThreadCatalogueFamily.Buttress when thread.Item == ThreadCatalogueItem.ButtressInch &&
                ButtressThreadCatalogue.TryParseDesignation(thread.Designation, out _) => InchButtressClasses,
            ThreadCatalogueFamily.Trapezoidal when TrapezoidalThreadCatalogue.TryParseDesignation(thread.Designation, out var trapezoidal) =>
                [.. trapezoidal.GetAvailableClasses().Select(c => new ThreadCatalogueClass(TrapezoidalThreadClasses.GetName(c), TrapezoidalThreadClasses.GetSide(c)))],
            ThreadCatalogueFamily.Trapezoidal => GetSpecialTrapezoidalClasses(thread),
            ThreadCatalogueFamily.Whitworth when WhitworthThreadCatalogue.TryParseDesignation(thread.Designation, out var whitworth) =>
                ClassesForBothSides(whitworth.AvailableFits.Select(WhitworthClassName)),
            ThreadCatalogueFamily.Sti when thread.Item == ThreadCatalogueItem.StiInch => [new("2B", ThreadSide.Internal), new("3B", ThreadSide.Internal)],
            _ => [],
        };
    }

    private static ImmutableArray<ThreadCatalogueClass> GetPipeClasses(ThreadCatalogueEntry thread) => thread.Item switch
    {
        ThreadCatalogueItem.Npt or ThreadCatalogueItem.Nptf or ThreadCatalogueItem.Npsl =>
            [new("external", ThreadSide.External), new("internal", ThreadSide.Internal)],
        ThreadCatalogueItem.Npsm => [new("2A", ThreadSide.External), new("2B", ThreadSide.Internal)],
        ThreadCatalogueItem.BsppG => [new("internal", ThreadSide.Internal), new("A", ThreadSide.External), new("B", ThreadSide.External)],
        ThreadCatalogueItem.BsptR when thread.SupportsExternal => [new("external", ThreadSide.External)],
        ThreadCatalogueItem.BsptR => [new("internal", ThreadSide.Internal)],
        _ => [],
    };

    private static ImmutableArray<ThreadCatalogueClass> GetAcmeClasses(ThreadCatalogueEntry thread)
    {
        if (AcmeThreadCatalogue.TryParseDesignation(thread.Designation, out var listed))
            return ClassesForBothSides(listed.GetAvailableClasses().Select(AcmeThreadClasses.GetName));
        IEnumerable<AcmeThreadClass> classes = thread.Item == ThreadCatalogueItem.StubAcme ? [AcmeThreadClass.G2] : Enum.GetValues<AcmeThreadClass>()
            .Where(c => c != AcmeThreadClass.Sanitary && (c <= AcmeThreadClass.G4 || thread.MajorDiameterMillimetres >= 12.7));
        var result = ImmutableArray.CreateBuilder<ThreadCatalogueClass>();
        foreach (var toleranceClass in classes)
        {
            foreach (var side in Enum.GetValues<ThreadSide>())
            {
                var candidate = new ThreadCatalogueClass(AcmeThreadClasses.GetName(toleranceClass), side);
                if (TryCalculateClassLimits(thread, candidate, out _))
                    result.Add(candidate);
            }
        }
        return result.ToImmutable();
    }

    private static ImmutableArray<ThreadCatalogueClass> GetSpecialMetricClasses(ThreadCatalogueEntry thread)
    {
        var classes = thread.Item == ThreadCatalogueItem.Mj
            ? new[] { MetricThreadToleranceClass.MjClasses[0], MetricThreadToleranceClass.MjClasses[thread.MajorDiameterMillimetres <= 5 ? 1 : 2] }
            : MetricThreadToleranceClass.Recommended.ToArray();
        var result = ImmutableArray.CreateBuilder<ThreadCatalogueClass>();
        foreach (var toleranceClass in classes)
        {
            var candidate = new ThreadCatalogueClass(toleranceClass.ToString(), toleranceClass.Side);
            if (TryCalculateClassLimits(thread, candidate, out _))
                result.Add(candidate);
        }
        return result.ToImmutable();
    }

    private static ImmutableArray<ThreadCatalogueClass> GetSpecialTrapezoidalClasses(ThreadCatalogueEntry thread)
    {
        var result = ImmutableArray.CreateBuilder<ThreadCatalogueClass>();
        foreach (var toleranceClass in Enum.GetValues<TrapezoidalThreadClass>())
        {
            var candidate = new ThreadCatalogueClass(TrapezoidalThreadClasses.GetName(toleranceClass), TrapezoidalThreadClasses.GetSide(toleranceClass));
            if (TryCalculateClassLimits(thread, candidate, out _))
                result.Add(candidate);
        }
        return result.ToImmutable();
    }

    private static ImmutableArray<ThreadCatalogueClass> ClassesForBothSides(IEnumerable<string> names)
    {
        var classes = ImmutableArray.CreateBuilder<ThreadCatalogueClass>();
        foreach (var name in names)
        {
            classes.Add(new(name, ThreadSide.External));
            classes.Add(new(name, ThreadSide.Internal));
        }
        return classes.ToImmutable();
    }

    private static string WhitworthClassName(WhitworthThreadFit fit) => fit switch
    {
        WhitworthThreadFit.Close => "close (class 3)",
        WhitworthThreadFit.Medium => "medium (class 2)",
        WhitworthThreadFit.Free => "free (class 1 1/2)",
        _ => "loose (class 1)",
    };
}
