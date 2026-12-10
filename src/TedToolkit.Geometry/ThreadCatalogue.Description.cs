// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the resolved thread description from solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The catalogue's source evidence for a resolved thread.</summary>
public enum ThreadStandingKind
{
    /// <summary>The reference supplies tolerance classes from a standard, handbook or specification.</summary>
    Standard,
    /// <summary>The reference rests on a publisher's figures.</summary>
    Publishers,
    /// <summary>The caller supplied the size on a standard's profile construction.</summary>
    UserDefined,
}

/// <summary>The thread's reference standing and any family-specific evidence.</summary>
/// <param name="Kind">The reference category.</param>
/// <param name="Sizes">How the size list is supported, where the family records it.</param>
/// <param name="Dimensions">How the dimensions are supported, where the family records it.</param>
/// <param name="Sources">The family's account of its reference sources, where present.</param>
public readonly record struct ThreadStanding(ThreadStandingKind Kind, ThreadCatalogueBasis? Sizes = null,
    ThreadCatalogueBasis? Dimensions = null, string? Sources = null);

/// <summary>The resolved data for a thread designation.</summary>
/// <param name="Reading">The size and the callout's class, lead and hand information.</param>
/// <param name="Item">The catalogue item containing the thread.</param>
/// <param name="Dimensions">The basic dimensions in the standard unit.</param>
/// <param name="Form">The actual profile and taper of this thread.</param>
/// <param name="Classes">The published tolerance classes in family order.</param>
/// <param name="Standing">The source basis of the thread.</param>
/// <param name="Nominal">The nominal size in the family's spelling.</param>
/// <param name="CustomProfile">The custom construction profile, when the caller supplies one.</param>
public sealed record ThreadCatalogueDescription(ThreadDesignationReading Reading, ThreadCatalogueItemInfo Item, ThreadCatalogueBasicDimensions Dimensions,
    ThreadCatalogueForm Form, ImmutableArray<ThreadCatalogueClass> Classes, ThreadStanding Standing, string Nominal, CustomThreadProfile? CustomProfile);

public static partial class ThreadCatalogue
{
    /// <summary>Describes the thread named by a designation read according to its standard.</summary>
    public static bool TryDescribe(string? designation, [NotNullWhen(true)] out ThreadCatalogueDescription? description, out ThreadDesignationRefusal refusal) =>
        TryDescribe(designation, out description, out refusal, out _);

    internal static bool TryDescribe(string? designation, [NotNullWhen(true)] out ThreadCatalogueDescription? description, out ThreadDesignationRefusal refusal,
        out CustomThreadRefusal? customRefusal)
    {
        description = null;
        if (!TryReadDesignationAsWritten(designation, out var reading, out refusal, out customRefusal))
            return false;
        if (!TryGetBasicDimensions(reading.Thread, out var dimensions))
        {
            refusal = new(ThreadDesignationRefusalKind.Refused);
            return false;
        }

        var thread = reading.Thread;
        var item = GetItem(thread.Item);
        var classes = GetClasses(reading);
        var form = item.Form;
        CustomThreadProfile? customProfile = null;
        if (thread.Item == ThreadCatalogueItem.Custom && CustomThread.TryParse(thread.Designation, out var custom, out _))
        {
            customProfile = custom.Profile;
            form = GetCustomForm(custom);
        }
        else if (thread.Item == ThreadCatalogueItem.BsptR && thread.Designation.StartsWith("Rp ", StringComparison.Ordinal))
        {
            form = form with { TaperOnDiameter = null };
        }

        description = new(reading, item, dimensions, form, classes, GetStanding(thread.Item, classes), GetNominal(thread), customProfile);
        return true;
    }

    private static ThreadCatalogueForm GetCustomForm(CustomThread thread)
    {
        var kind = thread.Profile.Form switch
        {
            CustomThreadForm.Trapezoidal or CustomThreadForm.Acme => ThreadCatalogueProfile.Trapezoidal,
            CustomThreadForm.MetricButtress or CustomThreadForm.InchButtress => ThreadCatalogueProfile.Buttress,
            CustomThreadForm.Square => ThreadCatalogueProfile.Square,
            _ => ThreadCatalogueProfile.V,
        };
        var flanks = thread.FlankAnglesDegrees is { } angles ? new ThreadCatalogueFlanks(angles.Pressure, angles.Clearance) : (ThreadCatalogueFlanks?)null;
        return new(kind, flanks);
    }

    private static ThreadStanding GetStanding(ThreadCatalogueItem item, ImmutableArray<ThreadCatalogueClass> classes)
    {
        if (!classes.IsEmpty)
            return new(ThreadStandingKind.Standard);
        return item switch
        {
            ThreadCatalogueItem.Custom => new(ThreadStandingKind.UserDefined),
            ThreadCatalogueItem.Square => new(ThreadStandingKind.Publishers, ThreadCatalogueBasis.InferredFromPublishedNumbers,
                Sources: SquareThreadCatalogue.SourceDescription),
            ThreadCatalogueItem.Knuckle => FromFamilyStanding(KnuckleThreadCatalogue.Standing),
            ThreadCatalogueItem.Pg => FromFamilyStanding(PgThreadCatalogue.Standing),
            _ => new(ThreadStandingKind.Publishers),
        };
    }

    private static ThreadStanding FromFamilyStanding(ThreadCatalogueStanding standing) =>
        new(ThreadStandingKind.Publishers, standing.Sizes, standing.Dimensions, standing.Sources);

    private static string GetNominal(ThreadCatalogueEntry thread)
    {
        var designation = thread.Designation;
        var end = thread.Item switch
        {
            ThreadCatalogueItem.BsppG or ThreadCatalogueItem.BsptR or ThreadCatalogueItem.Pg => -1,
            ThreadCatalogueItem.WhitworthBsw or ThreadCatalogueItem.WhitworthBsf => designation.LastIndexOf(' '),
            ThreadCatalogueItem.Ba => designation.Length - 2,
            ThreadCatalogueItem.Custom => designation.IndexOf('x'),
            _ when GetItem(thread.Item).Unit == ThreadCatalogueUnit.Inch => designation.LastIndexOf('-'),
            _ => designation.LastIndexOf('x'),
        };
        return end < 0 ? designation : designation[..end].TrimEnd();
    }
}
