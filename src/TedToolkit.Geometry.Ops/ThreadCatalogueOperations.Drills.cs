// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable tap-drill queries from solidcore-ops/src/threads.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Gets the listed or rule-supplied tap drills of a portable thread designation.</summary>
    public static bool TryGetTapDrills(string? designation, out ImmutableArray<ThreadCatalogueTapDrillRecord> drills, out ThreadCatalogueRefusalRecord refusal)
    {
        drills = [];
        refusal = default;
        if (!ThreadCatalogue.TryReadDesignationAsWritten(designation, out var reading, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
            return false;
        }
        if (!ThreadCatalogue.TryGetTapDrills(reading.Thread.Designation, out var resolved))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null);
            return false;
        }
        drills = [.. resolved.Select(ThreadCatalogueConverter.ToRecord)];
        return true;
    }

    /// <summary>Gets the default tap drill and the table and unit of its published source.</summary>
    public static bool TryGetDefaultDrill(string? designation, out ThreadCatalogueDefaultDrillRecord drill, out ThreadCatalogueRefusalRecord refusal)
    {
        drill = default;
        refusal = default;
        if (!ThreadCatalogue.TryReadDesignationAsWritten(designation, out var reading, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
            return false;
        }
        if (!ThreadCatalogue.TryGetDefaultDrill(reading.Thread.Designation, out var resolved))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null);
            return false;
        }
        drill = ThreadCatalogueConverter.ToRecord(resolved);
        return true;
    }

    /// <summary>Gets the ordered drill diameter limits in millimetres for a tapped hole.</summary>
    /// <param name="designation">The thread designation.</param>
    /// <param name="range">The acceptable minimum and maximum drill diameters in millimetres.</param>
    /// <param name="refusal">The reason the designation, class, or drill range was refused.</param>
    /// <param name="toleranceClass">The optional internal tolerance class whose minor diameter limits apply.</param>
    /// <remarks>Without a class, the range comes from the basic minor diameter and standard drill. A taper thread uses its minor diameter at the gauge plane and the drill at its small end.</remarks>
    public static bool TryGetTapDrillRange(string? designation, out (double MinimumMillimetres, double MaximumMillimetres) range,
        out ThreadCatalogueRefusalRecord refusal, ThreadClassRecord? toleranceClass = null)
    {
        range = default;
        refusal = default;
        if (!ThreadCatalogue.TryReadDesignationAsWritten(designation, out var reading, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
            return false;
        }

        var lookup = reading.IsSpecialButtress ? designation?.Trim() : reading.Thread.Designation;
        ThreadCatalogueClass? selected = null;
        if (toleranceClass is { } requested)
        {
            if (!TryResolveTapDrillClass(lookup, reading.Thread.Item, requested, out var resolved))
            {
                refusal = new(ThreadCatalogueRefusalKindRecord.ClassNotOffered, null, null, null, requested);
                return false;
            }
            if (resolved.Side == ThreadSide.External)
            {
                refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: "A tapped hole takes an internal tolerance class.");
                return false;
            }
            selected = resolved;
        }

        try
        {
            if (ThreadCatalogue.TryGetTapDrillRange(lookup, out range, selected))
                return true;
        }
        catch (ArgumentException error)
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: error.Message);
            return false;
        }
        catch (ArithmeticException)
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null);
            return false;
        }
        refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null);
        return false;
    }

    private static bool TryResolveTapDrillClass(string? designation, ThreadCatalogueItem item, ThreadClassRecord requested,
        out ThreadCatalogueClass toleranceClass)
    {
        toleranceClass = default;
        if (requested.Side is not (ThreadSideRecord.External or ThreadSideRecord.Internal))
            return false;
        toleranceClass = ThreadCatalogueConverter.ToKernel(requested);
        return (ThreadCatalogue.TryGetClasses(designation, out var offered) && offered.Contains(toleranceClass)) ||
            (item is ThreadCatalogueItem.IsoMetricCoarse or ThreadCatalogueItem.IsoMetricFine &&
             MetricThreadToleranceClass.TryParse(requested.Name, out var metric) && metric.Side == toleranceClass.Side && metric.ToString() == requested.Name);
    }
}
