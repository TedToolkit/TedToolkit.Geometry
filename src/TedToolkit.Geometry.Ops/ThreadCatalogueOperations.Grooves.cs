// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable catalogue cutter dispatch from solidcore-ops/src/threads.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Gets the basic or class-modelled cutting groove of a portable thread designation.</summary>
    public static bool TryGetGroove(string? designation, ThreadSideRecord side, out ThreadGrooveRecord groove,
        out ThreadCatalogueRefusalRecord refusal, ThreadClassRecord? toleranceClass = null)
    {
        const string OtherSide = "Use a tolerance class for the side being cut.";
        groove = default;
        if (!TryReadStrictDesignation(designation, out var reading, out refusal))
            return false;
        if (side is not (ThreadSideRecord.External or ThreadSideRecord.Internal))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: "Choose an external or internal thread side.");
            return false;
        }
        if (toleranceClass is { Side: not (ThreadSideRecord.External or ThreadSideRecord.Internal) } badClass)
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.ClassNotOffered, null, null, null, badClass);
            return false;
        }

        var lookup = reading.IsSpecialButtress ? designation?.Trim() : reading.Thread.Designation;
        var kernelSide = ThreadGrooveConverter.ToKernel(side);
        var kernelClass = toleranceClass is { } requested ? ThreadCatalogueConverter.ToKernel(requested) : (ThreadCatalogueClass?)null;
        if (kernelClass is { } familyClass && familyClass.Side != kernelSide &&
            IsOfferedInchButtressFamilyClass(reading, lookup, familyClass))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: OtherSide);
            return false;
        }
        if (ThreadCatalogue.TryGetGroove(lookup, kernelSide, out var result, kernelClass))
        {
            groove = ThreadGrooveConverter.ToRecord(result);
            return true;
        }
        if (toleranceClass is { } selected && !TryGetClassLimits(lookup, selected, out _, out refusal))
            return false;

        refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null,
            Detail: toleranceClass is { } given && given.Side != side ? OtherSide : "The requested thread does not define a cutting groove.");
        return false;
    }

    /// <summary>Gets the diameter at the crest of the thread groove, in millimetres.</summary>
    public static bool TryGetModelledCrestDiameter(string? designation, ThreadSideRecord side, out double diameterMillimetres,
        out ThreadCatalogueRefusalRecord refusal, ThreadClassRecord? toleranceClass = null)
    {
        diameterMillimetres = default;
        if (!TryGetGroove(designation, side, out var groove, out refusal, toleranceClass))
            return false;
        diameterMillimetres = 2 * groove.CrestRadius;
        return true;
    }
}
