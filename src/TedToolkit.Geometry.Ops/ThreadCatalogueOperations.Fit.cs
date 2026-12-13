// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts span and fits from solidcore-ops/src/threads.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Gets the basic inner and outer radii of a thread on the requested side.</summary>
    /// <param name="designation">The thread designation read according to its standard.</param>
    /// <param name="side">The external or internal side.</param>
    /// <param name="span">The inner and outer radii in millimetres on success.</param>
    /// <param name="refusal">The designation, side, or geometry diagnostic on refusal.</param>
    /// <returns>Whether the thread's radial span was resolved.</returns>
    public static bool TryGetSpan(string? designation, ThreadSideRecord side, out (double InnerMillimetres, double OuterMillimetres) span,
        out ThreadCatalogueRefusalRecord refusal)
    {
        span = default;
        if (!TryReadFitThread(designation, side, out var entry, out var kernelSide, out refusal))
            return false;
        try
        {
            if (ThreadCatalogue.TryGetSpan(entry, kernelSide, out span))
                return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            span = default;
        }
        refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: "The thread does not define a basic radial span.");
        return false;
    }

    /// <summary>Checks whether the resolved thread fits a measured shaft or hole.</summary>
    /// <param name="designation">The thread designation read according to its standard.</param>
    /// <param name="side">The external or internal side.</param>
    /// <param name="diameterMillimetres">The measured diameter in millimetres. A nonpositive or nonfinite value gives a negative fit result.</param>
    /// <param name="fits">Whether the diameter fits when the check succeeds.</param>
    /// <param name="refusal">The designation, side, or geometry diagnostic on refusal.</param>
    /// <returns>Whether the fit check completed.</returns>
    public static bool TryCheckFit(string? designation, ThreadSideRecord side, double diameterMillimetres, out bool fits,
        out ThreadCatalogueRefusalRecord refusal)
    {
        fits = false;
        if (!TryReadFitThread(designation, side, out var entry, out var kernelSide, out refusal))
            return false;
        try
        {
            if (ThreadCatalogue.TryCheckFit(entry, diameterMillimetres, kernelSide, out fits))
                return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            fits = false;
        }
        refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null,
            Detail: "The thread dimensions or radial span could not be resolved.");
        return false;
    }

    private static bool TryReadFitThread(string? designation, ThreadSideRecord side, out ThreadCatalogueEntry entry,
        out ThreadSide kernelSide, out ThreadCatalogueRefusalRecord refusal)
    {
        entry = default;
        kernelSide = default;
        if (!TryReadStrictDesignation(designation, out var reading, out refusal))
            return false;
        if (side is not (ThreadSideRecord.External or ThreadSideRecord.Internal))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: "Choose an external or internal thread side.");
            return false;
        }
        entry = reading.Thread;
        kernelSide = ThreadGrooveConverter.ToKernel(side);
        return true;
    }
}
