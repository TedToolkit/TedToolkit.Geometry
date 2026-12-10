// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable thread catalogue queries from solidcore-ops/src/threads.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Gets the designations the item lists, in catalogue order.</summary>
    /// <param name="item">The catalogue item.</param>
    /// <returns>The listed designations, or an empty array if the item lists no sizes.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The item is unrecognized.</exception>
    public static ImmutableArray<string> GetDesignations(ThreadItemRecord item) =>
        [.. ThreadCatalogue.GetEntries(ThreadCatalogueConverter.ToKernel(item)).Select(entry => entry.Designation)];

    /// <summary>Gets the designations the item supplies on the requested side, in catalogue order.</summary>
    /// <param name="item">The catalogue item.</param>
    /// <param name="side">The requested thread side.</param>
    /// <returns>The supported designations, or an empty array. On the internal side, each ISO 7-1 R size supplies Rc followed by Rp.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The item or side is unrecognized.</exception>
    public static ImmutableArray<string> GetDesignations(ThreadItemRecord item, ThreadSideRecord side) =>
        [.. ThreadCatalogue.GetEntries(ThreadCatalogueConverter.ToKernel(item), ThreadGrooveConverter.ToKernel(side))
            .Select(entry => entry.Designation)];

    /// <summary>Finds the first listed designation whose major diameter and pitch each differ from the input by less than 0.000000001 millimetre.</summary>
    /// <param name="item">The catalogue item.</param>
    /// <param name="majorDiameterMillimetres">The basic major diameter, in millimetres.</param>
    /// <param name="pitchMillimetres">The axial pitch, in millimetres.</param>
    /// <param name="designation">The designation exactly as listed, or <see langword="null"/> if no size matches.</param>
    /// <returns><see langword="true"/> if a listed size matches both dimensions.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The item is unrecognized.</exception>
    public static bool TryFindSizeMillimetres(ThreadItemRecord item, double majorDiameterMillimetres, double pitchMillimetres,
        [NotNullWhen(true)] out string? designation)
    {
        var found = ThreadCatalogue.TryFindSizeMillimetres(ThreadCatalogueConverter.ToKernel(item), majorDiameterMillimetres,
            pitchMillimetres, out var entry);
        designation = found ? entry.Designation : null;
        return found;
    }

    /// <summary>Gets listed designations whose basic major diameter differs by less than 0.000000001 millimetre.</summary>
    /// <param name="item">The catalogue item.</param>
    /// <param name="majorDiameterMillimetres">The basic major diameter, in millimetres.</param>
    /// <returns>The matching designations in descending pitch order, or an empty array.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The item is unrecognized.</exception>
    public static ImmutableArray<string> GetSizesAtMajorDiameterMillimetres(ThreadItemRecord item, double majorDiameterMillimetres) =>
        [.. ThreadCatalogue.GetSizesAtMajorDiameterMillimetres(ThreadCatalogueConverter.ToKernel(item), majorDiameterMillimetres)
            .Select(entry => entry.Designation)];

    /// <summary>Gets the largest basic major diameter of the item's listed sizes.</summary>
    /// <param name="item">The catalogue item.</param>
    /// <returns>The diameter in millimetres, or <see langword="null"/> if the item lists no sizes.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The item is unrecognized.</exception>
    public static double? GetLargestMajorDiameterMillimetres(ThreadItemRecord item) =>
        ThreadCatalogue.GetLargestMajorDiameterMillimetres(ThreadCatalogueConverter.ToKernel(item));
}
