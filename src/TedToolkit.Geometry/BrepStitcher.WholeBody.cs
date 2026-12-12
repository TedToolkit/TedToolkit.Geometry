// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBrep::StitchAndOrient, StitchFaces, and OrientTrimmedSurfaces in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    /// <summary>Sews all eligible boundaries and orients the resulting face surfaces.</summary>
    /// <param name="source">The input B-rep snapshot.</param>
    /// <param name="modelTolerance">The positive finite body tolerance in model units.</param>
    /// <returns>The sewn snapshot with oriented surface charts.</returns>
    /// <exception cref="ArgumentNullException">The input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The body tolerance is invalid.</exception>
    public static Brep StitchAndOrient(Brep source, double modelTolerance = 1e-5) =>
        StitchAndOrient([source], modelTolerance);

    /// <summary>Assembles snapshots, sews their eligible boundaries, and orients the resulting face surfaces.</summary>
    /// <param name="sources">The input snapshots in stitch representative preference order.</param>
    /// <param name="modelTolerance">The positive finite body tolerance in model units.</param>
    /// <returns>The sewn snapshot with oriented surface charts.</returns>
    /// <remarks>
    /// A first pass uses twice the body tolerance up to 0.001 model units. If at least two
    /// lamina edges remain, a second pass uses twenty times the first tolerance.
    /// Both passes can squeeze short edges, split edges near vertices, and remove laminar slivers.
    /// When lamina edges remain, shared edges drive normal unification. Otherwise the
    /// exterior solid boundaries use outward-facing charts.
    /// </remarks>
    /// <exception cref="ArgumentNullException">An input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The body tolerance is invalid.</exception>
    public static Brep StitchAndOrient(ReadOnlySpan<Brep> sources, double modelTolerance = 1e-5) =>
        StitchAndOrientCore(sources, modelTolerance, null, default);

    internal static Brep StitchAndOrient(ReadOnlySpan<Brep> sources, double modelTolerance,
        CancellationToken cancellationToken) => StitchAndOrientCore(sources, modelTolerance, null, cancellationToken);

    private static Brep StitchAndOrientCore(ReadOnlySpan<Brep> sources, double modelTolerance,
        List<BrepStitchClosure>? closures, CancellationToken cancellationToken)
    {
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));

        cancellationToken.ThrowIfCancellationRequested();
        var tolerance = 2 * Math.Min(modelTolerance, .0005);
        var sewn = SewWholeBody(Compose(sources), tolerance, new(1, closures, cancellationToken));
        if (sewn.RemainingLaminaEdgeCount > 1)
            sewn = SewWholeBody(sewn.Body, 20 * tolerance, new(2, closures, cancellationToken));

        cancellationToken.ThrowIfCancellationRequested();
        return OrientTrimmedSurfaces(sewn.Body, unifyOnly: sewn.RemainingLaminaEdgeCount != 0, modelTolerance: modelTolerance).Body;
    }

    private static BrepAdvancedStitchResult SewWholeBody(Brep source, double tolerance, ClosureTracking tracking)
    {
        var options = new BrepAdvancedStitchOptions(SqueezeSmallEdges: true, RemoveLaminarSlivers: true);
        var prepared = RemoveSlivers(source, tolerance / 2);
        return new StitchState(prepared, solid: false, wellFormed: false, advanced: options, fastEdgeCompare: true,
                closureTracking: tracking)
            .RunAdvanced(tolerance);
    }
}
