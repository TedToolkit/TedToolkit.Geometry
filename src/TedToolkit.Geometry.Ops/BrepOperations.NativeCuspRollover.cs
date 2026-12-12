// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Cusp retry on the untouched operand in solidcore-ops/src/blend.rs::blend_impl_in.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundNativeCuspRolloverSelection(
        BrepRecord body, Brep? source, BrepEdgeRound first, BrepEdgeRound second, CancellationToken cancellationToken)
    {
        var a = body.Edges[first.Edge.Index];
        var b = body.Edges[second.Edge.Index];
        if (a.StartVertex is not int start || a.EndVertex is not int end || start == end ||
            b.StartVertex is not int from || b.EndVertex is not int to || from == to ||
            ((from == start || to == start) == (from == end || to == end)))
            return null;

        source ??= BrepConverter.ToKernel(body, validateTopology: true);
        if (!IsSingleRunOutSolid(source))
            return null;
        try
        {
            var tolerance = Math.Min(1e-8, source.Tolerance / 20);
            if (!ExactRoundBuilder.TryConstructNativeCuspRollover(source, first, second, tolerance, cancellationToken,
                    out var rolled, out var made) ||
                !TryValidatePostFootRoundRecord(rolled, cancellationToken, out var record))
                return null;
            return (record, [.. made.OrderBy(face => face.Index)]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            // An unsuccessful two-pass construction leaves the existing selected-round fallbacks available.
            return null;
        }
    }
}
