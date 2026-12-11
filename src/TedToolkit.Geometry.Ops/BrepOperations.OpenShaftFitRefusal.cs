// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open-end radius refusal and sized_on in solidcore-ops/src/blend.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static BrepSelectedRoundRefusal.EndPastSideEdge? TryReadOpenShaftFitRefusal(BrepRecord body, Brep? source,
        BrepEdgeRound round, CancellationToken token)
    {
        if (body.Faces is not { IsDefault: false, Length: 4 } || body.Edges.Length != 6 ||
            body.Vertices is not { IsDefault: false, Length: 4 } || body.Loops is not { IsDefault: false, Length: 4 } ||
            body.Edges[round.Edge.Index] is not { Curve: SplineCurveRecord { Degree: 2 }, CurveLabel: null or EllipseRecord,
                IsRayTraversalReversed: false, MassAttribute: null, NativeCarrier: null })
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            var tolerance = Math.Min(1e-8, source.Tolerance / 20);
            if (!ExactRoundBuilder.TryReadOpenShaftFlatEndFit(source, round, tolerance, token, out var retry, out var at, out var radius) ||
                !TryValidatePostFootRoundRecord(retry, token, out _))
                return null;
            return new(round.Edge, new(at.X, at.Y, at.Z), radius);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
