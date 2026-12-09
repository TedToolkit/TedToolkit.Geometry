// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's blend/fillet_executive/session/trim_at_creases.rs::note_fit_of_corners_taking_the_edge.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadSelectedBoxCornerFit(Brep body, ReadOnlySpan<BrepEdgeRound> rounds,
        CancellationToken cancellationToken, out (BrepEdgeId Edge, Point3d EdgeMidpoint, double FitRadius) fit)
    {
        fit = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (rounds.Length != 3 || rounds[0].Radius != rounds[1].Radius || rounds[0].Radius != rounds[2].Radius)
            return false;

        var radius = rounds[0].Radius;
        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> sides = stackalloc BrepFaceId[6];
        if (!(radius > 1e-12 && double.IsFinite(radius)) ||
            !TryReadRoundBox(body, rounds[0].Edge, 0, masks, sides, out var frame, out _) ||
            !TryAxis(frame.XAxis, out var x) || !TryAxis(frame.YAxis, out var y) || !TryAxis(frame.ZAxis, out var z))
            return false;

        foreach (var id in sides)
        {
            var face = body.GetFace(id);
            if (face.Plane is null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.OffsetDefinition is not null)
                return false;
        }

        var first = body.GetEdge(rounds[0].Edge);
        var second = body.GetEdge(rounds[1].Edge);
        var third = body.GetEdge(rounds[2].Edge);
        var corner = first.StartVertex!.Value;
        if (!Meets(second, corner) || !Meets(third, corner))
            corner = first.EndVertex!.Value;
        if (!Meets(second, corner) || !Meets(third, corner))
            return false;

        var usedAxes = 0;
        (BrepEdgeId Edge, Point3d EdgeMidpoint, double FitRadius)? firstExhausted = null;
        foreach (var (id, _) in rounds)
        {
            var edge = body.GetEdge(id);
            if (edge.Curve is not LineSegment3d line || edge.Interval != new ParameterInterval(0, 1) || edge.CurveLabel is not null)
                return false;
            var mask = masks[edge.StartVertex!.Value.Index] ^ masks[edge.EndVertex!.Value.Index];
            if ((usedAxes & mask) != 0)
                return false;
            usedAxes |= mask;
            if (firstExhausted.HasValue)
                continue;
            var axis = mask == 1 ? x : mask == 2 ? y : z;
            var a = BoxComponent(line.Start.OffsetFrom(default), axis);
            var b = BoxComponent(line.End.OffsetFrom(default), axis);
            var min = Math.Min(a, b);
            var max = Math.Max(a, b);
            var (roundedLength, lengthResidual) = FloatingPointExpansion.AddWithResidual(max, -min);
            if (!double.IsFinite(roundedLength) || !double.IsFinite(lengthResidual))
                return false;

            // One orthogonal trihedral corner consumes one unit of edge per unit radius.
            // The other endpoint has no second selected edge. Equality consumes the whole edge.
            if (radius < roundedLength || (radius == roundedLength && lengthResidual > 0))
                continue;
            var zone = edge.Tolerance;
            var margin = ((RoundedInterval)zone).TightMultiply(1000);
            if (!(margin.IsFinite && margin.Low > 0))
                return false;
            var length = ((RoundedInterval)max).TightSubtract(min);
            var retry = length.TightSubtract(margin).Low;
            if (!(retry > 1e-12 && retry < roundedLength))
                return false;
            firstExhausted = (id, line.Start.Midpoint(line.End), retry);
        }

        if (firstExhausted is not { } result || !result.EdgeMidpoint.IsFinite ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        fit = result;
        return true;

        static bool Meets(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;

        static bool TryAxis(Vector3d axis, out int index)
        {
            index = (Math.Abs(axis.X), Math.Abs(axis.Y), Math.Abs(axis.Z)) switch
            {
                (1d, 0d, 0d) => 0,
                (0d, 1d, 0d) => 1,
                (0d, 0d, 1d) => 2,
                _ => -1,
            };
            return index >= 0;
        }
    }
}
