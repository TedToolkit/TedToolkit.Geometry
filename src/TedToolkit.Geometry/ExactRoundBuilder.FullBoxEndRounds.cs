// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-round rail meeting in fillet_executive/session/touching_rails.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundFullBoxEnds(Brep source, ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (rounds.Length is not (2 or 4) || !(source.Tolerance > 0))
            return false;
        var radius = rounds[0].Radius;
        var reach = Math.Min(tolerance, source.Tolerance / 16);
        if (!(radius > 64 * reach) || !double.IsFinite(2 * radius))
            return false;

        try
        {
            Span<int> sites = stackalloc int[8];
            Span<BrepFaceId> sides = stackalloc BrepFaceId[6];
            if (!TryReadRoundBox(source, rounds[0].Edge, reach, sites, sides, out var frame, out var size) ||
                !IsSignedCoordinateAxis(frame.XAxis) || !IsSignedCoordinateAxis(frame.YAxis))
                return false;

            var selected = 0;
            foreach (var round in rounds)
            {
                var guide = source.GetEdge(round.Edge);
                var a = sites[guide.StartVertex!.Value.Index];
                var b = sites[guide.EndVertex!.Value.Index];
                var pick = 1 << (a & 3);
                if (round.Radius != radius || (a ^ b) != 4 || (selected & pick) != 0)
                    return false;
                selected |= pick;
            }

            var alongX = selected is 5 or 10 or 15 && IsExactFullRoundBoxSpan(source, frame.YAxis, 2, size.Y, radius, sites);
            var alongY = selected is 3 or 12 or 15 && IsExactFullRoundBoxSpan(source, frame.XAxis, 1, size.X, radius, sites);
            if (alongX == alongY || !HasFullRoundSource(source, frame, size, sites, reach, cancellationToken))
                return false;

            var (length, width, left, right) = alongX
                ? (size.X, size.Y, selected != 10, selected != 5)
                : (size.Y, size.X, selected != 12, selected != 3);
            var reserved = (left && right ? 2 : 1) * radius;
            if (((RoundedInterval)length).TightSubtract(reserved).Low <= 64 * reach)
                return false;
            if (alongY && !Frame3d.TryCreate(frame.Origin.Along(frame.XAxis, size.X), frame.YAxis, frame.XAxis.Scale(-1), out frame))
                return false;

            var built = BrepPrimitives.CreateFullBoxEndRounds(frame, length, width, size.Z, radius, left, right, source.Tolerance);
            if (built.Faces.Length != 6 || built.Edges.Length != 12 || built.Vertices.Length != 8 ||
                !built.IsManifoldSolid || built.GetMaterialCensus() != (1, 0) ||
                !built.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            var liftRoom = Math.Min(1e-7, source.Tolerance / 8);
            for (var i = 0; i < built.Edges.Length; i++)
                if (!built.TryBoundEdgeTrimGap(new(i), liftRoom, out _, cancellationToken))
                    return false;

            rounded = built;
            return true;

        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool IsSignedCoordinateAxis(Vector3d axis) => axis is
        { X: 1 or -1, Y: 0, Z: 0 } or { X: 0, Y: 1 or -1, Z: 0 } or { X: 0, Y: 0, Z: 1 or -1 };

    private static bool IsExactFullRoundBoxSpan(Brep source, Vector3d direction, int acrossMask, double span, double radius,
        ReadOnlySpan<int> sites)
    {
        if (span != 2 * radius)
            return false;
        var first = source.GetVertex(new(sites.IndexOf(0))).Point;
        var last = source.GetVertex(new(sites.IndexOf(acrossMask))).Point;
        var width = FloatingPointExpansion.AddWithResidual(last.GetSignedProjection(default, direction),
            -first.GetSignedProjection(default, direction));
        return width.Sum == span && width.Residual == 0;
    }

    private static bool HasFullRoundSource(Brep source, Frame3d frame, Vector3d size, ReadOnlySpan<int> sites,
        double reach, CancellationToken cancellationToken, bool allowRayTraversal = false)
    {
        for (var i = 0; i < source.Vertices.Length; i++)
        {
            var vertex = source.GetVertex(new(i));
            var site = sites[i];
            var expected = frame.ToWorld(new Point3d((site & 1) == 0 ? 0 : size.X,
                (site & 2) == 0 ? 0 : size.Y, (site & 4) == 0 ? 0 : size.Z));
            if (vertex.Point != expected || vertex.MassAttribute is not null ||
                vertex.Tolerance != 0 && vertex.Tolerance != source.Tolerance)
                return false;
        }
        foreach (var face in source.Faces)
        {
            if (face is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, ScrewSweepDefinition: null, MassAttribute: null } ||
                face.Tolerance != 0 && face.Tolerance != source.Tolerance)
                return false;
            var loop = source.GetLoop(face.Loops[0]);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i).ParameterCurve;
                if (!HasUnitClock(trim) || trim is BoundedUvCurve bounded && !HasUnitClock(bounded.Source))
                    return false;
            }
        }

        for (var i = 0; i < source.Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = source.GetEdge(new(i));
            if (edge.MassAttribute is not null || edge.CurveLabel is not null || edge.IsNativeBareLine is not null ||
                !allowRayTraversal && edge.RayTraversalIsReversed || edge.Tolerance != 0 && edge.Tolerance != source.Tolerance ||
                edge.Interval is not { Min: 0, Max: 1 } || !HasUnitClock(edge.Curve) ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                    { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } ||
                !source.TryBoundEdgeTrimGap(new(i), reach, out _, cancellationToken))
                return false;
        }

        return source.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
            source.GetCertifiedVolumeSign() == BrepVolumeSign.Positive;

        static bool HasUnitClock(ICurve3d? curve) => curve is { DomainStart: 0, DomainEnd: 1 };
    }
}
