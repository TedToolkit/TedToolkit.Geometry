// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the joined overflow passes in blend/fillet_executive/session/overflow_first.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryRoundNotchedBoxOutline(ReadOnlySpan<BrepEdgeRound> selection, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made)
    {
        result = null;
        made = [];
        token.ThrowIfCancellationRequested();
        if (selection.Length != 4 || !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var radius = selection[0].Radius;
        foreach (var round in selection)
            if (round.Radius != radius)
                return false;

        try
        {
            if (ReadNotchedOutlineStock(selection, tolerance, token) is not { } stock ||
                !CanRoundNotchedOutline(stock, radius, Math.Max(32 * tolerance, 8 * Tolerance), out var overlap))
                return false;

            var size = stock.Size;
            var frame = stock.Frame;
            var blank = BrepPrimitives.CreateBox(frame, size.X, size.Y, size.Z).WithTolerance(Tolerance);
            Point3d[] picks =
            [
                new(size.X / 2, 0, size.Z), new(size.X, size.Y / 2, size.Z),
                new(size.X / 2, size.Y, size.Z), new(0, size.Y / 2, size.Z),
            ];
            var rounds = new BrepEdgeRound[picks.Length];
            for (var i = 0; i < picks.Length; i++)
            {
                var point = frame.ToWorld(picks[i]);
                var guides = Enumerable.Range(0, blank.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
                    blank.ClosestPointOnEdge(id, point) is { Distance: var gap, EdgeParameter: { } t } && gap <= tolerance &&
                    blank.GetEdge(id).Interval is var range && range.Min < t && t < range.Max).ToArray();
                if (guides is not [var guide])
                    return false;
                rounds[i] = new(guide, radius);
            }

            // The removed corner lies below the roof. The full four-side envelope therefore has the same material as
            // both adjacent passes once the three original notch planes remove their part of the shared corner.
            if (!ExactRoundBuilder.TryRoundSelectedBoxEdges(blank, rounds, out var unaligned, out _, tolerance, token) ||
                AlignGeneratedMitres(unaligned, stock.GeometryBound, token) is not { } aligned)
                return false;
            var origin = frame.ToWorld(new Point3d(size.X - stock.NotchX, -overlap, -overlap));
            var cutter = BrepPrimitives.CreateBox(frame.Translate(origin.OffsetFrom(frame.Origin)), stock.NotchX + overlap,
                stock.NotchY + overlap, stock.NotchHeight + overlap).WithTolerance(Tolerance);
            var clipped = Boolean(aligned, cutter, BrepBooleanOperation.Difference, cancellationToken: token);
            if (clipped is not { Faces.Length: 13, Edges.Length: 30, Vertices.Length: 19 } || clipped.GetMaterialCensus() != (1, 0) ||
                !clipped.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !clipped.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !MatchesNotchedOutlineVolume(clipped, stock, radius, overlap))
                return false;

            var newFaces = Enumerable.Range(0, clipped.Faces.Length).Select(index => new BrepFaceId(index))
                .Where(id => clipped.GetFace(id).SurfaceLabel is CylinderFaceLabel cylinder &&
                    Math.Abs(cylinder.Radius - radius) <= stock.GeometryBound).ToArray();
            if (newFaces.Length != 4)
                return false;
            result = clipped;
            made = newFaces;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }
    }

    private static bool CanRoundNotchedOutline(NotchedOutlineStock stock, double radius, double reach, out double overlap)
    {
        overlap = stock.NotchHeight - (stock.Size.Z - radius);
        if (!(double.IsFinite(radius) && radius > 2 * reach && stock.Size.Z - radius > reach &&
            Math.Min(stock.Size.X, stock.Size.Y) - 2 * radius > reach && overlap > reach && overlap <= radius / 2 &&
            Math.Max(stock.NotchX, stock.NotchY) < radius - reach))
            return false;
        var strip = overlap * (overlap / (radius + Math.Sqrt((radius - overlap) * (radius + overlap))));
        return Math.Min(stock.NotchX, stock.NotchY) - strip > reach;
    }

    private static bool MatchesNotchedOutlineVolume(Brep clipped, NotchedOutlineStock stock, double radius, double overlap)
    {
        // At depth t into the round the already empty notch removes two strips. Evaluate their union in a
        // cancellation-free form. The supported overlap ends before half the radius, away from the square-root endpoint.
        var credit = 0d;
        foreach (var source in GaussLegendreRule.GetNodes(16))
        {
            var node = source.MapTo(0, overlap);
            var t = node.Location;
            var strip = t * (t / (radius + Math.Sqrt((radius - t) * (radius + t))));
            credit += node.Weight * strip * (stock.NotchX + stock.NotchY - strip);
        }
        var size = stock.Size;
        var section = radius * radius * (1 - Math.PI / 4);
        var mitre = radius * radius * radius * (5d / 3 - Math.PI / 2);
        var expected = size.X * size.Y * size.Z - stock.NotchX * stock.NotchY * stock.NotchHeight -
            2 * (size.X + size.Y) * section + 4 * mitre + credit;
        return double.IsFinite(expected) && expected > 0 && Math.Abs(clipped.GetVolume(1e-9) - expected) <= 1e-10 * expected;
    }
}
