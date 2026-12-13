// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the consumed-round opening in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellConsumedMitredBottomOpening(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage = null)
    {
        var stock = TryReadMitredBottomOpeningStock(opening, wall, cancellationToken, MitredBottomRoundRegime.Consumed);
        var coincident = stock is null;
        stock ??= TryReadMitredBottomOpeningStock(opening, wall, cancellationToken, MitredBottomRoundRegime.Coincident);
        if (stock is null)
            return null;

        var scale = Math.Max(stock.Frame.Origin.MaximumMagnitude, Math.Max(stock.Width, Math.Max(stock.Depth, stock.Height)));
        var placement = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(1024)).High;
        var room = ((RoundedInterval)stock.GeometryError).TightAdd(2 * placement).High;
        var twiceWall = ((RoundedInterval)wall).TightMultiply(2);
        if (!(placement > 0 && placement < tolerance / 8 && (coincident ? stock.Radius == wall :
                ((RoundedInterval)wall).TightSubtract(stock.Radius).Low > room) &&
            ((RoundedInterval)stock.Width).TightSubtract(twiceWall).Low > room &&
            ((RoundedInterval)stock.Depth).TightSubtract(twiceWall).Low > room &&
            ((RoundedInterval)stock.Height).TightSubtract(wall).Low > room))
            return null;

        try
        {
            var width = stock.Width - 2 * wall;
            var depth = stock.Depth - 2 * wall;
            var top = stock.Height - wall;
            // The original rounds never reach farther in than their bottom tangent rails.
            // The sharp inset either leaves a collar or reuses the complete authored mouth.
            cancellationToken.ThrowIfCancellationRequested();
            var frame = stock.Frame.Translate(stock.Frame.ToWorld(new Vector3d(wall, wall, 0)));
            var cavity = BrepPrimitives.CreateBox(frame, width, depth, top);
            if (!cavity.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                ReadConsumedMitredBottomPortal(cavity, stock, wall, top, placement) is not { } portal)
                return null;
            List<BooleanEdgeMate>? coincidentMates = null;
            if (coincident)
            {
                var originalRim = GetFaceEdgeIds(opening);
                var cavityRim = cavity.GetFaceEdgeIds(portal);
                if (originalRim.Length != 4 || cavityRim.Length != 4 ||
                    !originalRim.All(id => IsAffine(GetEdge(id))) || !cavityRim.All(id => IsAffine(cavity.GetEdge(id))) ||
                    FindBooleanPerimeterMates(this, cavity, originalRim, cavityRim, placement, cancellationToken,
                        certifyCurves: true) is not { } mates)
                    return null;
                coincidentMates = mates;
            }
            ShellLineage? assembly = null;
            if (lineage is not null)
            {
                if (ReadConsumedMitredBottomOrigins(cavity, stock, portal, wall, top, placement, cancellationToken,
                        coincidentMates) is not { } origins)
                    return null;
                assembly = new ShellLineage(outerOffset: false);
                assembly.ReadOpenBranchCells(this, origins);
            }
            Brep? shell;
            if (coincident)
            {
                shell = AssemblePlanarInterface(CompletePortal(this), [opening], CompletePortal(cavity), [portal],
                    subtract: true, keepPlanarSeams: true, tolerance, cancellationToken, assembly);
            }
            else
            {
                if (BrepStitcher.ImprintPlanarInterface(this, opening, cavity, portal, cancellationToken,
                        trackOrigins: assembly is not null) is not { } join)
                    return null;
                shell = AssemblePlanarInterface(join.First.Imprint, join.First.Removed, join.Second.Imprint, join.Second.Removed,
                    subtract: true, keepPlanarSeams: true, tolerance, cancellationToken, assembly);
            }
            var counts = coincident ? (14, 28, 16) : (15, 32, 20);
            if (shell is null || !shell.IsManifoldSolid || shell.GetMaterialCensus() != (1, 0) ||
                (shell._faces.Length, shell._edges.Length, shell._vertices.Length) != counts ||
                !shell.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            var collars = shell._faces.Where(face => ReferenceEquals(face.NurbsForm, GetFace(opening).NurbsForm)).ToArray();
            if (coincident ? collars.Length != 0 : collars is not [var collar] || collar.Loops.Length != 2)
                return null;

            // Both portal joins must keep every original spatial carrier and clock.
            foreach (var edge in _edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (shell._edges.Count(other => ReferenceEquals(edge.Curve, other.Curve) && edge.Interval == other.Interval) != 1)
                    return null;
            }
            if (assembly is not null)
            {
                if (assembly.Faces is not { } faces || faces.Length != shell._faces.Length || faces.Any(face => face.Length != 1) ||
                    assembly.Edges is not { } edges || edges.Length != shell._edges.Length ||
                    edges.Count(edge => edge.Length == 0) != (coincident ? 0 : 4) || edges.Any(edge => edge.Length > 1))
                    return null;
                if (!coincident && (
                    FindMitredRetainedFace(shell, GetFace(opening)) is not { } resultCollar ||
                    shell.GetFaceEdgeIds(resultCollar).Count(id => edges[id.Index].Length == 0) != 4))
                    return null;
                lineage!.ReadBoundary(assembly);
            }
            return shell;

            PlanarBooleanImprint CompletePortal(Brep body) => assembly is null ? new(body, [], null) :
                new(body, Enumerable.Range(0, body._faces.Length).Select(i => (new BrepFaceId(i), (Point3d?)null)).ToArray(),
                    Enumerable.Range(0, body._edges.Length).ToArray());

            static bool IsAffine(BrepEdge edge) => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is
                { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true };
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static BrepFaceId? ReadConsumedMitredBottomPortal(Brep cutter, MitredBottomOpeningStock stock, double wall,
        double top, double budget)
    {
        var sides = 0;
        foreach (var vertex in cutter._vertices)
        {
            var point = ToMitredBottomLocal(stock.Frame, vertex.Point);
            var x = Axis(point.X, wall, stock.Width - wall);
            var y = Axis(point.Y, wall, stock.Depth - wall);
            var z = Axis(point.Z, 0, top);
            if (x < 0 || y < 0 || z < 0)
                return null;
            sides |= 1 << (x + 2 * y + 4 * z);
        }
        if (sides != 255)
            return null;
        BrepFaceId? portal = null;
        for (var i = 0; i < cutter._faces.Length; i++)
        {
            var face = cutter._faces[i];
            if (face.Plane is null || face.Loops.Length != 1 || cutter.GetLoop(face.Loops[0]).TrimCount != 4)
                continue;
            var flat = true;
            foreach (var point in face.Surface.ControlPoints)
                flat &= ToMitredBottomLocal(stock.Frame, point).Z.Magnitude <= budget;
            if (!flat)
                continue;
            if (portal.HasValue)
                return null;
            portal = new(i);
        }
        return portal;

        int Axis(RoundedInterval position, double low, double high) =>
            position.TightSubtract(low).Magnitude <= budget ? 0 : position.TightSubtract(high).Magnitude <= budget ? 1 : -1;
    }
}
