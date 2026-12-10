// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the first overflow pass in blend/fillet_executive/session/overflow_first.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PlateRoundSkin(Brep Body, BrepVertexId[] Vertices, BrepEdgeId[] Edges, BrepFaceId[] Faces,
        BrepEdgeId Selection);

    private sealed record PlateRoundBore(BrepFaceId Face, BrepLoopId CapLoop, BrepEdgeId Rim,
        CylinderFaceLabel Label, PeriodicBand Band, Frame3d Frame);

    private sealed record PlateRoundSection(BSplineCurve Curve, BSplineCurve RoundTrim, BSplineCurve BoreTrim,
        Point3d Start, Point3d End, double Tolerance);

    internal bool TryRoundConsumedPlanarWallThroughBores(BrepEdgeRound selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId round)
    {
        result = null;
        round = default;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || (uint)selection.Edge.Index >= (uint)_edges.Length ||
            this is not { Faces.Length: 8, Edges.Length: 18, Vertices.Length: 12, Loops.Length: 12 } ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            if (ReadPlateRoundSkin(selection.Edge) is not { } skin ||
                !ExactRoundBuilder.TryRoundConsumedPlanarWall(skin.Body, new(skin.Selection, selection.Radius), tolerance,
                    token, out var rounded, out var skinRound) ||
                GetRadialEdgeUses(selection.Edge) is not [var first, var last] || first.Face == last.Face)
                return false;

            var wall = skin.Faces[skinRound.Index];
            var cap = first.Face == wall ? last.Face : first.Face;
            if (first.Face != wall && last.Face != wall || GetFace(cap).Loops is not [_, var a, var b] ||
                !TryPlateRoundFrame(rounded.GetFace(skinRound), tolerance, out var axis, out var length, out var reverseAxial))
                return false;

            var radius = selection.Radius;
            var guard = Math.Max(32 * tolerance, 8 * Tolerance);
            var width = skin.Body.Vertices.ToArray().Max(vertex => -vertex.Point.OffsetFrom(axis.Origin).Dot(axis.XAxis));
            if (ReadPlateRoundBore(cap, a, skin, axis, radius, token) is not { } boreA ||
                ReadPlateRoundBore(cap, b, skin, axis, radius, token) is not { } boreB || boreA.Face == boreB.Face ||
                !TryClassifyBore(boreA, out var crossesA) || !TryClassifyBore(boreB, out var crossesB) || crossesA == crossesB ||
                boreA.Frame.Origin.OffsetFrom(boreB.Frame.Origin).Length <= boreA.Label.Radius + boreB.Label.Radius + guard ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;

            var near = crossesA ? boreA : boreB;
            var bound = Math.Min(Tolerance * .08, radius * 4e-7);
            if (!(bound > tolerance) || GetPlateRoundSection(near, rounded.GetFace(skinRound).Surface, axis, length,
                    reverseAxial, radius, bound, token) is not { } section ||
                !TryAssemblePlateRoundBore(skin, rounded, skinRound, cap, near, section, tolerance, token, out result))
                return false;
            round = wall;
            return true;

            bool TryClassifyBore(PlateRoundBore bore, out bool crosses)
            {
                crosses = false;
                var center = axis.ToLocal(bore.Frame.Origin);
                var hole = bore.Label.Radius;
                var inset = -center.X;
                if (!(inset > guard && inset + radius - hole > guard && width - inset - hole > guard &&
                        center.Z - hole > guard && length - center.Z - hole > guard))
                    return false;
                crosses = inset < hole - guard;
                return crosses || inset > hole + guard;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            result = null;
            return false;
        }
    }

    private PlateRoundSkin? ReadPlateRoundSkin(BrepEdgeId selected)
    {
        var faces = Enumerable.Range(0, _faces.Length).Select(index => new BrepFaceId(index))
            .Where(id => GetFace(id).SurfaceLabel is null && AffineSurfaceChart.TryCreate(GetFace(id).Surface, out _)).ToArray();
        if (faces.Length != 6 || faces.Any(id => GetFace(id) is not
                { MassAttribute: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, Loops.Length: 1 or 3 }))
            return null;

        var sourceLoops = faces.Select(id => GetLoop(GetFace(id).Loops[0])).ToArray();
        if (sourceLoops.Any(loop => loop is not { Edges.Length: 4, TrimCount: 4 }))
            return null;
        var edges = sourceLoops.SelectMany(loop => loop.Edges.ToArray().Select(use => use.Edge)).Distinct()
            .OrderBy(id => id.Index).ToArray();
        if (edges.Length != 12 || !edges.Contains(selected) || edges.Any(id => GetEdge(id) is not
                { MassAttribute: null, CurveLabel: null, StartVertex: not null, EndVertex: not null }))
            return null;

        var vertices = edges.SelectMany(id => new[] { GetEdge(id).StartVertex!.Value, GetEdge(id).EndVertex!.Value })
            .Distinct().OrderBy(id => id.Index).ToArray();
        if (vertices.Length != 8 || vertices.Any(id => GetVertex(id).MassAttribute is not null))
            return null;
        var skinEdges = edges.Select(id =>
        {
            var edge = GetEdge(id);
            return (edge with { StartVertex = new(Array.IndexOf(vertices, edge.StartVertex!.Value)),
                EndVertex = new(Array.IndexOf(vertices, edge.EndVertex!.Value)) }).WithNativeCarrier(null);
        }).ToArray();
        var skinLoops = sourceLoops.Select(loop => new BrepLoop(loop.Edges.ToArray().Select(use =>
            use with { Edge = new(Array.IndexOf(edges, use.Edge)) }).ToArray())).ToArray();
        var skinFaces = faces.Select((id, index) => GetFace(id).WithLoops([new(index)])).ToArray();
        var shells = _shells.Select(shell => new BrepShell(shell.Region, shell.Faces.ToArray()
            .Where(use => faces.Contains(use.Face)).Select(use => use with { Face = new(Array.IndexOf(faces, use.Face)) }).ToArray()))
            .ToArray();
        var skin = new Brep(vertices.Select(GetVertex).ToArray(), skinEdges, skinLoops, skinFaces, shells, _regions, Tolerance);
        return new(skin, vertices, edges, faces, new(Array.IndexOf(edges, selected)));
    }

    private static bool TryPlateRoundFrame(BrepFace face, double tolerance, out Frame3d frame, out double length,
        out bool reverseAxial)
    {
        frame = default;
        length = default;
        reverseAxial = default;
        if (face.SurfaceLabel is not CylinderFaceLabel label)
            return false;
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var nearTop = surface.Evaluate(domain.U.Min, domain.V.Min);
        var nearBottom = surface.Evaluate(domain.U.Min, domain.V.Max);
        var axis = surface.Evaluate(domain.U.Max, domain.V.Min).OffsetFrom(nearTop);
        var x = nearBottom.OffsetFrom(label.Frame.Origin);
        var y = nearTop.OffsetFrom(label.Frame.Origin);
        length = axis.Length;
        if (Math.Abs(x.Length - label.Radius) > tolerance || Math.Abs(y.Length - label.Radius) > tolerance ||
            Math.Abs(x.Dot(y)) > tolerance * label.Radius || !(length > tolerance) ||
            !Frame3d.TryCreate(label.Frame.Origin, x, y, out frame) || axis.Cross(frame.ZAxis).Length > tolerance)
            return false;
        reverseAxial = axis.Dot(frame.ZAxis) < 0;
        if (reverseAxial)
            frame = frame.Translate(axis);
        return true;
    }

    private PlateRoundBore? ReadPlateRoundBore(BrepFaceId cap, BrepLoopId capLoop, PlateRoundSkin skin, Frame3d axis,
        double height, CancellationToken token)
    {
        if (GetLoop(capLoop).Edges is not [{ Edge: var rim }] || GetEdge(rim) is not { CurveLabel: Circle3d circle, MassAttribute: null } ||
            GetRadialEdgeUses(rim) is not [var first, var last] || first.Face == last.Face)
            return null;
        var wall = first.Face == cap ? last.Face : first.Face;
        var face = GetFace(wall);
        var reach = Math.Min(Tolerance / 16, 1e-8);
        if (first.Face != cap && last.Face != cap || skin.Faces.Contains(wall) ||
            face is not { SurfaceLabel: CylinderFaceLabel label, MassAttribute: null, DraftedSurface: null, ProceduralSweep: null } ||
            Math.Abs(circle.Radius - label.Radius) > reach ||
            ReadPeriodicBand(face, rim) is not { Swapped: false, ContactRow: 1 } band ||
            !band.ContactRim.Increases || !CheckConsumedBoreCylinder(face.Surface, label, face.Surface.ActiveSurfaceBounds, reach) ||
            GetRadialEdgeUses(band.FarRim.Edge) is not [var farA, var farB] || farA.Face == farB.Face ||
            farA.Face != wall && farB.Face != wall)
            return null;

        var farCap = farA.Face == wall ? farB.Face : farA.Face;
        if (farCap == cap || !skin.Faces.Contains(farCap) || GetFace(farCap).Loops.Length != 3 ||
            !TryBoundEdgeTrimGap(rim, reach, out _, token) || !TryBoundEdgeTrimGap(band.FarRim.Edge, reach, out _, token))
            return null;
        var domain = face.Surface.ActiveSurfaceBounds;
        var offset = label.Frame.ZAxis.Scale(domain.V.Min);
        var frame = label.Frame.Translate(offset);
        var center = axis.ToLocal(frame.Origin);
        return Math.Abs(domain.V.Length - height) <= reach && Math.Abs(center.Y) <= reach &&
            label.Frame.ZAxis.Subtract(axis.YAxis).Length * height <= reach
            ? new(wall, capLoop, rim, label, band, frame) : null;
    }

    private PlateRoundSection? GetPlateRoundSection(PlateRoundBore bore, BSplineSurface round, Frame3d axis, double length,
        bool reverseAxial, double radius, double bound, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var fit = bound / 8;
        var authoredBore = GetFace(bore.Face).Surface;
        var sections = SurfaceIntersections.IntersectCylinders(new(bore.Frame, bore.Label.Radius), new(0, 0, Math.Tau, radius),
            new(axis, radius), new(0, 0, Math.PI / 2, length), tolerance: fit);
        if (sections.Curves is not [var branch] || !sections.Points.IsEmpty || !sections.Overlaps.IsEmpty || branch.IsTangent ||
            !(branch.LiftDeviationBound <= fit))
            return null;

        var boreMap = new SurfaceCoverMap(sections.FirstSurface.Spline.ActiveSurfaceBounds, authoredBore.ActiveSurfaceBounds);
        var roundMap = new SurfaceCoverMap(sections.SecondSurface.Spline.ActiveSurfaceBounds, round.ActiveSurfaceBounds,
            SwapAxes: true, ReverseU: reverseAxial, ReverseV: true);
        var boreUv = RechartPlateRoundCurve(branch.FirstParameters, boreMap);
        var roundUv = RechartPlateRoundCurve(branch.SecondParameters, roundMap);
        var spatial = branch.Curve;
        var clock = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
        var center = axis.ToLocal(bore.Frame.Origin);
        var radial = bore.Label.Radius;
        var half = Math.Sqrt((radial - Math.Abs(center.X)) * (radial + Math.Abs(center.X)));
        var a = axis.Origin.Along(axis.YAxis, radius).Along(axis.ZAxis, center.Z - half);
        var b = axis.Origin.Along(axis.YAxis, radius).Along(axis.ZAxis, center.Z + half);
        var start = spatial.Evaluate(clock.Min);
        var end = spatial.Evaluate(clock.Max);
        if (start.OffsetFrom(b).Length < start.OffsetFrom(a).Length)
            (a, b) = (b, a);
        if (start.OffsetFrom(a).Length > fit || end.OffsetFrom(b).Length > fit)
            return null;
        var points = spatial.ControlPoints.ToArray();
        points[0] = a;
        points[^1] = b;
        spatial = BSplineCurve.FromControlNet(spatial.Degree, points, spatial.Knots, spatial.Weights);
        return ProvesLift(boreUv, authoredBore) && ProvesLift(roundUv, round) ? new(spatial, roundUv, boreUv, a, b, bound) : null;

        bool ProvesLift(BSplineCurve uv, BSplineSurface support) => spatial.TryBoundLiftGap(uv, support, out var gap, clock,
            resolution: bound / 32, sufficientBound: bound, cancellationToken: token) && gap <= bound;
    }

    private static BSplineCurve RechartPlateRoundCurve(BSplineCurve uv, SurfaceCoverMap map)
    {
        var points = new Point3d[uv.ControlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var control = uv.ControlPoints[i];
            var mapped = map.Map(new(control.X, control.Y));
            points[i] = new(Snap(mapped.X, map.TargetDomain.U), Snap(mapped.Y, map.TargetDomain.V), 0);
        }
        return BSplineCurve.FromControlNet(uv.Degree, points, uv.Knots, uv.Weights);

        static double Snap(double value, ParameterInterval axis)
        {
            var reach = 32 * (Math.BitIncrement(1d) - 1d) * Math.Max(1, axis.MaximumMagnitude);
            return Math.Abs(value - axis.Min) <= reach ? axis.Min : Math.Abs(value - axis.Max) <= reach ? axis.Max : value;
        }
    }
}
