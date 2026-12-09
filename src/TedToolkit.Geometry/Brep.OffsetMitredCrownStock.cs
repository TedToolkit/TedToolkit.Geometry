// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular movable crown in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record MitredCrownOffsetStock(Frame3d Frame, double Height, double Radius, double WorldScale,
        int[] VertexLayer, BrepFaceId[] Sides, BrepFaceId[] Rounds);

    private MitredCrownOffsetStock? ReadMitredCrownOffsetStock(BrepFaceId crown, double tolerance,
        CancellationToken cancellationToken)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length) != (10, 20, 12) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;
        foreach (var face in _faces)
            if (face.Loops.Length != 1 || GetLoop(face.Loops[0]) is not { TrimCount: 4 } loop ||
                loop.Edges.Length != 4 || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.ScrewSweepDefinition is not null || face.DraftedSurface is not null || face.OffsetDefinition is not null)
                return null;

        var crownRim = GetFaceEdgeIds(crown);
        if (crownRim.Length != 4 || GetEdge(crownRim[0]).StartVertex is not { } origin)
            return null;
        var anchor = GetVertex(origin).Point;
        var scale = Math.Max(1, _vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        var angular = CertifiedGeometry.Gamma(256);
        var resolution = ((RoundedInterval)scale).TightMultiply(angular).High;
        if (!(resolution > 0 && resolution < Math.Min(tolerance, Tolerance) / 64) ||
            Plane(crown) is not { } cap)
            return null;

        var rounds = new BrepFaceId[4];
        var sides = new BrepFaceId[4];
        var supports = new RoundSupport[4];
        var radius = 0d;
        for (var i = 0; i < 4; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (MitredBottomOtherFace(crownRim[i], crown) is not { } round ||
                GetFace(round).SurfaceLabel is not CylinderFaceLabel cylinder ||
                !(cylinder.Radius > 32 * resolution && double.IsFinite(cylinder.Radius)))
                return null;
            if (i == 0)
                radius = cylinder.Radius;
            if (!(Math.Abs(cylinder.Radius - radius) <= resolution))
                return null;
            var flank = GetFaceEdgeIds(round).Select(edge => MitredBottomOtherFace(edge, round))
                .Where(id => id is { } face && face != crown && GetFace(face).Plane is not null).ToArray();
            if (flank is not [BrepFaceId side] || Plane(side) is not { } support)
                return null;
            rounds[i] = round;
            sides[i] = side;
            supports[i] = support;
        }
        var others = rounds.Concat(sides).Append(crown).ToHashSet();
        if (others.Count != 9)
            return null;
        var bottomId = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i)).Single(id => !others.Contains(id));
        var inward = cap.Normal.Scale(-1);
        var localX = supports[0].Normal.Scale(-1);
        if (Plane(bottomId) is not { } bottom || !SameNormal(bottom.Normal, inward) ||
            !Frame3d.TryCreateAxes(localX, inward.Cross(localX), out var x, out var y, out var z) || !SameNormal(z, inward))
            return null;

        Vector3d[] outward = [y.Scale(-1), x, y, x.Scale(-1)];
        var order = Array.ConvertAll(outward, normal => Array.FindIndex(supports, support => SameNormal(normal, support.Normal)));
        if (order.Any(i => i < 0) || order.Distinct().Count() != 4)
            return null;
        var lowX = supports[order[3]].Level;
        var lowY = supports[order[0]].Level;
        var width = supports[order[1]].Level + lowX;
        var depth = supports[order[2]].Level + lowY;
        var height = bottom.Level + cap.Level;
        var frameOrigin = anchor.Along(x, -lowX).Along(y, -lowY).Along(z, -cap.Level);
        if (!(Math.Min(width, depth) - 2 * radius > 32 * resolution && height - radius > 32 * resolution) ||
            !Frame3d.TryReadOrthonormalAxes(frameOrigin, x, y, out var frame))
            return null;

        Point3d[] sites =
        [
            new(radius, radius, 0), new(width - radius, radius, 0), new(width - radius, depth - radius, 0), new(radius, depth - radius, 0),
            new(0, 0, radius), new(width, 0, radius), new(width, depth, radius), new(0, depth, radius),
            new(0, 0, height), new(width, 0, height), new(width, depth, height), new(0, depth, height),
        ];
        var slots = new int[_vertices.Length];
        for (var i = 0; i < slots.Length; i++)
        {
            var actual = ToMitredBottomLocal(frame, _vertices[i].Point);
            slots[i] = Array.FindIndex(sites, site => FitsMitredBottomPoint(actual, site, resolution));
            if (slots[i] < 0)
                return null;
        }
        if (slots.Distinct().Count() != sites.Length)
            return null;

        var edges = new Dictionary<(int, int), BrepEdgeId>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var edge = _edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)))
                return null;
            var first = slots[start.Index];
            var last = slots[end.Index];
            if (!FitsMitredBottomPoint(ToMitredBottomLocal(frame, edge.Curve.Evaluate(edge.Interval.Min)), sites[first], resolution) ||
                !FitsMitredBottomPoint(ToMitredBottomLocal(frame, edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)), sites[last], resolution))
                return null;
            var key = MitredBottomEdgeKey(first, last);
            var mitre = key.Item1 < 4 && key.Item2 == key.Item1 + 4;
            if (!edges.TryAdd(key, id) || (mitre
                    ? !HasBisectorControls(edge, frame, sites[key.Item2], key.Item1, resolution, allowExactRational: true)
                    : !IsCrownAffine(edge)))
                return null;
            var zone = mitre ? Math.Min(edge.Tolerance, 4 * Tolerance) : Math.Min(edge.Tolerance / 2, 8 * resolution);
            if (!(zone > 0) || !TryBoundMitredBottomLift(id, edge, rounds, zone, out _, cancellationToken, allowExactRational: true))
                return null;
        }
        if (!Quad(crown, 0, 1, 2, 3) || !Quad(bottomId, 8, 9, 10, 11) ||
            !PlanarControls(crown, z, 0) || !PlanarControls(bottomId, z, height))
            return null;

        ReadOnlySpan<Vector3d> localOutward = [new(0, -1, 0), new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)];
        for (var i = 0; i < 4; i++)
        {
            var next = (i + 1) % 4;
            var round = rounds[order[i]];
            var side = sides[order[i]];
            var inset = radius / ((i & 1) == 0 ? width : depth);
            if (!Quad(round, i, next, next + 4, i + 4) || !Quad(side, i + 4, next + 4, next + 8, i + 8) ||
                !PlanarControls(side, outward[i], i == 1 ? width : i == 2 ? depth : 0) ||
                !TryReadMitredBottomChart(GetFace(round), frame, sites[i + 4], sites[next + 4], localOutward[i],
                    radius, resolution, angular, out var chart))
                return null;
            var form = GetFace(round).NurbsForm;
            var bounds = form.ActiveSurfaceBounds;
            var (_, du, dv) = form.EvaluateWithDerivatives(bounds.U.Midpoint, bounds.V.Midpoint);
            var useDirection = ReadOutwardFaceUse(round).IsReversed ? -1 : 1;
            if (!(useDirection * du.Cross(dv).Dot(outward[i].Subtract(z)) > 0))
                return null;
            if (!HasQuarterTrim(round, edges[MitredBottomEdgeKey(i + 4, next + 4)], chart, false, 0, 1, false, allowExactRational: true) ||
                !HasQuarterTrim(round, edges[MitredBottomEdgeKey(i, next)], chart, true, inset, 1 - inset, false, allowExactRational: true) ||
                !HasQuarterTrim(round, edges[MitredBottomEdgeKey(i, i + 4)], chart, true, inset, 0, true, allowExactRational: true) ||
                !HasQuarterTrim(round, edges[MitredBottomEdgeKey(next, next + 4)], chart, true, 1 - inset, 1, true, allowExactRational: true))
                return null;
        }

        return CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
            ? new(frame, height, radius, scale, Array.ConvertAll(slots, slot => slot / 4), sides, rounds)
            : null;

        RoundSupport? Plane(BrepFaceId id) => GetFace(id) is { Plane: not null, SurfaceLabel: null }
            ? ReadRoundPlane(id, anchor, resolution)
            : null;

        bool SameNormal(Vector3d a, Vector3d b) =>
            (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High <= angular;

        bool Quad(BrepFaceId id, int a, int b, int c, int d)
        {
            var actual = GetFaceEdgeIds(id);
            return actual.Length == 4 && Contains(a, b) && Contains(b, c) && Contains(c, d) && Contains(d, a);

            bool Contains(int first, int last) => edges.TryGetValue(MitredBottomEdgeKey(first, last), out var edge) && actual.Contains(edge);
        }

        bool PlanarControls(BrepFaceId id, Vector3d normal, double level)
        {
            if (GetFace(id).NurbsForm is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } chart)
                return false;
            foreach (var point in chart.ControlPoints)
                if (!(((new RoundedVector3d(point) - new RoundedVector3d(frame.Origin)).Dot(new(normal)) - level).Magnitude <= resolution))
                    return false;
            return true;
        }
    }

    private static bool IsCrownAffine(BrepEdge edge) => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval)
        is { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true };
}
