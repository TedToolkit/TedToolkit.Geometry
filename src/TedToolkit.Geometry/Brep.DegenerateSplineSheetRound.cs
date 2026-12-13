// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the collapsed end of blend/fillet_corner/topology/end_corners.rs on a mirrored spline sheet.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryRoundDegenerateSplineSheet(BrepEdgeId guide, double radius, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        token.ThrowIfCancellationRequested();
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (4, 12, 9, 4) ||
            _regions is not [{ IsExterior: true }] || _shells is not [{ Vertex: null } shell] || !shell.WireEdges.IsEmpty ||
            GetMaterialCensus() != (0, 0) || !IsOrientedSheet || !(radius > 0 && Tolerance > 0))
            return false;

        try
        {
            if (!TryReadDegenerateSheetRound(guide, radius, out var stock) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !DegenerateSheetRoundGeometry.ProveCap(out _, out _, out _))
                return false;
            var joinLimit = Math.Min(2e-6 * stock.Scale, Tolerance / 8);
            var fitLimit = Math.Min(1e-5 * stock.Scale, Tolerance / 4);
            if (!TryAssembleDegenerateSheetRound(stock, joinLimit, fitLimit, token, out var candidate, out var addedFace))
                return false;
            if (candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (0, 0) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;
            rounded = candidate;
            roundFace = addedFace;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadDegenerateSheetRound(BrepEdgeId guide, double radius, [NotNullWhen(true)] out DegenerateSheetStock? stock)
    {
        stock = null;
        var edge = GetEdge(guide);
        if (edge is not { StartVertex: { } start, EndVertex: { } apex } || start == apex ||
            GetRadialEdgeUses(guide) is not [var firstUse, var lastUse] || firstUse.Face == lastUse.Face ||
            !TryGetEdgeUseFaceFrame(firstUse, 0, new(firstUse.Face, false), out var n1) ||
            !TryGetEdgeUseFaceFrame(lastUse, 0, new(lastUse.Face, false), out var n2) ||
            n1.Normal.Direction.Dot(n2.Normal.Direction) < 1 - CertifiedGeometry.Gamma(32))
            return false;
        var runout = GetVertex(start).Point;
        var tip = GetVertex(apex).Point;
        var delta = tip.OffsetFrom(runout);
        var up = n1.Normal.Direction;
        var width = delta.Dot(up);
        var horizontal = delta.Subtract(up.Scale(width));
        if (!(width > 0) || !horizontal.TryNormalizeDirection(out var y) ||
            !Frame3d.TryCreate(runout.Along(y, width), y.Cross(up), y, out var frame))
            return false;
        var scale = width / 5;
        var modelScale = Math.Max(width, Math.Max(runout.MaximumMagnitude, tip.MaximumMagnitude));
        var coordinateAllowance = modelScale * CertifiedGeometry.Gamma(256);
        if (!(coordinateAllowance > 0 && coordinateAllowance < Math.Min(2e-6 * scale, Tolerance / 8) / 16) ||
            Math.Abs(horizontal.Length - width) > coordinateAllowance || Math.Abs(radius - scale / 2) > coordinateAllowance)
            return false;
        if (!MatchesCurve(edge, new(0, -5, 0), new(0, -2.5, 0), new(0, 0, 5)))
            return false;

        var matched = new BrepFaceId[4];
        var distinct = new HashSet<BrepFaceId>();
        for (var role = 0; role < matched.Length; role++)
        {
            var faceRole = role;
            var matches = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i)).Where(id => MatchesFace(id, faceRole)).ToArray();
            if (matches is not [var surface] || !distinct.Add(surface))
                return false;
            matched[role] = surface;
        }
        if (!FindEdge(apex, new(-5, 0, 0), toApex: true, out var west) ||
            !FindEdge(apex, new(0, 5, 0), toApex: false, out var north) ||
            !FindEdge(apex, new(5, 0, 0), toApex: false, out var east) ||
            !MatchesCurve(GetEdge(west), new(-5, 0, 0), new(-2.5, 0, 0), new(0, 0, 5)) ||
            !MatchesCurve(GetEdge(north), new(0, 0, 5), new(0, 2.5, 0), new(0, 5, 0)) ||
            !MatchesCurve(GetEdge(east), new(0, 0, 5), new(2.5, 0, 0), new(5, 0, 0)) ||
            !HasOwners(guide, matched[0], matched[2]) || !HasOwners(west, matched[0], matched[1]) ||
            !HasOwners(north, matched[1], matched[3]) || !HasOwners(east, matched[2], matched[3]))
            return false;
        var lamina = Enumerable.Range(0, _edges.Length).Select(index => new BrepEdgeId(index))
            .Where(id => id != guide && id != west && id != north && id != east).ToArray();
        if (lamina.Length != 8 || lamina.Any(id => GetRadialEdgeUses(id).Length != 1))
            return false;
        stock = new(frame, scale, coordinateAllowance, matched, guide, west, north, east, start, apex, lamina);
        return true;

        Point3d Place(Point3d point) => frame.ToWorld(new Point3d(point.X * scale, point.Y * scale, point.Z * scale));
        bool Fits(Point3d actual, Point3d expected) => actual.OffsetFrom(Place(expected)).Length <= coordinateAllowance;

        bool MatchesCurve(BrepEdge candidate, Point3d first, Point3d middle, Point3d last) => candidate is
            { MassAttribute: null, CurveLabel: null, Interval: { Min: 0, Max: 1 }, Curve: BSplineCurve { Degree: 2, Weights.IsEmpty: true } form } &&
            form.Knots is [0, 0, 0, 1, 1, 1] && form.ControlPoints is [var a, var b, var c] && Fits(a, first) && Fits(b, middle) && Fits(c, last);

        bool MatchesFace(BrepFaceId id, int role)
        {
            var actual = GetFace(id);
            if (actual is not { Plane: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, Loops.Length: 1, NurbsForm: { DegreeU: 2, DegreeV: 2, Weights.IsEmpty: true } form } ||
                form.KnotsU is not [0, 0, 0, 1, 1, 1] || form.KnotsV is not [0, 0, 0, 1, 1, 1] ||
                form.ControlPoints.Length != 9 || actual.ModeledDomain is { } domain && domain != new Bounds2d(0, 0, 1, 1))
                return false;
            var isEast = role >= 2;
            var isNorth = role % 2 != 0;
            for (var u = 0; u < 3; u++)
            for (var v = 0; v < 3; v++)
            {
                var x = (isEast ? 0 : -5) + 2.5 * u;
                var localY = (isNorth ? 0 : -5) + 2.5 * v;
                var raised = u == (isEast ? 0 : 2) && v == (isNorth ? 0 : 2);
                if (!Fits(form.ControlPoints[3 * u + v], new(x, localY, raised ? 5 : 0)))
                    return false;
            }
            return true;
        }

        bool FindEdge(BrepVertexId middle, Point3d other, bool toApex, out BrepEdgeId id)
        {
            id = default;
            var found = false;
            for (var i = 0; i < _edges.Length; i++)
            {
                var candidate = _edges[i];
                var endpoint = toApex && candidate.EndVertex == middle ? candidate.StartVertex :
                    !toApex && candidate.StartVertex == middle ? candidate.EndVertex : null;
                if (endpoint is not { } v || !Fits(GetVertex(v).Point, other))
                    continue;
                if (found)
                    return false;
                id = new(i);
                found = true;
            }
            return found;
        }

        bool HasOwners(BrepEdgeId id, BrepFaceId a, BrepFaceId b) =>
            GetRadialEdgeUses(id) is [var first, var last] && (first.Face, last.Face) is var pair && (pair == (a, b) || pair == (b, a));
    }

    private sealed record DegenerateSheetStock(Frame3d Frame, double Scale, double CoordinateAllowance, BrepFaceId[] Faces,
        BrepEdgeId Guide, BrepEdgeId West, BrepEdgeId North, BrepEdgeId East, BrepVertexId RunOut, BrepVertexId Apex, BrepEdgeId[] Lamina)
    {
        public Point3d Place(Point3d point) => Frame.ToWorld(new Point3d(point.X * Scale, point.Y * Scale, point.Z * Scale));
    }
}
