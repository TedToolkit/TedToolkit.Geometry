// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Recognizes the stock of SolidCore's #316 shell opened beside a bottom round.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record MitredBottomOpeningStock(Frame3d Frame, double Width, double Depth, double Height,
        double Radius, BrepFaceId Opening, BrepEdgeId[] MouthEdges, double GeometryError,
        BrepFaceId Lid, MitredBottomOpeningSide[] Sides);

    private enum MitredBottomRoundRegime { Retained, Consumed, Coincident }

    private readonly record struct MitredBottomOpeningSide(BrepFaceId Round, BrepFaceId Wall, BrepEdgeId Rim);

    private readonly record struct MitredBottomChart(bool Swap, ParameterInterval Angle, ParameterInterval Along,
        bool ReverseAngle, bool ReverseAlong)
    {
        internal Point2d Read(Point3d uv) => Swap ? new(uv.Y, uv.X) : new(uv.X, uv.Y);
        internal double AngleAt(bool mouth) => mouth != ReverseAngle ? Angle.Max : Angle.Min;
        internal double AlongAt(double fraction) => Along.Evaluate(ReverseAlong ? 1 - fraction : fraction);
    }

    private MitredBottomOpeningStock? TryReadMitredBottomOpeningStock(BrepFaceId opening, double wall,
        CancellationToken cancellationToken, MitredBottomRoundRegime regime = MitredBottomRoundRegime.Retained)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)opening.Index >= (uint)_faces.Length || !(wall > 0 && double.IsFinite(wall)) ||
            (_faces.Length, _edges.Length, _vertices.Length) != (10, 20, 12) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;

        var retained = regime == MitredBottomRoundRegime.Retained;
        var coincident = regime == MitredBottomRoundRegime.Coincident;
        try
        {
            return ReadStock();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        MitredBottomOpeningStock? ReadStock()
        {
            // The exchange record may also list the stock boundary in the exterior region.
            var material = _regions.Single(region => !region.IsVoid);
            if (material.Shells is not [var shellId] || GetShell(shellId) is not { Vertex: null } shell ||
                shell.Faces.Length != _faces.Length || !shell.WireEdges.IsEmpty ||
                shell.Faces.ToArray().Select(use => use.Face).Distinct().Count() != _faces.Length)
                return null;
            foreach (var face in _faces)
                if (face.Loops.Length != 1 || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                    face.DraftedSurface is not null || face.OffsetDefinition is not null ||
                    GetLoop(face.Loops[0]) is not { TrimCount: 4 } loop || loop.Edges.Length != 4)
                    return null;

            var mouthEdges = GetLoop(GetFace(opening).Loops[0]).Edges.ToArray().Select(use => use.Edge).ToArray();
            if (GetEdge(mouthEdges[0]).StartVertex is not { } originVertex)
                return null;
            var anchor = GetVertex(originVertex).Point;
            var scale = 1d;
            foreach (var vertex in _vertices)
                scale = Math.Max(scale, vertex.Point.OffsetFrom(default).MaximumMagnitude);
            var angular = CertifiedGeometry.Gamma(256);
            var resolution = Math.BitIncrement(angular * scale);
            if (!(resolution > 0 && resolution <= Tolerance / 128) ||
                ReadPlane(opening) is not { } mouth)
                return null;

            var rounds = new BrepFaceId[4];
            var walls = new BrepFaceId[4];
            var supports = new RoundSupport[4];
            var labelRadius = 0d;
            for (var i = 0; i < 4; i++)
            {
                if (MitredBottomOtherFace(mouthEdges[i], opening) is not { } round ||
                    GetFace(round).SurfaceLabel is not CylinderFaceLabel cylinder ||
                    !(cylinder.Radius > 0 && double.IsFinite(cylinder.Radius)) || coincident && cylinder.Radius != wall)
                    return null;
                if (i == 0)
                    labelRadius = cylinder.Radius;
                if (Math.Abs(cylinder.Radius - labelRadius) > resolution)
                    return null;

                var sideFaces = GetFaceEdgeIds(round).Select(edge => MitredBottomOtherFace(edge, round))
                    .Where(face => face is { } id && id != opening && GetFace(id).Plane is not null).ToArray();
                if (sideFaces is not [BrepFaceId side] || ReadPlane(side) is not { } support)
                    return null;
                rounds[i] = round;
                walls[i] = side;
                supports[i] = support;
            }

            var known = new HashSet<BrepFaceId>(rounds);
            known.UnionWith(walls);
            if (!known.Add(opening) || known.Count != 9)
                return null;
            var lidId = Enumerable.Range(0, _faces.Length).Select(index => new BrepFaceId(index)).Single(id => !known.Contains(id));
            var up = mouth.Normal.Scale(-1);
            var inward = supports[0].Normal.Scale(-1);
            if (ReadPlane(lidId) is not { } lid || !MatchesNormal(lid.Normal, up) ||
                !Frame3d.TryCreateAxes(inward, up.Cross(inward), out var x, out var y, out var z) ||
                !MatchesNormal(z, up))
                return null;

            // The sides are ordered by the successive sides of the lower XY rectangle.
            ReadOnlySpan<Vector3d> outward = [y.Scale(-1), x, y, x.Scale(-1)];
            var sideOrder = new int[4];
            for (var i = 0; i < sideOrder.Length; i++)
            {
                var wanted = outward[i];
                sideOrder[i] = Array.FindIndex(supports, support => MatchesNormal(support.Normal, wanted));
                if (sideOrder[i] < 0)
                    return null;
            }
            if (sideOrder.Distinct().Count() != 4)
                return null;
            var lowX = supports[sideOrder[3]].Level;
            var lowY = supports[sideOrder[0]].Level;
            var width = supports[sideOrder[1]].Level + lowX;
            var depth = supports[sideOrder[2]].Level + lowY;
            var height = lid.Level + mouth.Level;
            var radius = labelRadius;
            var origin = anchor.Along(x, -lowX).Along(y, -lowY).Along(z, -mouth.Level);
            if (!Frame3d.TryReadOrthonormalAxes(origin, x, y, out var frame) || !HasRoom(32 * resolution))
                return null;

            Point3d[] sites =
            [
                new(radius, radius, 0), new(width - radius, radius, 0),
                new(width - radius, depth - radius, 0), new(radius, depth - radius, 0),
                new(0, 0, radius), new(width, 0, radius), new(width, depth, radius), new(0, depth, radius),
                new(0, 0, height), new(width, 0, height), new(width, depth, height), new(0, depth, height),
            ];
            var vertexSlots = new int[sites.Length];
            for (var i = 0; i < vertexSlots.Length; i++)
            {
                var local = ToMitredBottomLocal(frame, _vertices[i].Point);
                vertexSlots[i] = Array.FindIndex(sites, site => FitsMitredBottomPoint(local, site, resolution));
                if (vertexSlots[i] < 0)
                    return null;
            }
            if (vertexSlots.Distinct().Count() != sites.Length)
                return null;

            var edges = new Dictionary<(int, int), BrepEdgeId>(_edges.Length);
            var greatestLift = 0d;
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                var edge = GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                    !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)) ||
                    !FitsMitredBottomPoint(ToMitredBottomLocal(frame, edge.Curve.Evaluate(edge.Interval.Min)), sites[vertexSlots[start.Index]], resolution) ||
                    !FitsMitredBottomPoint(ToMitredBottomLocal(frame, edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)),
                        sites[vertexSlots[end.Index]], resolution) ||
                    !edges.TryAdd(MitredBottomEdgeKey(vertexSlots[start.Index], vertexSlots[end.Index]), id))
                    return null;

                var key = MitredBottomEdgeKey(vertexSlots[start.Index], vertexSlots[end.Index]);
                var mitre = key.Item1 < 4 && key.Item2 == key.Item1 + 4;
                if (mitre ? !HasBisectorControls(edge, frame, sites[key.Item2], key.Item1, resolution, allowExactRational: !retained) : !IsAffineBooleanEdge(edge.Curve))
                    return null;
                foreach (var use in GetRadialEdgeUses(id))
                {
                    var trim = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                    if (trim is null || trim.DomainStart > edge.Interval.Min || trim.DomainEnd < edge.Interval.Max ||
                        !mitre && (BrepCurveGeometry.ReadExactAffineSpline(trim, edge.Interval) is not { } affine ||
                            !IsAffineBooleanEdge(affine)))
                        return null;
                }
                // The fitted native mitres use the held edge zone for this recognition debit.
                // Full validation still checks the original modeled stock and its own tolerances.
                var liftRoom = mitre ? Math.Min(edge.Tolerance, 4 * Tolerance) : Math.Min(edge.Tolerance / 2, 8 * resolution);
                if (!(liftRoom > 0) ||
                    !TryBoundMitredBottomLift(id, edge, rounds, liftRoom, out var lift, cancellationToken, allowExactRational: !retained))
                    return null;
                greatestLift = Math.Max(greatestLift, lift);
            }

            if (!HasQuad(opening, [0, 1, 2, 3]) || !HasQuad(lidId, [8, 9, 10, 11]) ||
                !HasPlaneControls(opening, z, 0) || !HasPlaneControls(lidId, z, height))
                return null;
            var mappedSides = new MitredBottomOpeningSide[4];
            ReadOnlySpan<Vector3d> localOutward = [new(0, -1, 0), new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)];
            for (var i = 0; i < 4; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var next = (i + 1) % 4;
                var round = rounds[sideOrder[i]];
                var side = walls[sideOrder[i]];
                if (!HasQuad(round, [i, next, next + 4, i + 4]) ||
                    !HasQuad(side, [i + 4, next + 4, next + 8, i + 8]) ||
                    !HasPlaneControls(side, outward[i], i == 1 ? width : i == 2 ? depth : 0) ||
                    !TryReadMitredBottomChart(GetFace(round), frame, sites[i + 4], sites[next + 4], localOutward[i],
                        radius, resolution, angular, out var chart))
                    return null;
                var form = GetFace(round).NurbsForm;
                var bounds = form.ActiveSurfaceBounds;
                var (_, du, dv) = form.EvaluateWithDerivatives(bounds.U.Midpoint, bounds.V.Midpoint);
                var normal = du.Cross(dv);
                var direction = ReadOutwardFaceUse(round).IsReversed ? -1 : 1;
                if (!(direction * normal.Dot(outward[i].Subtract(z)) > 0))
                    return null;

                var rim = edges[MitredBottomEdgeKey(i, next)];
                mappedSides[i] = new(round, side, rim);
                var inset = radius / ((i & 1) == 0 ? width : depth);
                if (!HasQuarterTrim(round, edges[MitredBottomEdgeKey(i + 4, next + 4)], chart, false, 0, 1, false, allowExactRational: !retained) ||
                    !HasQuarterTrim(round, edges[MitredBottomEdgeKey(i, next)], chart, true, inset, 1 - inset, false, allowExactRational: !retained) ||
                    !HasQuarterTrim(round, edges[MitredBottomEdgeKey(i, i + 4)], chart, true, inset, 0, true, allowExactRational: !retained) ||
                    !HasQuarterTrim(round, edges[MitredBottomEdgeKey(next, next + 4)], chart, true, 1 - inset, 1, true, allowExactRational: !retained))
                    return null;
            }

            var error = ((RoundedInterval)greatestLift).TightAdd(16 * resolution).High;
            return HasRoom(error) && CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
                ? new(frame, width, depth, height, radius, opening, mouthEdges, error, lidId, mappedSides)
                : null;

            RoundSupport? ReadPlane(BrepFaceId id) => GetFace(id) is { Plane: not null, SurfaceLabel: null }
                ? ReadRoundPlane(id, anchor, resolution)
                : null;

            bool MatchesNormal(Vector3d a, Vector3d b) =>
                (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High <= angular;

            bool HasRoom(double room)
            {
                var envelope = (RoundedInterval)(retained ? radius : wall);
                var separate = regime switch
                {
                    MitredBottomRoundRegime.Retained => ((RoundedInterval)radius).TightSubtract(wall).Low > room &&
                        ((RoundedInterval)wall).TightMultiply(2).TightSubtract(radius).Low > room,
                    MitredBottomRoundRegime.Consumed => ((RoundedInterval)wall).TightSubtract(radius).Low > room,
                    MitredBottomRoundRegime.Coincident => radius == wall,
                    _ => false,
                };
                return wall > room && separate &&
                    ((RoundedInterval)width).TightSubtract(envelope.TightMultiply(2)).Low > room &&
                    ((RoundedInterval)depth).TightSubtract(envelope.TightMultiply(2)).Low > room &&
                    ((RoundedInterval)height).TightSubtract(wall).TightSubtract(radius).Low > room;
            }

            bool HasPlaneControls(BrepFaceId id, Vector3d normal, double level)
            {
                var face = GetFace(id);
                if (face.Plane is null || face.NurbsForm is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } chart ||
                    !chart.Weights.IsEmpty)
                    return false;
                foreach (var point in chart.ControlPoints)
                    if (!(((new RoundedVector3d(point) - new RoundedVector3d(origin)).Dot(new(normal)) - level).Magnitude <= resolution))
                        return false;
                return true;
            }

            bool HasQuad(BrepFaceId id, ReadOnlySpan<int> corners)
            {
                var actual = GetFaceEdgeIds(id);
                return actual.Length == 4 && Contains(corners[0], corners[1]) && Contains(corners[1], corners[2]) &&
                    Contains(corners[2], corners[3]) && Contains(corners[3], corners[0]);

                bool Contains(int a, int b) => edges.TryGetValue(MitredBottomEdgeKey(a, b), out var edge) && Array.IndexOf(actual, edge) >= 0;
            }
        }
    }

    private bool TryBoundMitredBottomLift(BrepEdgeId id, BrepEdge edge, ReadOnlySpan<BrepFaceId> rounds,
        double within, out double upperBound, CancellationToken cancellationToken, bool allowExactRational = false)
    {
        if (TryBoundEdgeTrimGap(id, within, out upperBound, cancellationToken))
            return true;

        var spatial = edge.Curve is LineSegment3d line ? line.ToBSplineCurve() : edge.Curve;
        var largest = 0d;
        var usedLocalProof = false;
        foreach (var use in GetRadialEdgeUses(id))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(use.Face);
            var form = face.NurbsForm;
            var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            ICurve3d parameters = trim is BoundedUvCurve bounded ? bounded.Source : trim;
            if (parameters is LineSegment3d segment)
                parameters = segment.ToBSplineCurve();
            if (face.Plane is { } affinePlane && spatial is BSplineCurve lineCurve &&
                parameters is BSplineCurve2d planeGuide &&
                TryBoundMitredBottomPlanarRail(lineCurve, planeGuide, affinePlane, domain, edge.Interval, out var planeLift) &&
                planeLift <= within)
            {
                usedLocalProof = true;
                largest = Math.Max(largest, planeLift);
                continue;
            }
            var debit = face.Plane is { } plane ? BoundEdgeTrimPlaneForm(plane, form) : 0;
            if (rounds.Contains(use.Face) && parameters is BSplineCurve2d polynomial && domain == form.ActiveSurfaceBounds)
            {
                if (!TryReadMitredBottomLiftGuide(polynomial, form, domain, cancellationToken, out var guide, out debit))
                    return false;
                usedLocalProof |= !ReferenceEquals(guide, parameters);
                parameters = guide;
            }

            if (allowExactRational && rounds.Contains(use.Face) && parameters is HomogeneousBSplineCurve2d rational &&
                domain == form.ActiveSurfaceBounds)
            {
                if (!TryClampConsumedMitredBottomGuide(rational, form, domain, cancellationToken, out var guide, out debit))
                    return false;
                usedLocalProof = true;
                parameters = guide;
            }

            var room = ((RoundedInterval)within).TightSubtract(debit).Low;
            if (!(room > 0 && double.IsFinite(room)) ||
                !CurveGapQueries.TryBoundLiftGapInDomain(spatial, parameters, form, domain, edge.Interval, room,
                    cancellationToken, out var lift))
                return false;
            var measured = ((RoundedInterval)lift).TightAdd(debit).High;
            if (!(measured <= within))
                return false;
            largest = Math.Max(largest, measured);
        }

        if (!usedLocalProof)
            return false;
        upperBound = largest;
        return true;
    }

    private static bool TryBoundMitredBottomPlanarRail(BSplineCurve spatial, BSplineCurve2d guide, PlanarSurface3d plane,
        Bounds2d domain, ParameterInterval range, out double upperBound)
    {
        upperBound = 0;
        if (!spatial.IsClamped || !IsAffineBooleanEdge(spatial) ||
            guide is not { Degree: 1, ControlPoints.Length: 2 } ||
            guide.Knots is not [var a, var b, var c, var d] || a != b || c != d ||
            range.Min < spatial.DomainStart || spatial.DomainEnd < range.Max || range.Min < a || d < range.Max)
            return false;
        foreach (var control in guide.ControlPoints)
            if (!domain.Contains(new(ResolveTrimCoordinate(control.X, domain.U, closed: false),
                    ResolveTrimCoordinate(control.Y, domain.V, closed: false))))
                return false;
        if (!TryReadGap(range.Min, SplineKnotSide.Right, out var start) ||
            !TryReadGap(range.Max, SplineKnotSide.Left, out var end))
            return false;

        // The spatial rail and the original affine plane lift have the same intrinsic clock.
        // Their difference is affine, so its norm on the entire interval is bounded by the ends.
        upperBound = Math.Max(start, end);
        return true;

        bool TryReadGap(double parameter, SplineKnotSide side, out double gap)
        {
            gap = 0;
            if (!SurfaceCertification.TryReadGapCurveJet(spatial, parameter, 0, side, out var point) ||
                !SurfaceCertification.TryReadGapCurveJet(guide.EmbeddedCurve, parameter, 0, side, out var uv))
                return false;
            var lift = new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * uv.Position.X +
                new RoundedVector3d(plane.AxisV) * uv.Position.Y;
            gap = (point.Position - lift).ScaledLength().High;
            return double.IsFinite(gap);
        }
    }

    private static bool TryReadMitredBottomLiftGuide(BSplineCurve2d source, BSplineSurface form, Bounds2d domain,
        CancellationToken cancellationToken, out ICurve3d guide, out double debit)
    {
        guide = source;
        debit = 0;
        var controls = source.ControlPoints;
        var moved = new Point3d[controls.Length];
        var hull = Bounds2d.Empty;
        var du = 0d;
        var dv = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            var u = ResolveTrimCoordinate(control.X, domain.U, closed: false);
            var v = ResolveTrimCoordinate(control.Y, domain.V, closed: false);
            var candidate = new Point2d(u, v);
            if (!domain.Contains(candidate))
                return false;
            du = Math.Max(du, ((RoundedInterval)u).TightSubtract(control.X).Magnitude);
            dv = Math.Max(dv, ((RoundedInterval)v).TightSubtract(control.Y).Magnitude);
            moved[i] = new(u, v, 0);
            hull = hull.Include(candidate);
        }

        if (du == 0 && dv == 0)
            return true;
        var proof = new SurfaceDropBoundaryRepair(form, domain, cancellationToken);
        if (!proof.TryBoundPartials(new(hull.Min.X, hull.Max.X), new(hull.Min.Y, hull.Max.Y), out var slope))
            return false;

        // The original modeled lift clamps only UV roundoff. The clamp is nonexpansive, and the
        // polynomial basis bounds the difference by the largest coordinate change of a control.
        // Both UV paths lie in the clamped control hull, where these partial bounds apply.
        debit = ((RoundedInterval)du * slope.X + (RoundedInterval)dv * slope.Y).High;
        guide = BSplineCurve.FromControlNet(source.Degree, moved, source.Knots);
        return double.IsFinite(debit);
    }

    private BrepFaceId? MitredBottomOtherFace(BrepEdgeId id, BrepFaceId face) => GetRadialEdgeUses(id) switch
    {
        [var a, var b] when a.Face == face && b.Face != face => b.Face,
        [var a, var b] when b.Face == face && a.Face != face => a.Face,
        _ => null,
    };

    private static (int, int) MitredBottomEdgeKey(int a, int b) => a < b ? (a, b) : (b, a);

    private static RoundedVector3d ToMitredBottomLocal(Frame3d frame, Point3d point)
    {
        var delta = new RoundedVector3d(point) - new RoundedVector3d(frame.Origin);
        return new(delta.Dot(new(frame.XAxis)), delta.Dot(new(frame.YAxis)), delta.Dot(new(frame.ZAxis)));
    }

    private static bool FitsMitredBottomPoint(RoundedVector3d actual, Point3d expected, double within) =>
        (actual - new RoundedVector3d(expected)).ScaledLength().High <= within;

    private static bool HasBisectorControls(BrepEdge edge, Frame3d frame, Point3d corner, int quadrant, double within, bool allowExactRational)
    {
        var spline = edge.Curve as BSplineCurve ?? (allowExactRational ? BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) : null);
        if (spline is null || !(IsMitredBottomPolynomial(spline) || allowExactRational && IsConsumedMitredBottomRational(spline, 2)) ||
            edge.Interval.Min != spline.DomainStart || edge.Interval.Max != spline.DomainEnd)
            return false;
        var xSign = quadrant is 0 or 3 ? 1 : -1;
        var ySign = quadrant is 0 or 1 ? 1 : -1;
        foreach (var point in spline.ControlPoints)
        {
            var local = ToMitredBottomLocal(frame, point);
            var imbalance = (local.X - corner.X) * xSign - (local.Y - corner.Y) * ySign;
            if (!(imbalance.Magnitude <= within))
                return false;
        }
        return true;
    }

    private static bool IsMitredBottomPolynomial(BSplineCurve spline)
    {
        if (spline.Degree != 3 || !spline.IsClamped)
            return false;
        var weights = spline.Weights;
        foreach (var weight in weights)
            if (weight != weights[0])
                return false;
        var knots = spline.Knots;
        for (var i = 4; i + 3 < spline.ControlPoints.Length; i++)
            if (knots[i] == knots[i + 3])
                return false;
        return true;
    }

    private static bool IsConsumedMitredBottomRational(BSplineCurve curve, int degree)
    {
        if (curve.Degree != degree || !curve.IsClamped || curve.DomainStart != 0 || curve.DomainEnd != 1 ||
            curve.Weights.Length != degree + 1 || curve.ControlPoints.Length != degree + 1)
            return false;
        var w = degree == 2 ? Math.Sqrt(.5) : (1 + 2 * Math.Sqrt(.5)) / 3;
        for (var i = 0; i < curve.Weights.Length; i++)
        {
            var expected = i == 0 || i == degree ? 1 : w;
            if (!(curve.Weights[i] > 0 &&
                Math.Abs(curve.Weights[i] / curve.Weights[0] - expected) <= CertifiedGeometry.Gamma(256)))
                return false;
        }
        return true;
    }

    private static bool TryClampConsumedMitredBottomGuide(HomogeneousBSplineCurve2d source, BSplineSurface form,
        Bounds2d domain, CancellationToken cancellationToken, out ICurve3d guide, out double debit)
    {
        guide = source;
        debit = 0;
        if (!source.EmbeddedCurve.TryToBSplineCurve(out var cartesian) || !IsConsumedMitredBottomRational(cartesian, 3))
            return false;
        var count = source.ControlPoints.Length;
        var moved = new Point3d[count];
        var weights = new double[count];
        var hull = Bounds2d.Empty;
        var du = 0d;
        var dv = 0d;
        for (var i = 0; i < count; i++)
        {
            var raw = source.ControlPoints[i];
            var uActual = ((RoundedInterval)raw.Numerator.X).TightDivide(raw.Weight);
            var vActual = ((RoundedInterval)raw.Numerator.Y).TightDivide(raw.Weight);
            var projected = cartesian.ControlPoints[i];
            var u = ResolveTrimCoordinate(projected.X, domain.U, closed: false);
            var v = ResolveTrimCoordinate(projected.Y, domain.V, closed: false);
            var candidate = new Point2d(u, v);
            if (!uActual.IsFinite || !vActual.IsFinite || !domain.Contains(candidate))
                return false;
            du = Math.Max(du, uActual.TightSubtract(u).Magnitude);
            dv = Math.Max(dv, vActual.TightSubtract(v).Magnitude);
            moved[i] = new(u, v, 0);
            weights[i] = raw.Weight;
            hull = hull.Include(candidate).Include(new(Math.Clamp(uActual.Low, domain.Min.X, domain.Max.X),
                Math.Clamp(vActual.Low, domain.Min.Y, domain.Max.Y))).Include(new(Math.Clamp(uActual.High, domain.Min.X, domain.Max.X),
                Math.Clamp(vActual.High, domain.Min.Y, domain.Max.Y)));
        }
        var proof = new SurfaceDropBoundaryRepair(form, domain, cancellationToken);
        if (!proof.TryBoundPartials(new(hull.Min.X, hull.Max.X), new(hull.Min.Y, hull.Max.Y), out var slope))
            return false;

        // The held and clamped guides share the original positive rational basis.
        // Their whole UV difference is bounded by the greatest control displacement.
        // Clamping is nonexpansive, and both clamped paths stay in the derivative hull.
        debit = ((RoundedInterval)du * slope.X + (RoundedInterval)dv * slope.Y).High;
        guide = BSplineCurve.FromControlNet(source.Degree, moved, source.Knots, weights);
        return double.IsFinite(debit);
    }

    private static bool TryReadMitredBottomChart(BrepFace face, Frame3d frame, Point3d first, Point3d last, Vector3d outward,
        double radius, double resolution, double angular, out MitredBottomChart result)
    {
        result = default;
        var chart = face.NurbsForm;
        if (face.SurfaceLabel is not CylinderFaceLabel label || face.ModeledDomain is { } domain && domain != chart.ActiveSurfaceBounds ||
            face.Plane is not null || chart.Weights.Length != 6)
            return false;
        var swap = chart.DegreeU == 1;
        var angularKnots = swap ? chart.KnotsV : chart.KnotsU;
        var axialKnots = swap ? chart.KnotsU : chart.KnotsV;
        if ((swap ? chart.DegreeV : chart.DegreeU) != 2 || (swap ? chart.DegreeU : chart.DegreeV) != 1 ||
            angularKnots is not [var a0, var a1, var a2, var a3, var a4, var a5] ||
            axialKnots is not [var s0, var s1, var s2, var s3] ||
            !(a0 == a1 && a1 == a2 && a2 < a3 && a3 == a4 && a4 == a5 && s0 == s1 && s1 < s2 && s2 == s3))
            return false;

        var center = ToMitredBottomLocal(frame, label.Frame.Origin) - new RoundedVector3d(first.Along(outward, -radius));
        var axis = outward.X == 0 ? frame.XAxis : frame.YAxis;
        if (!(center.Dot(new RoundedVector3d(outward)).Magnitude <= resolution && center.Z.Magnitude <= resolution &&
                label.Frame.ZAxis.Cross(axis).Length <= angular &&
                chart.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius))))
            return false;

        for (var reversed = 0; reversed < 4; reversed++)
        {
            var around = (reversed & 1) != 0;
            var across = (reversed & 2) != 0;
            if (FitsControls(around, across))
            {
                result = new(swap, new(a0, a5), new(s0, s3), around, across);
                return true;
            }
        }
        return false;

        bool FitsControls(bool reverseAngle, bool reverseAlong)
        {
            var baseWeight = chart.Weights[0];
            for (var a = 0; a < 3; a++)
                for (var s = 0; s < 2; s++)
                {
                    var index = swap ? s * 3 + a : a * 2 + s;
                    var row = reverseAngle ? 2 - a : a;
                    var point = (s == 0) != reverseAlong ? first : last;
                    if (row > 0)
                        point = new(point.X, point.Y, 0);
                    if (row == 2)
                        point = point.Along(outward, -radius);
                    var expectedWeight = a == 1 ? Math.Sqrt(.5) : 1;
                    if (!(baseWeight > 0 && Math.Abs(chart.Weights[index] / baseWeight - expectedWeight) <= angular) ||
                        chart.Weights[index] != chart.Weights[swap ? a : a * 2] ||
                        !FitsMitredBottomPoint(ToMitredBottomLocal(frame, chart.ControlPoints[index]), point, resolution))
                        return false;
                }
            return true;
        }
    }

    private bool HasQuarterTrim(BrepFaceId face, BrepEdgeId edge, MitredBottomChart chart,
        bool mouth, double startAlong, double endAlong, bool mitre, bool allowExactRational)
    {
        var entity = GetEdge(edge);
        var loop = GetLoop(GetFace(face).Loops[0]);
        foreach (var use in loop.Edges)
        {
            if (use.Edge != edge)
                continue;
            var guide = BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, entity.Interval);
            if (guide is null || (mitre ? !(IsMitredBottomPolynomial(guide) || allowExactRational && IsConsumedMitredBottomRational(guide, 3)) :
                    !IsAffineBooleanEdge(guide)))
                return false;
            var angleStart = chart.AngleAt(mouth);
            var angleEnd = chart.AngleAt(mouth && !mitre);
            var alongStart = chart.AlongAt(startAlong);
            var alongEnd = chart.AlongAt(endAlong);
            var slack = CertifiedGeometry.Gamma(256) * Math.Max(1, Math.Max(
                Math.Max(Math.Abs(chart.Angle.Min), Math.Abs(chart.Angle.Max)),
                Math.Max(Math.Abs(chart.Along.Min), Math.Abs(chart.Along.Max))));
            var first = chart.Read(guide.ControlPoints[0]);
            var last = chart.Read(guide.ControlPoints[^1]);
            var forward = Near(first, angleStart, alongStart) && Near(last, angleEnd, alongEnd);
            if (!forward && !(Near(first, angleEnd, alongEnd) && Near(last, angleStart, alongStart)))
                return false;
            if (!mitre)
                return true;

            // The positive-weight guides are monotone across the quarter and remain in separate end stripes.
            // The lift enclosure accounts for any roundoff outside the modeled rectangle.
            var sign = Math.Sign(last.X - first.X);
            var previous = first.X - sign * (2 * slack);
            foreach (var control in guide.ControlPoints)
            {
                var uv = chart.Read(control);
                if (!(sign * (uv.X - previous) > slack && uv.Y >= Math.Min(alongStart, alongEnd) - slack &&
                        uv.Y <= Math.Max(alongStart, alongEnd) + slack))
                    return false;
                previous = uv.X;
            }
            return true;

            bool Near(Point2d uv, double a, double s) => Math.Abs(uv.X - a) <= slack && Math.Abs(uv.Y - s) <= slack;
        }
        return false;
    }
}
