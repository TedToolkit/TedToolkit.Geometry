// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continued-wall positive round in SolidCore WR-696.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct BridgeRoundStock(Bounds3d Outer, Bounds3d Slot, Bounds3d Cutter, Point3d[] Vertices)
    {
        internal Bounds3d BottomLeft => new(Outer.Min, new Point3d(Slot.Min.X, Outer.Max.Y, Outer.Min.Z));
        internal Bounds3d BottomRight => new(new Point3d(Slot.Max.X, Outer.Min.Y, Outer.Min.Z),
            new Point3d(Outer.Max.X, Outer.Max.Y, Outer.Min.Z));
    }

    internal bool TryRoundBridgeOverOpening(BrepEdgeRound round, double proof, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId roundFace, out double? fitRadius)
    {
        result = null;
        roundFace = default;
        fitRadius = null;
        try
        {
            if (ReadBridgeRoundStock(round.Edge, proof, token) is not { } stock)
                return false;

            var outer = stock.Outer;
            var guideZone = GetEdge(round.Edge).Tolerance;
            var clearance = ((RoundedInterval)Math.Max(proof, Math.Max(Tolerance, guideZone))).TightMultiply(2);
            if (!TryReadBridgeBackExit(stock, round.Radius, clearance, out var exit))
                return false;

            if (exit.TightAdd(clearance).High < stock.Slot.Max.Z)
            {
                fitRadius = TryReadBridgeCutFit(stock, round.Radius, clearance, guideZone > 0 ? guideZone : Tolerance);
                return false;
            }
            if (!(exit.TightSubtract(clearance).Low > stock.Slot.Max.Z))
                return false;

            if (!Frame3d.TryCreateOrthonormal(new(outer.Min.X, outer.Min.Y + round.Radius, outer.Max.Z - round.Radius),
                    new(0, -1, 0), new(0, 0, 1), out var circle))
                return false;
            var width = outer.Max.Y - outer.Min.Y;
            var arc = new CircularArc3d(new(circle, round.Radius), 0, Math.Acos((round.Radius - width) / round.Radius))
                .ToBSplineCurve();
            var near = arc.ControlPoints[0];
            var evaluatedFar = arc.ControlPoints[^1];
            var far = new Point3d(evaluatedFar.X, outer.Max.Y, evaluatedFar.Z);
            if (near.Y != outer.Min.Y || !IsBridgeRoundoff(evaluatedFar, far) ||
                !(far.Z > stock.Slot.Max.Z) || far.X != outer.Min.X)
                return false;
            if (evaluatedFar != far)
            {
                // The circular endpoint is on the back plane analytically. Preserve that
                // coordinate through control-net rounding and certify the entire adjusted arc.
                var controls = arc.ControlPoints.ToArray();
                controls[^1] = far;
                arc = new(arc.Degree, controls, arc.Knots, arc.Weights);
                var extrusion = BSplineSurface.CreateExtrusion(arc, new(1, 0, 0), SurfaceParameterAxis.U);
                if (!extrusion.LiesOnAnalyticSupport(new CylinderSurface3d(circle, round.Radius)))
                    return false;
            }

            var back = new Point3d(outer.Min.X, outer.Max.Y, outer.Min.Z);
            var rolled = BrepPrimitives.CreateLinearSweep([Line(outer.Min, near), arc, Line(far, back), Line(back, outer.Min)],
                new(1, 0, 0), outer.Max.X - outer.Min.X);
            var toolSize = stock.Cutter.Max.OffsetFrom(stock.Cutter.Min);
            var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(stock.Cutter.Min.OffsetFrom(default)),
                toolSize.X, toolSize.Y, toolSize.Z);
            var cut = Boolean(rolled, tool, BrepBooleanOperation.Difference, Tolerance, token);
            if (KeepBridgeRoundCarriers(cut, stock, proof, token) is not { } held ||
                !held.HasRetainedBridgeRoundBase(stock, out var planes) || held.RestoreThinWallPlanes(planes) is not { } rebuilt ||
                !rebuilt.TryLabelBridgeRound(circle, round.Radius, out var labeled, out var made) ||
                !labeled.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !labeled.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;

            result = labeled;
            roundFace = made;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }

        static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }

    private static bool TryReadBridgeBackExit(BridgeRoundStock stock, double radius, RoundedInterval clearance,
        out RoundedInterval exit)
    {
        exit = default;
        var outer = stock.Outer;
        var r = (RoundedInterval)radius;
        var depth = ((RoundedInterval)outer.Max.Y).TightSubtract(outer.Min.Y);
        var front = ((RoundedInterval)outer.Max.Z).TightSubtract(r);
        if (!(r.TightSubtract(clearance).Low > depth.High) ||
            !(front.TightSubtract(clearance).Low > outer.Min.Z && front.TightAdd(clearance).High < stock.Slot.Max.Z))
            return false;

        // Radius r reaches the back support before the top contact. The opening
        // remains bridged only if that exit lies strictly above the slot roof.
        var square = depth.TightMultiply(r.TightMultiply(2).TightSubtract(depth));
        if (!(square.IsFinite && square.Low > 0))
            return false;
        var rise = RoundedInterval.Outward(Math.Sqrt(square.Low), Math.Sqrt(square.High));
        exit = front.TightAdd(rise);
        return exit.IsFinite;
    }

    private static double? TryReadBridgeCutFit(BridgeRoundStock stock, double requested, RoundedInterval clearance,
        double zone)
    {
        return FindBridgeCutFit(stock, requested, clearance, zone, KeepsBackRoofCorner) is { } retry &&
            TryReadBridgeBackExit(stock, retry, clearance, out var exit) &&
            exit.TightSubtract(clearance).Low > stock.Slot.Max.Z ? retry : null;

        static bool KeepsBackRoofCorner(double radius, double depth, double roof)
        {
            // SolidCore admits the back roof corner in the round sector with a 1e-9 radius pad.
            var across = radius - depth;
            var down = radius - roof;
            return Math.Sqrt(across * across + down * down) <= radius + 1e-9 * radius;
        }
    }

    private static double? FindBridgeCutFit(BridgeRoundStock stock, double requested, RoundedInterval clearance,
        double zone, Func<double, double, double, bool> keepsBackRoofCorner)
    {
        var outer = stock.Outer;
        var length = ((RoundedInterval)outer.Max.X).TightSubtract(outer.Min.X);
        var first = (RoundedInterval)stock.Slot.Min.X;
        var last = (RoundedInterval)stock.Slot.Max.X;
        var leftBoundary = first.TightSubtract(clearance).Low;
        var openingStart = first.TightAdd(clearance).High;
        var openingEnd = last.TightSubtract(clearance).Low;
        var rightBoundary = last.TightAdd(clearance).High;
        var left = false;
        var opening = false;
        var right = false;
        // The source's constant-band solver checks the middle of each of 32 spans.
        // The two pillars must keep material on both sides of a witnessed cut.
        for (var i = 0; i < 32; i++)
        {
            var x = ((RoundedInterval)outer.Min.X).TightAdd(length.TightMultiply((i + .5) / 32));
            left |= x.High < leftBoundary;
            opening |= x.Low > openingStart && x.High < openingEnd;
            right |= x.Low > rightBoundary;
        }
        if (!(left && opening && right))
            return null;

        var depth = outer.Max.Y - outer.Min.Y;
        var roof = outer.Max.Z - stock.Slot.Max.Z;
        if (KeepsMaterial(requested))
            return null;
        var hi = requested;
        var lo = 0d;
        var trial = .5 * requested;
        while (trial > 1e-6 * requested)
        {
            if (KeepsMaterial(trial))
            {
                lo = trial;
                break;
            }
            hi = trial;
            trial *= .5;
        }
        if (lo == 0)
            return null;
        for (var i = 0; i < 40; i++)
        {
            var middle = .5 * (lo + hi);
            if (KeepsMaterial(middle))
                lo = middle;
            else
                hi = middle;
        }

        var retry = lo - 1000 * zone;
        return retry > 0 ? retry : null;

        // The back roof corner is the last material in this rectangular section.
        bool KeepsMaterial(double size) => size <= depth || size <= roof || keepsBackRoofCorner(size, depth, roof);
    }

    private BridgeRoundStock? ReadBridgeRoundStock(BrepEdgeId guide, double proof, CancellationToken token)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (10, 24, 16, 10) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || !(Tolerance > 0 && double.IsFinite(Tolerance)) ||
            _vertices.Any(vertex => !vertex.Point.IsFinite || vertex.MassAttribute is not null))
            return null;

        var supports = new (int Axis, double Level, bool Positive)[_faces.Length];
        var outward = ReadOutwardSides();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (outward[i] is not { } reversed || face is not
                { Plane: { } plane, SurfaceLabel: null, MassAttribute: null, Tolerance: 0,
                  ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null } ||
                face.Loops.Length != 1 || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                return null;
            if (reversed)
                normal = normal.Scale(-1);
            var (axis, positive) = normal switch
            {
                (1, 0, 0) => (0, true), (-1, 0, 0) => (0, false),
                (0, 1, 0) => (1, true), (0, -1, 0) => (1, false),
                (0, 0, 1) => (2, true), (0, 0, -1) => (2, false),
                _ => (-1, false),
            };
            if (axis < 0)
                return null;
            var station = Coordinate(plane.Origin, axis);
            foreach (var point in face.Surface.ControlPoints)
                if (!IsBridgeRoundoff(point, axis switch
                    {
                        0 => new(station, point.Y, point.Z),
                        1 => new(point.X, station, point.Z),
                        _ => new(point.X, point.Y, station),
                    }))
                    return null;
            supports[i] = (axis, station, positive);
        }

        var x = Levels(0);
        var y = Levels(1);
        var z = Levels(2);
        if (x.Length != 4 || y.Length != 2 || z.Length != 3)
            return null;
        var outer = new Bounds3d(x[0], y[0], z[0], x[3], y[1], z[2]);
        var slot = new Bounds3d(x[1], y[0], z[0], x[2], y[1], z[1]);
        var clearance = 64 * Math.Max(proof, Tolerance);
        if (new[] { x[1] - x[0], x[2] - x[1], x[3] - x[2], y[1] - y[0], z[1] - z[0], z[2] - z[1] }
                .Any(width => !(width > clearance && double.IsFinite(width))) ||
            GetEdge(guide) is not { Curve: LineSegment3d line, Interval: { Min: 0, Max: 1 } } ||
            line.Start.Y != y[0] || line.End.Y != y[0] || line.Start.Z != z[2] || line.End.Z != z[2] ||
            Math.Min(line.Start.X, line.End.X) != x[0] || Math.Max(line.Start.X, line.End.X) != x[3])
            return null;

        var canonical = new Point3d[_vertices.Length];
        var corners = ThinWallCorners(outer).Concat(ThinWallCorners(slot)).ToHashSet();
        for (var i = 0; i < _vertices.Length; i++)
        {
            var vertex = _vertices[i];
            var matches = corners.Where(point => IsBridgeRoundoff(vertex.Point, point)).Take(2).ToArray();
            if (matches is not [var exact] || vertex.Tolerance != (slot.Contains(exact) ? Tolerance : 0))
                return null;
            canonical[i] = exact;
            corners.Remove(exact);
        }
        var stock = new BridgeRoundStock(outer, slot, default, canonical);
        var matched = new HashSet<int>();
        if (!MatchRect(outer, 2, true, false, out var top) ||
            !MatchFace(1, y[0], false, Notch(y[0]), ordered: true, out var front) ||
            !MatchFace(1, y[1], true, Notch(y[1]), ordered: true, out _) ||
            GetRadialEdgeUses(guide) is not [var a, var b] ||
            !((a.Face.Index == front && b.Face.Index == top) || (a.Face.Index == top && b.Face.Index == front)) ||
            !MatchRect(stock.BottomLeft, 2, false, false, out _) || !MatchRect(stock.BottomRight, 2, false, false, out _) ||
            !MatchRect(slot, 2, true, true, out _) ||
            !MatchRect(slot, 0, false, true, out var leftSlot) || !MatchRect(slot, 0, true, true, out var rightSlot))
            return null;
        foreach (var high in new[] { false, true })
            if (!MatchRect(outer, 0, high, false, out _))
                return null;
        if (matched.Count != _faces.Length)
            return null;

        Bounds3d? cutter = null;
        var roofSides = 0;
        for (var index = 0; index < _edges.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var edge = _edges[index];
            if (edge.MassAttribute is not null || edge.CurveLabel is not null || edge.IsNativeBareLine.HasValue ||
                edge.Curve is not LineSegment3d carrier || !ReadBridgeLine(edge, canonical, out var first, out var last) ||
                GetRadialEdgeUses(new(index)) is not [_, _] || !TryBoundEdgeTrimGap(new(index), proof, out _, token))
                return null;
            var inSlot = slot.Contains(first) && slot.Contains(last);
            var spansRoof = inSlot && first.X == last.X && first.Y != last.Y && first.Z == slot.Max.Z && last.Z == slot.Max.Z;
            if (index == guide.Index ? !(edge.Tolerance >= 0 && edge.Tolerance <= Tolerance) :
                edge.Tolerance != (inSlot && !spansRoof ? Tolerance : 0))
                return null;
            if (!spansRoof)
                continue;

            // The whole retained roof sides expose both original outside endpoints of the cutter in Y.
            var from = Math.Min(carrier.Start.Y, carrier.End.Y);
            var to = Math.Max(carrier.Start.Y, carrier.End.Y);
            var leftAnchor = _faces[leftSlot].Plane!.Origin;
            var rightAnchor = _faces[rightSlot].Plane!.Origin;
            var box = new Bounds3d(slot.Min.X, from, leftAnchor.Z, slot.Max.X, to, slot.Max.Z);
            if (!(from < y[0] && to > y[1] && leftAnchor.Y == from && rightAnchor.Y == from &&
                    leftAnchor.Z < z[0] && leftAnchor.Z == rightAnchor.Z) ||
                cutter is { } held && box != held)
                return null;
            cutter = box;
            roofSides++;
        }
        return roofSides == 2 && cutter is { } cut && CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            CheckOutwardSolid(cancellationToken: token).IsOutward ? stock with { Cutter = cut } : null;

        double[] Levels(int axis) => supports.Where(support => support.Axis == axis).Select(support => support.Level).Distinct().Order().ToArray();

        bool MatchRect(Bounds3d bounds, int axis, bool high, bool inward, out int face)
        {
            var level = Coordinate(high ? bounds.Max : bounds.Min, axis);
            var contour = ThinWallCorners(bounds).Where(point => Coordinate(point, axis) == level).Distinct().ToArray();
            return MatchFace(axis, level, high != inward, contour, ordered: false, out face);
        }

        bool MatchFace(int axis, double level, bool positive, Point3d[] contour, bool ordered, out int face)
        {
            face = -1;
            for (var i = 0; i < _faces.Length; i++)
            {
                if (supports[i] != (axis, level, positive) ||
                    !HasBridgeLoop(_faces[i].Loops[0], canonical, contour, ordered))
                    continue;
                if (face >= 0)
                    return false;
                face = i;
            }
            return face >= 0 && matched.Add(face);
        }

        Point3d[] Notch(double ordinate) =>
        [
            new(x[0], ordinate, z[0]), new(x[1], ordinate, z[0]), new(x[1], ordinate, z[1]), new(x[2], ordinate, z[1]),
            new(x[2], ordinate, z[0]), new(x[3], ordinate, z[0]), new(x[3], ordinate, z[2]), new(x[0], ordinate, z[2]),
        ];
    }

    private bool HasBridgeLoop(BrepLoopId id, Point3d[] vertices, Point3d[] contour, bool ordered)
    {
        var loop = GetLoop(id);
        if (loop.TrimCount != contour.Length || loop.Vertex is not null)
            return false;
        var visited = new HashSet<int>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } value)
                return false;
            var edge = GetEdge(value);
            if (!ReadBridgeLine(edge, vertices, out var start, out var end) ||
                !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } uv ||
                !HasThinWallAffineWeights(uv))
                return false;
            var a = Array.IndexOf(contour, start);
            var b = Array.IndexOf(contour, end);
            if (a < 0 || b < 0 || ordered && Math.Abs(a - b) is not (1 or 7) ||
                !visited.Add(trim.IsReversed ? b : a))
                return false;
        }
        return true;
    }

    private static bool ReadBridgeLine(BrepEdge edge, Point3d[] vertices, out Point3d start, out Point3d end)
    {
        start = end = default;
        if (edge.StartVertex is not { } first || edge.EndVertex is not { } last ||
            !(edge.Interval.Min >= edge.Curve.DomainStart && edge.Interval.Max <= edge.Curve.DomainEnd &&
              edge.Interval.Min < edge.Interval.Max))
            return false;
        start = vertices[first.Index];
        end = vertices[last.Index];

        var (a, b) = edge.Curve switch
        {
            LineSegment3d line => (line.Start, line.End),
            BSplineCurve { Degree: 1, ControlPoints.Length: 2 } form when HasThinWallAffineWeights(form) =>
                (form.ControlPoints[0], form.ControlPoints[1]),
            _ => (default, default),
        };
        if (a == b || start == end)
            return false;
        for (var component = 0; component < 3; component++)
        {
            var atStart = Coordinate(start, component);
            if (atStart == Coordinate(end, component) &&
                (Coordinate(a, component) != atStart || Coordinate(b, component) != atStart))
                return false;
        }
        var variation = (start.X != end.X ? 1 : 0) + (start.Y != end.Y ? 1 : 0) + (start.Z != end.Z ? 1 : 0);
        return variation == 1 && IsBridgeRoundoff(edge.Curve.Evaluate(edge.Interval.Min), start) &&
            IsBridgeRoundoff(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), end);
    }

    private static bool IsBridgeRoundoff(Point3d point, Point3d target) =>
        point == target || (new RoundedVector3d(point) - new RoundedVector3d(target)).ScaledLength().High <=
            CertifiedGeometry.Gamma(64) * Math.Max(point.MaximumMagnitude, target.MaximumMagnitude);

    private Brep? KeepBridgeRoundCarriers(Brep candidate, BridgeRoundStock stock, double proof, CancellationToken token)
    {
        var vertices = (BrepVertex[])candidate._vertices.Clone();
        var canonical = vertices.Select(vertex => vertex.Point).ToArray();
        var vertexIds = new Dictionary<BrepVertexId, BrepVertexId>();
        var mappedVertices = new HashSet<int>();
        for (var old = 0; old < stock.Vertices.Length; old++)
        {
            var point = stock.Vertices[old];
            if (point.Z != stock.Outer.Min.Z && !(point.Y == stock.Outer.Max.Y && stock.Slot.Contains(point)))
                continue;
            var matching = Enumerable.Range(0, vertices.Length)
                .Where(index => IsBridgeRoundoff(vertices[index].Point, point)).Take(2).ToArray();
            if (matching is not [var current] || !mappedVertices.Add(current) || vertices[current].Tolerance != _vertices[old].Tolerance)
                return null;
            vertexIds.Add(new(old), new(current));
            vertices[current] = _vertices[old];
            canonical[current] = point;
        }
        if (vertexIds.Count != 10)
            return null;

        var edges = (BrepEdge[])candidate._edges.Clone();
        var loops = (BrepLoop[])candidate._loops.Clone();
        var radial = candidate._authoredRadialUses is { } authored ? (BrepEdgeUseReference[]?[])authored.Clone() : null;
        var edits = new Dictionary<int, BrepTrim[]>();
        var retained = new HashSet<BrepEdgeId>();
        var clipped = 0;
        foreach (var source in _edges)
        {
            token.ThrowIfCancellationRequested();
            var first = source.StartVertex!.Value;
            var last = source.EndVertex!.Value;
            var keepsFirst = vertexIds.TryGetValue(first, out var from);
            var keepsLast = vertexIds.TryGetValue(last, out var to);
            if (!keepsFirst || !keepsLast)
            {
                if (!HasClippedBridgeRoofCarrier(candidate, stock, source, first, last, vertexIds, out var survives))
                    return null;
                if (survives)
                    clipped++;
                continue;
            }

            var matches = Enumerable.Range(0, edges.Length).Where(index =>
                edges[index].StartVertex == from && edges[index].EndVertex == to ||
                edges[index].StartVertex == to && edges[index].EndVertex == from).Take(2).ToArray();
            if (matches is not [var found] || !retained.Add(new(found)) || edges[found].Tolerance != source.Tolerance ||
                !ReadBridgeLine(edges[found], canonical, out _, out _))
                return null;
            var current = edges[found];
            var reversed = current.StartVertex == to;
            if (!reversed && current.Interval == source.Interval && Equals(current.Curve, source.Curve))
                continue;
            var uses = candidate.GetRadialEdgeUses(new(found));
            if (uses is not [_, _])
                return null;
            foreach (var use in uses)
            {
                var loop = candidate.GetFace(use.Face).Loops[use.LoopIndex];
                var previous = candidate.GetLoop(loop);
                if (!edits.TryGetValue(loop.Index, out var trims))
                {
                    trims = Enumerable.Range(0, previous.TrimCount).Select(previous.GetTrim).ToArray();
                    edits.Add(loop.Index, trims);
                }
                var trim = trims[use.TrimIndex];
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, current.Interval) is not
                    { Degree: 1, ControlPoints.Length: 2 } affine || !HasThinWallAffineWeights(affine))
                    return null;
                trims[use.TrimIndex] = trim with
                {
                    ParameterCurve = (reversed ? affine.Reverse() : affine).Reparameterize(source.Interval),
                    IsReversed = trim.IsReversed ^ reversed,
                };
            }

            // Both carrier versions are proved affine on these end stations. Restore the
            // original raw basis, direction and interval, with the paired UV clock above.
            edges[found] = source with { StartVertex = from, EndVertex = to };
            if (radial is not null)
                radial[found] = null;
        }
        if (retained.Count != 11 || clipped != 2)
            return null;
        foreach (var (loop, trims) in edits)
            loops[loop] = new(trims, loops[loop].Vertex);
        var held = new Brep(vertices, edges, loops, candidate._faces, candidate._shells, candidate._regions,
            radial, tolerance: candidate.Tolerance);
        return retained.All(id => held.TryBoundEdgeTrimGap(id, proof, out _, token)) ? held : null;
    }

    private static bool HasClippedBridgeRoofCarrier(Brep candidate, BridgeRoundStock stock, BrepEdge source,
        BrepVertexId first, BrepVertexId last, Dictionary<BrepVertexId, BrepVertexId> vertexIds, out bool survives)
    {
        survives = false;
        var a = stock.Vertices[first.Index];
        var b = stock.Vertices[last.Index];
        if (a.Z != stock.Slot.Max.Z || b.Z != stock.Slot.Max.Z || a.X != b.X || a.Y == b.Y ||
            !stock.Slot.Contains(a) || !stock.Slot.Contains(b))
            return true;

        survives = true;
        var backAtStart = a.Y == stock.Outer.Max.Y;
        var back = vertexIds[backAtStart ? first : last];
        var matches = candidate._edges.Count(edge =>
            Equals(edge.Curve, source.Curve) && edge.Tolerance == source.Tolerance &&
            (backAtStart
                ? edge.StartVertex == back && edge.Interval.Min == source.Interval.Min && edge.Interval.Max < source.Interval.Max
                : edge.EndVertex == back && edge.Interval.Max == source.Interval.Max && edge.Interval.Min > source.Interval.Min));
        return matches == 1;
    }

    private bool HasRetainedBridgeRoundBase(BridgeRoundStock stock, out HashSet<int> matched)
    {
        matched = [];
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (11, 27, 18, 11) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;
        var outward = ReadOutwardSides();
        if (!HasThinWallBoxPatch(stock.BottomLeft, 2, high: false, inward: false, outward, matched) ||
            !HasThinWallBoxPatch(stock.BottomRight, 2, high: false, inward: false, outward, matched))
            return false;

        var back = -1;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
            if (plane is null || outward[i] is not { } reversed || plane.Origin.Y != stock.Outer.Max.Y ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
                (reversed ? normal.Scale(-1) : normal) != new Vector3d(0, 1, 0) ||
                !face.Surface.ControlPoints.ToArray().All(point => point.Y == stock.Outer.Max.Y))
                continue;
            if (back >= 0)
                return false;
            back = i;
        }
        return back >= 0 && matched.Add(back);
    }

    private bool TryLabelBridgeRound(Frame3d frame, double radius, [NotNullWhen(true)] out Brep? result, out BrepFaceId faceId)
    {
        result = null;
        faceId = default;
        var cylinder = new CylinderSurface3d(frame, radius);
        var found = -1;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (face.Plane is not null || face.SurfaceLabel is not null ||
                (face.Surface.DegreeU, face.Surface.DegreeV) is not ((1, 2) or (2, 1)) || face.Surface.Weights.IsEmpty ||
                !face.Surface.LiesOnAnalyticSupport(cylinder))
                continue;
            if (found >= 0)
                return false;
            found = i;
        }
        if (found < 0)
            return false;
        var faces = (BrepFace[])_faces.Clone();
        faces[found] = faces[found].WithSurfaceLabel(new CylinderFaceLabel(frame, radius));
        faceId = new(found);
        result = new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return true;
    }
}
