// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/blend_corner/end.rs and the D-prism end fixture in round_end_past_side_edge.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal enum DPrismArcEndRelation { Clear, AtLimit, Beyond }

    internal sealed record DPrismArcEndContact(BrepVertexId Corner, BrepEdgeId CapSide, BrepEdgeId CylinderSide,
        Point3d Stop, Point3d CapContact, Point3d CylinderContact);

    internal sealed record DPrismArcEndFit(DPrismArcEndRelation Relation, double FittingRadius,
        BrepFaceId FrontOwner, BrepFaceId CylinderOwner, BrepFaceId BottomOwner, BrepLoopId BottomLoop,
        DPrismArcEndContact First, DPrismArcEndContact Last, TorusFaceLabel? Label, SurfaceSplineForm? Form,
        TorusPlaneIntersectionCurve? FirstRib, TorusPlaneIntersectionCurve? LastRib);

    private sealed record DPrismArcEndStock(Circle3d Guide, CylinderSurface3d Cylinder, BrepFaceId FrontOwner,
        BrepFaceId CylinderOwner, AffineSurfaceChart Bottom, OpenCapSite First, OpenCapSite Last,
        BrepVertexId Start, BrepVertexId End, Vector3d Inward, Vector3d Up, Vector3d Right,
        double ChordDepth, double SweepLength, double Roundoff, double BottomFormDebit);

    internal static bool TryPrepareDPrismArcEndFit(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out DPrismArcEndFit? fit, CancellationToken cancellationToken = default)
    {
        fit = null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!(tolerance > 0 && double.IsFinite(tolerance) && radius > tolerance && double.IsFinite(radius)) ||
                !TryReadDPrismArcEndStock(body, guide, tolerance, cancellationToken, out var stock))
                return false;

            var outer = stock.Cylinder.Radius;
            var major = outer - radius;
            if (!(major > stock.ChordDepth + stock.Roundoff && radius < stock.SweepLength - stock.Roundoff))
                return false;

            // The endpoint ball touches the cylinder support. Clamping its foot to the original
            // cylindrical face would measure to the guide endpoint and give the wrong limit.
            var firstLimit = AtStop(stock.First.FirstEnd);
            var lastLimit = AtStop(stock.Last.FirstEnd);
            var limit = new RoundedInterval(Math.Min(firstLimit.Low, lastLimit.Low), Math.Min(firstLimit.High, lastLimit.High));
            if (!(limit.Low > stock.Roundoff))
                return false;
            var relation = radius < limit.Low ? DPrismArcEndRelation.Clear :
                radius > limit.High ? DPrismArcEndRelation.Beyond : DPrismArcEndRelation.AtLimit;
            var reach = CircularLineIntersection.HalfChordLength(major, stock.ChordDepth);
            var first = Contact(stock.Start, stock.First);
            var last = Contact(stock.End, stock.Last);
            TorusFaceLabel? label = null;
            SurfaceSplineForm? form = null;
            TorusPlaneIntersectionCurve? firstRib = null, lastRib = null;
            if (relation == DPrismArcEndRelation.Clear &&
                (!ClearsDPrismStop(stock, first, first.CapContact, tolerance) || !ClearsDPrismStop(stock, last, last.CapContact, tolerance) ||
                 !TryCutDPrismBottom(stock, first, last, major, radius, tolerance, cancellationToken,
                     out label, out form, out firstRib, out lastRib)))
                return false;

            fit = new(relation, double.Lerp(limit.Low, limit.High, .5), stock.FrontOwner, stock.CylinderOwner, stock.First.Id, stock.First.Loop,
                first, last, label, form, firstRib, lastRib);
            return true;

            RoundedInterval AtStop(Point3d point)
            {
                var delta = new RoundedVector3d(point) - new RoundedVector3d(stock.Cylinder.Frame.Origin);
                var distance = delta.Cross(new(stock.Cylinder.Frame.ZAxis)).ScaledLength();
                return ((RoundedInterval)outer).TightSubtract(distance).TightAdd(new(-stock.Roundoff, stock.Roundoff));
            }

            DPrismArcEndContact Contact(BrepVertexId vertex, OpenCapSite site)
            {
                var corner = body.GetVertex(vertex).Point;
                var side = Math.CopySign(reach, corner.OffsetFrom(stock.Guide.Center).Dot(stock.Right));
                var cap = stock.Guide.Center.Along(stock.Up, -stock.ChordDepth).Along(stock.Right, side);
                return new(vertex, site.First, site.Second, site.FirstEnd, cap, corner.Along(stock.Inward, radius));
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadDPrismArcEndStock(Brep body, BrepEdgeId guide, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out DPrismArcEndStock? stock)
    {
        stock = null;
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 18, 12, 8) ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid || (uint)guide.Index >= body.Edges.Length ||
            body.GetRadialEdgeUses(guide) is not [var a, var b] || a.Face == b.Face ||
            body.GetEdge(guide) is not { StartVertex: { } start, EndVertex: { } end } edge ||
            !TryReadOpenCircle(edge, tolerance / 8, out var circle, out var sweep) || !(sweep > Math.PI))
            return false;
        var front = a.Face;
        var wall = b.Face;
        if (!TryReadDPrismPlane(front, out var frontChart))
        {
            (front, wall) = (wall, front);
            if (!TryReadDPrismPlane(front, out frontChart))
                return false;
        }

        var source = body.GetFace(wall);
        if (source is not { Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                MassAttribute: null, ScrewSweepDefinition: null, NativeScrewProvenance: null } ||
            !source.Surface.TryRecognizeAnalyticSupport(0, out var support, token) ||
            support is not { IsCertified: true, Support: CylinderSurface3d cylinder } ||
            !TryReadOpenCap(body, front, wall, guide, start, out var first) ||
            !TryReadOpenCap(body, front, wall, guide, end, out var last) ||
            first.Id != last.Id || first.Loop != last.Loop ||
            first.First == last.First || first.Second == last.Second ||
            !TryReadDPrismPlane(first.Id, out var bottom))
            return false;

        var firstPoint = body.GetVertex(start).Point;
        var lastPoint = body.GetVertex(end).Point;
        var scale = body.Vertices.ToArray().Max(vertex => Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(circle.Center).Length));
        var proof = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(256) * Math.Max(1, scale));
        var room = 8 * Math.Max(tolerance, proof);
        if (!(proof > 0 && double.IsFinite(scale)) || !first.SecondEnd.OffsetFrom(firstPoint).TryGetLengthAndDirection(out var length, out var inward) ||
            !Near(last.SecondEnd, lastPoint.Along(inward, length), proof) ||
            inward.Cross(cylinder.Frame.ZAxis).Length > AngularRoundoff ||
            inward.Cross(circle.Frame.ZAxis).Length > AngularRoundoff ||
            inward.Cross(frontChart.Frame.ZAxis).Length > AngularRoundoff ||
            Math.Abs(bottom.Frame.ZAxis.Dot(inward)) > AngularRoundoff ||
            Math.Abs(cylinder.Radius - circle.Radius) > proof ||
            circle.Center.OffsetFrom(cylinder.Frame.Origin).Cross(inward).Length > proof ||
            Math.Abs(frontChart.Frame.ToLocal(circle.Center).Z) > proof)
            return false;

        var up = bottom.Frame.ZAxis;
        var depth = bottom.Frame.ToLocal(circle.Center).Z;
        if (depth < 0)
            (up, depth) = (up.Scale(-1), -depth);
        if (!inward.Cross(up).TryNormalizeDirection(out var right) ||
            !(depth > room && cylinder.Radius - depth > room && length > room))
            return false;
        if (firstPoint.OffsetFrom(circle.Center).Dot(right) < 0)
            right = right.Scale(-1);
        var halfChord = CircularLineIntersection.HalfChordLength(cylinder.Radius, depth);
        var firstStop = first.FirstEnd.OffsetFrom(circle.Center).Dot(right);
        var lastStop = last.FirstEnd.OffsetFrom(circle.Center).Dot(right);
        var cornerAngle = Math.Asin(depth / cylinder.Radius);
        if (!(lastStop < -room && firstStop > room && halfChord + lastStop > room && halfChord - firstStop > room) ||
            Math.Abs(sweep - (Math.PI + 2 * cornerAngle)) * cylinder.Radius > proof ||
            !Near(firstPoint, At(halfChord, 0, -depth), proof) || !Near(lastPoint, At(-halfChord, 0, -depth), proof) ||
            !Near(first.FirstEnd, At(firstStop, 0, -depth), proof) || !Near(last.FirstEnd, At(lastStop, 0, -depth), proof))
            return false;

        var frontLoop = body.GetLoop(body.GetFace(front).Loops[0]);
        if (frontLoop.Edges.Length != 6 || body.GetLoop(first.Loop).Edges.Length != 8 ||
            body.GetLoop(source.Loops[0]).Edges.Length != 4)
            return false;
        var frontCorners = Vertices(front).Where(point => !Near(point, firstPoint, proof) && !Near(point, lastPoint, proof) &&
            !Near(point, first.FirstEnd, proof) && !Near(point, last.FirstEnd, proof)).ToArray();
        if (frontCorners is not [var highA, var highB])
            return false;
        if (highA.OffsetFrom(circle.Center).Dot(right) < highB.OffsetFrom(circle.Center).Dot(right))
            (highA, highB) = (highB, highA);
        var ledge = highA.OffsetFrom(first.FirstEnd).Dot(up);
        if (!(ledge > room && depth - ledge > room) || !Near(highA, At(firstStop, 0, ledge - depth), proof) ||
            !Near(highB, At(lastStop, 0, ledge - depth), proof) ||
            !Matches(front, [firstPoint, first.FirstEnd, highA, highB, last.FirstEnd, lastPoint]))
            return false;

        var rear = body.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(circle.Center).Dot(inward));
        var blockA = At(firstStop, rear, -depth);
        var blockB = At(lastStop, rear, -depth);
        var raisedA = At(firstStop, rear, ledge - depth);
        var raisedB = At(lastStop, rear, ledge - depth);
        if (!(rear < -room) ||
            !Matches(first.Id, [firstPoint, first.FirstEnd, blockA, blockB, last.FirstEnd, lastPoint, last.SecondEnd, first.SecondEnd]) ||
            !Matches(wall, [firstPoint, lastPoint, last.SecondEnd, first.SecondEnd]))
            return false;
        var other = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => id != front && id != first.Id && id != wall).ToArray();
        if (other.Any(id => !TryReadDPrismPlane(id, out _)) ||
            !other.Any(id => Matches(id, [first.SecondEnd, last.SecondEnd])) ||
            !other.Any(id => Matches(id, [first.FirstEnd, blockA, raisedA, highA])) ||
            !other.Any(id => Matches(id, [last.FirstEnd, blockB, raisedB, highB])) ||
            !other.Any(id => Matches(id, [blockA, blockB, raisedB, raisedA])) ||
            !other.Any(id => Matches(id, [highA, raisedA, raisedB, highB])))
            return false;

        var farArc = body.GetLoop(source.Loops[0]).Edges.ToArray()
            .Single(use => use.Edge != first.Second && use.Edge != last.Second && use.Edge != guide).Edge;
        foreach (var id in Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)))
        {
            token.ThrowIfCancellationRequested();
            var span = body.GetEdge(id);
            if (span.MassAttribute is not null || span.StartVertex is not { } from || span.EndVertex is not { } to ||
                !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: false, token))
                return false;
            if (id == guide)
                continue;
            if (id == farArc)
            {
                if (!TryReadOpenCircle(span, tolerance / 8, out var farCircle, out var farSweep) ||
                    !Near(farCircle.Center, circle.Center.Along(inward, length), proof) ||
                    Math.Abs(farCircle.Radius - circle.Radius) > proof || Math.Abs(farSweep - sweep) * cylinder.Radius > proof)
                    return false;
            }
            else if (!FollowsBoxSegment(span, body.GetVertex(from).Point, body.GetVertex(to).Point, proof))
                return false;
        }
        if (body.Vertices.ToArray().Any(vertex => vertex.MassAttribute is not null) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        var bottomSurface = body.GetFace(first.Id).Surface;
        var bottomPlane = OpenBlendPlane(bottom);
        var bottomDebit = 0d;
        for (var u = 0; u < bottomSurface.ControlPointCountU; u++)
            for (var v = 0; v < bottomSurface.ControlPointCountV; v++)
            {
                var station = bottomSurface.GetGrevilleCoordinates(u, v);
                var control = bottomSurface.ControlPoints[u * bottomSurface.ControlPointCountV + v];
                if (!CurveGapQueries.TryBoundPointDistance(control, bottomPlane.Evaluate(station.X, station.Y), out var debit))
                    return false;
                bottomDebit = Math.Max(bottomDebit, debit);
            }
        // The affine chart guard requires the modeled support weights to be uniform. The largest
        // control residual then encloses the original bottom form over its entire active rectangle.
        stock = new(circle, cylinder, front, wall, bottom, first, last, start, end, inward, up, right, depth, length, proof, bottomDebit);
        return true;

        Point3d At(double x, double y, double z) => circle.Center.Along(right, x).Along(inward, y).Along(up, z);
        Point3d[] Vertices(BrepFaceId owner) => body.GetLoop(body.GetFace(owner).Loops[0]).Edges.ToArray().Select(use =>
            body.GetVertex((use.IsReversed ? body.GetEdge(use.Edge).EndVertex : body.GetEdge(use.Edge).StartVertex)!.Value).Point).ToArray();

        bool Matches(BrepFaceId owner, Point3d[] points)
        {
            var authored = Vertices(owner);
            if (authored.Length != points.Length)
                return false;
            var anchor = Array.FindIndex(authored, point => Near(points[0], point, proof));
            return anchor >= 0 && (Follow(1) || Follow(-1));

            bool Follow(int direction) => Enumerable.Range(0, authored.Length).All(i =>
                Near(authored[(anchor + authored.Length + direction * i) % authored.Length], points[i], proof));
        }

        bool TryReadDPrismPlane(BrepFaceId id, out AffineSurfaceChart chart)
        {
            chart = default;
            var face = body.GetFace(id);
            return face is { Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                    MassAttribute: null, ScrewSweepDefinition: null, NativeScrewProvenance: null } &&
                AffineSurfaceChart.TryCreate(face.Surface, out chart) &&
                (face.Plane is not null || face.Surface.TryRecognizeAnalyticSupport(0, out var plane, token) &&
                    plane is { IsCertified: true, Support: PlanarSurface3d });
        }
    }

    private static bool TryCutDPrismBottom(DPrismArcEndStock stock, DPrismArcEndContact first, DPrismArcEndContact last,
        double major, double radius, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out TorusFaceLabel? label, [NotNullWhen(true)] out SurfaceSplineForm? form,
        [NotNullWhen(true)] out TorusPlaneIntersectionCurve? firstRib, [NotNullWhen(true)] out TorusPlaneIntersectionCurve? lastRib)
    {
        label = null;
        form = null;
        firstRib = null;
        lastRib = null;
        var center = stock.Guide.Center.Along(stock.Inward, radius);
        var plane = OpenBlendPlane(stock.Bottom);
        var capDomain = new Bounds2d(stock.Bottom.U, stock.Bottom.V);
        // Prefer the original angular direction in which right × up points outside the front.
        var right = stock.Inward.Cross(stock.Up);
        var root = Math.Asin(stock.ChordDepth / major);
        foreach (var pad in new[] { .5, .875, .0025 })
        {
            token.ThrowIfCancellationRequested();
            var turn = double.Lerp(root, Math.PI / 2, pad);
            var (sine, cosine) = Math.SinCos(-turn);
            if (!Frame3d.TryCreateFromStep(center, stock.Inward.Scale(-1), right.Scale(cosine).Add(stock.Up.Scale(sine)), out var frame))
                return false;
            var (candidate, angularDomain) = (new TorusFaceLabel(frame, major, radius, 0), new Bounds2d(0, 0, Math.PI + 2 * turn, Math.PI / 2));
            TorusPlaneIntersection? hit;
            try
            {
                hit = SurfaceIntersections.CutDPrismTorusBottom(candidate, angularDomain, plane, capDomain, tolerance, token);
            }
            catch (ArithmeticException)
            {
                continue;
            }
            if (hit is null || hit.Curves is not [var a, var b] || !hit.Points.IsEmpty ||
                !hit.Torus.Spline.LiesOnAnalyticSupport(new ToroidalSurface3d(frame, major, radius)) ||
                !Match(first, a, b, hit.Torus.ModeledDomain.V, out var firstCut) ||
                !Match(last, a, b, hit.Torus.ModeledDomain.V, out var lastCut) || firstCut == lastCut)
                continue;
            (label, form, firstRib, lastRib) = (candidate, hit.Torus, firstCut, lastCut);
            return true;
        }
        return false;

        bool Match(DPrismArcEndContact contact, TorusPlaneIntersectionCurve a, TorusPlaneIntersectionCurve b, ParameterInterval tube,
            [NotNullWhen(true)] out TorusPlaneIntersectionCurve? section)
        {
            section = Fits(a) ? a : Fits(b) ? b : null;
            return section is not null;

            bool Fits(TorusPlaneIntersectionCurve test)
            {
                var curve = test.Curve;
                var uv = test.TorusParameters.ControlPoints;
                return !test.IsTangent && ((RoundedInterval)test.PlaneLiftDeviationBound).TightAdd(stock.BottomFormDebit).High <= tolerance &&
                    test.TorusLiftDeviationBound <= tolerance && InSideStrip(contact, test) &&
                    (uv[0].Y == tube.Max && uv[^1].Y == tube.Min && Near(curve.ControlPoints[0], contact.CapContact, tolerance / 8) &&
                        Near(curve.ControlPoints[^1], contact.CylinderContact, tolerance / 8) ||
                     uv[^1].Y == tube.Max && uv[0].Y == tube.Min && Near(curve.ControlPoints[^1], contact.CapContact, tolerance / 8) &&
                        Near(curve.ControlPoints[0], contact.CylinderContact, tolerance / 8));
            }
        }

        bool InSideStrip(DPrismArcEndContact contact, TorusPlaneIntersectionCurve test)
        {
            var curve = test.Curve;
            var floor = test.PlaneParameters;
            if (curve.Weights.IsEmpty || !curve.Weights.SequenceEqual(floor.Weights) ||
                !curve.Knots.SequenceEqual(floor.Knots))
                return false;
            var front = new RoundedVector3d(stock.Guide.Center);
            for (var i = 0; i < curve.ControlPoints.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var point = curve.ControlPoints[i];
                var axial = (new RoundedVector3d(point) - front).Dot(new(stock.Inward));
                var uv = floor.ControlPoints[i];
                if (!(curve.Weights[i] > 0 && axial.Low >= -stock.Roundoff && axial.High <= radius + stock.Roundoff &&
                      capDomain.Contains(new Point2d(uv.X, uv.Y))) || !ClearsDPrismStop(stock, contact, point, tolerance))
                    return false;
            }
            return true;
        }
    }

    private static bool ClearsDPrismStop(DPrismArcEndStock stock, DPrismArcEndContact contact, Point3d point, double tolerance)
    {
        var direction = Math.CopySign(1, contact.Stop.OffsetFrom(stock.Guide.Center).Dot(stock.Right));
        var gap = (new RoundedVector3d(point) - new RoundedVector3d(contact.Stop)).Dot(new(stock.Right)).TightMultiply(direction);
        return gap.Low > tolerance + stock.Roundoff;
    }
}

public static partial class SurfaceIntersections
{
    internal static TorusPlaneIntersection? CutDPrismTorusBottom(TorusFaceLabel torus, Bounds2d angularDomain,
        PlanarSurface3d plane, Bounds2d capDomain, double tolerance, CancellationToken token) =>
        new TorusPlaneSection(torus, angularDomain, plane, capDomain, tolerance).CutDPrismBottomFromTube(token);

    private sealed partial class TorusPlaneSection
    {
        internal TorusPlaneIntersection? CutDPrismBottomFromTube(CancellationToken token)
        {
            var transverse = double.Hypot(_normal.X, _normal.Y);
            if (_phase != 0 || _tube != Math.PI / 2 ||
                !(Math.Abs(_offset) + Math.Abs(_normal.Z) * _minor < _major * transverse))
                return null;
            // The tube clock already knows its exact end stations. Solving the sweep at these
            // stations avoids recovering a small square root at the outer tangency of the tube.
            var normalAngle = Math.Atan2(_normal.Y, _normal.X);
            List<CircleCut> stations = [new(0, true), new(_tube, true)];
            foreach (var knot in _chart.Spline.KnotsU.ToArray().Distinct())
            {
                token.ThrowIfCancellationRequested();
                var chartRange = _chart.ModeledDomain;
                if (!(chartRange.U.Min < knot && knot < chartRange.U.Max))
                    continue;
                var angle = _chart.ToAnalyticParameters(new(knot, chartRange.V.Min)).X;
                var radial = TransverseNormal(angle);
                var target = Math.FusedMultiplyAdd(-_major, radial, _offset) / _minor;
                var cuts = new List<CircleCut>();
                AddCircularRoots(cuts, target, radial, _normal.Z);
                foreach (var cut in cuts)
                    if (cut.Angle > AngularRoundoff && cut.Angle < _tube - AngularRoundoff)
                        stations.Add(cut);
            }
            var ordered = SortCircleCuts(stations);
            foreach (var sign in new[] { -1, 1 })
            {
                var trace = new TorusSplineTrace();
                for (var i = 1; i < ordered.Length; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var cell = new ParameterInterval(ordered[i - 1].Angle, ordered[i].Angle);
                    FitTraceSpan(trace, cell, t => ReadUv(cell.Evaluate(t), sign));
                }
                CommitTrace(trace);
            }
            return new(_chart, _curves.ToArray(), []);

            Point2d ReadUv(double tube, int sign)
            {
                token.ThrowIfCancellationRequested();
                var (sin, cos) = PlanarConic.SinCos(tube);
                var radius = Math.FusedMultiplyAdd(_minor, cos, _major);
                var projected = Math.FusedMultiplyAdd(-_normal.Z, _minor * sin, _offset) / (transverse * radius);
                if (!(projected > -1 && projected < 1))
                    throw new ArithmeticException("The bottom plane does not have two separated sweep roots on the tube.");
                var sweep = WrapTorusAngle(normalAngle + sign * Math.Acos(projected));
                if (!(sweep > 0 && sweep < _sweep))
                    throw new ArithmeticException("A bottom rib leaves the selected torus chart.");
                return _chart.ModeledDomain.Clamp(new(SnapTorusParameter(ToParameter(sweep, true)),
                    SnapTorusParameter(ToParameter(tube, false))));
            }
        }
    }
}
