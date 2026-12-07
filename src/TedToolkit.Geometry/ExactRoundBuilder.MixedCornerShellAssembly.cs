// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail and rib attachment in SolidCore's blend/fillet_executive/session/insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed class MixedShellAssembly(Brep host, MixedCornerSideRoles roles, BrepFaceId common, MixedCornerRim rim,
        double tolerance, CancellationToken cancellationToken)
    {
        private readonly List<BrepVertex> _vertices = new(host.Vertices.ToArray());
        private readonly List<BrepEdge> _edges = new(host.Edges.ToArray());
        private readonly List<BrepFace> _faces = new(host.Faces.ToArray());
        private readonly List<BrepLoop> _loops = new(host.Loops.ToArray());
        private readonly HashSet<BrepEdgeId> _shortened = [];
        private readonly Dictionary<BrepFaceId, List<BrepEdgeId>> _added = [];
        private readonly Dictionary<BrepEdgeId, BSplineCurve> _curvedCapTrims = [];

        internal bool TryAssemble(MixedShellRound crossing, MixedShellRound extending,
            [NotNullWhen(true)] out MixedCornerOpenShell? opening)
        {
            opening = null;
            var commonContact = AddVertex(End(rim.CrossingSection));
            var crossingContact = AddVertex(End(rim.OriginalSide));
            var extendingContact = AddVertex(Start(rim.ContinuedSide));
            var originalSide = AddEdge(rim.OriginalSide, roles.Vertex, crossingContact);
            var continuedSide = AddEdge(rim.ContinuedSide, extendingContact, roles.Vertex);
            AddToFace(extending.Wall, originalSide);
            AddToFace(extending.Wall, continuedSide);
            if (!Shorten(roles.SideEdge, roles.Vertex, crossingContact) ||
                !TryAttachRound(crossing, commonContact, crossingContact, out var crossingSection) ||
                !TryAttachRound(extending, commonContact, extendingContact, out var extendingSection))
                return false;

            foreach (var id in _added.Keys)
                if (!TryRewriteHostFace(id))
                    return false;
            if (!TryReadOrientedShell([originalSide, continuedSide, crossingSection, extendingSection], out var sides))
                return false;

            var rebuilt = new Brep(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(),
                [new(new(0), sides)], [new(true, [new(0)])], tolerance: Math.Max(host.Tolerance, tolerance));
            var keep = Enumerable.Repeat(true, rebuilt.Faces.Length).ToArray();
            var shell = BrepStitcher.KeepFaces(rebuilt, keep, out var edgeIds, out var vertices);
            if (shell.CheckTopology(cancellationToken).Length != 0 ||
                !shell.CertifyTrimmedSurfaceLifts(Math.Max(host.Tolerance, tolerance), cancellationToken))
                return false;
            foreach (var id in _added.Keys)
                if (shell.CheckFaceLoops(id, checkIntersections: true, cancellationToken).Length != 0)
                    return false;
            for (var i = host.Faces.Length; i < shell.Faces.Length; i++)
                if (shell.CheckFaceLoops(new(i), checkIntersections: true, cancellationToken).Length != 0)
                    return false;
            opening = new(shell, vertices[roles.Vertex], edgeIds[originalSide]);
            return true;
        }

        private bool TryAttachRound(MixedShellRound round, BrepVertexId commonNear, BrepVertexId wallNear,
            out BrepEdgeId cornerSection)
        {
            cornerSection = default;
            var commonFar = AddVertex(Start(round.CommonRail));
            var wallFar = AddVertex(Start(round.WallRail));
            if (!Shorten(round.Cap.First, round.FarVertex, commonFar) ||
                !Shorten(round.Cap.Second, round.FarVertex, wallFar))
                return false;
            var top = AddEdge(round.CommonRail, commonFar, commonNear);
            var side = AddEdge(round.WallRail, wallFar, wallNear);
            var rib = AddEdge(round.FarSection, wallFar, commonFar);
            cornerSection = round.CornerStartsOnCommon
                ? AddEdge(round.CornerSection, commonNear, wallNear)
                : AddEdge(round.CornerSection, wallNear, commonNear);
            AddToFace(common, top);
            AddToFace(round.Wall, side);
            AddToFace(round.Cap.Id, rib);
            if (round.FarCapTrim is { } capTrim)
                _curvedCapTrims.Add(rib, ReadSectionTrim(new(host.GetFace(round.Cap.Id).Surface, capTrim)));

            BrepEdgeUse[] boundary = [
                new(top, false, round.CommonRail.Support!.ParameterCurve),
                new(cornerSection, !round.CornerStartsOnCommon, ReadSectionTrim(round.CornerSection.Support!)),
                new(side, true, round.WallRail.Support!.ParameterCurve),
                new(rib, false, ReadSectionTrim(round.FarSection.Support!)),
            ];
            var topUv = round.CommonRail.Support;
            var sideUv = round.WallRail.Support;
            var uvOrigin = topUv.EvaluateUv(topUv.DomainStart);
            var along = topUv.EvaluateUv(topUv.DomainEnd).OffsetFrom(uvOrigin);
            var across = sideUv.EvaluateUv(sideUv.DomainStart).OffsetFrom(uvOrigin);
            var winding = along.Cross(across);
            if (!(Math.Abs(winding) > 0 && double.IsFinite(winding)))
                return false;
            if (winding < 0)
            {
                Array.Reverse(boundary);
                for (var i = 0; i < boundary.Length; i++)
                    boundary[i] = boundary[i] with { IsReversed = !boundary[i].IsReversed };
            }
            _faces.Add(new(topUv.Surface, [new(_loops.Count)]));
            _loops.Add(new(boundary));
            return true;
        }

        private static BSplineCurve ReadSectionTrim(CurveOnSurface trace)
        {
            // A cut at an isoparametric rail can round outside its exact chart endpoint.
            var uv = trace.ParameterCurve;
            var bounds = trace.SurfaceDomain;
            var points = uv.ControlPoints;
            var start = Snap(points[0]);
            var end = Snap(points[^1]);
            if (start == points[0] && end == points[^1])
                return uv;
            var controls = points.ToArray();
            controls[0] = start;
            controls[^1] = end;
            return new(uv.Degree, controls, uv.Knots, uv.Weights);

            Point3d Snap(Point3d point) => new(SnapAxis(point.X, bounds.U), SnapAxis(point.Y, bounds.V), 0);

            static double SnapAxis(double value, ParameterInterval interval)
            {
                var clamped = interval.Clamp(value);
                var margin = 64 * (Math.BitIncrement(1d) - 1) * Math.Max(1, interval.MaximumMagnitude);
                return Math.Abs(value - clamped) <= margin ? clamped : value;
            }
        }

        private bool Shorten(BrepEdgeId id, BrepVertexId at, BrepVertexId replacement)
        {
            var edge = host.GetEdge(id);
            if (!_shortened.Add(id) || !IsOpen(edge) || !Touches(edge, at))
                return false;
            var start = edge.StartVertex!.Value;
            var end = edge.EndVertex!.Value;
            var a = host.GetVertex(start).Point;
            var b = host.GetVertex(end).Point;
            var point = _vertices[replacement.Index].Point;
            if (point.OffsetFrom(a).Length <= tolerance || point.OffsetFrom(b).Length <= tolerance)
                return false;

            var range = edge.Interval;
            var contact = edge.Curve.DropPoint(point, new(CurvePointQuery.Intersect, tolerance, range.Midpoint), range).Solution;
            if (contact is not { } hit || hit.Distance > tolerance)
                return false;
            var parameter = hit.Parameters.Min;
            var fromStart = start == at;
            var interval = fromStart ? new ParameterInterval(parameter, range.Max) : new(range.Min, parameter);
            if (!(parameter > range.Min && parameter < range.Max))
                return false;
            _edges[id.Index] = edge with
            {
                StartVertex = fromStart ? replacement : start,
                EndVertex = fromStart ? end : replacement,
                Interval = interval,
                Tolerance = Math.Max(edge.Tolerance, hit.Distance),
            };
            return true;
        }

        private bool TryRewriteHostFace(BrepFaceId id)
        {
            var face = host.GetFace(id);
            if (face.Loops.Length != 1)
                return false;
            var loopId = face.Loops[0];
            var previous = host.GetLoop(loopId);
            var uses = previous.Edges.ToArray();
            if (uses.Length != previous.TrimCount)
                return false;
            var remaining = uses.Where(use => use.Edge != roles.CrossingRound && use.Edge != roles.ExtendingRound).ToArray();
            if (remaining.Length == 0)
                return false;
            var available = remaining.Select(use => use.Edge).Concat(_added[id]).ToHashSet();
            if (available.Count != remaining.Length + _added[id].Count || available.Count < 3)
                return false;
            var plane = face.Plane ?? (AffineSurfaceChart.TryCreate(face.Surface, out var chart) ? OpenBlendPlane(chart) : null);
            var bounds = face.Surface.ActiveSurfaceBounds;
            if (plane is not null)
            {
                // Projection can put a control a few ulps beyond the original plane's rectangle.
                var margin = 256 * (Math.BitIncrement(1d) - 1) * Math.Max(1,
                    Math.Max(bounds.U.MaximumMagnitude, bounds.V.MaximumMagnitude));
                bounds = new(bounds.Min.X - margin, bounds.Min.Y - margin, bounds.Max.X + margin, bounds.Max.Y + margin);
            }
            var rebuilt = new List<BrepEdgeUse>(available.Count);
            var current = remaining[0].Edge;
            var reversed = remaining[0].IsReversed;
            var first = From(_edges[current.Index], reversed);
            while (available.Remove(current))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = _edges[current.Index];
                var range = new SurfaceBoundaryEdge(edge.Curve, edge.Interval);
                var authored = Array.Find(remaining, use => use.Edge == current).ParameterCurve;
                if (authored is null || _shortened.Contains(current))
                {
                    if (plane is not null)
                    {
                        if (!SurfaceParameterCurves.TryRecoverExact(plane, range, out var trace, tolerance, bounds) ||
                            trace is not ICurve3d curve)
                            return false;
                        authored = curve;
                    }
                    else if (_curvedCapTrims.TryGetValue(current, out var trace))
                        authored = trace;
                    else if (authored is not null && BrepCurveGeometry.ReadExactAffineSpline(authored,
                            new(authored.DomainStart, authored.DomainEnd)) is { } source)
                        authored = source.Reparameterize(host.GetEdge(current).Interval).Extract(edge.Interval);
                    else
                        return false;
                }
                rebuilt.Add(new(current, reversed, authored));
                var end = From(edge, !reversed);
                if (end == first)
                    break;
                var found = false;
                foreach (var candidate in available)
                {
                    var member = _edges[candidate.Index];
                    if (!Touches(member, end))
                        continue;
                    if (found)
                        return false;
                    current = candidate;
                    reversed = member.EndVertex == end;
                    found = true;
                }
                if (!found)
                    return false;
            }
            if (available.Count != 0 || From(_edges[rebuilt[^1].Edge.Index], !rebuilt[^1].IsReversed) != first)
                return false;
            _loops[loopId.Index] = new(rebuilt.ToArray());
            if (plane is not null)
                _faces[id.Index] = new(plane, bounds, [loopId], face.FirstSideIsReversed, face.MassAttribute);
            return true;
        }

        private bool TryReadOrientedShell(BrepEdgeId[] opening, out BrepFaceUse[] sides)
        {
            sides = [];
            var outward = new List<BrepFaceUse>();
            foreach (var shell in host.Shells)
                if (!host.GetRegion(shell.Region).IsVoid)
                    outward.AddRange(shell.Faces.ToArray());
            if (outward.Count != host.Faces.Length || outward.Select(use => use.Face).Distinct().Count() != outward.Count)
                return false;
            var commonSide = outward.Single(use => use.Face == common);
            for (var i = host.Faces.Length; i < _faces.Count; i++)
            {
                var own = _loops[_faces[i].Loops[0].Index];
                var other = _loops[_faces[common.Index].Loops[0].Index];
                var mates = own.Edges.ToArray().Join(other.Edges.ToArray(), a => a.Edge, b => b.Edge, (a, b) => (a, b)).ToArray();
                if (mates.Length != 1)
                    return false;
                var flip = mates[0].a.IsReversed == (mates[0].b.IsReversed ^ commonSide.IsReversed);
                outward.Add(new(new(i), flip));
                _faces[i] = _faces[i].WithLoops(_faces[i].Loops.ToArray(), flip);
            }

            var counts = new int[_edges.Count];
            var winding = new int[_edges.Count];
            foreach (var side in outward)
                foreach (var loop in _faces[side.Face.Index].Loops)
                    foreach (var trim in _loops[loop.Index].Edges)
                    {
                        counts[trim.Edge.Index]++;
                        winding[trim.Edge.Index] += trim.IsReversed ^ side.IsReversed ? -1 : 1;
                    }
            for (var i = 0; i < counts.Length; i++)
            {
                var id = new BrepEdgeId(i);
                if (id == roles.CrossingRound || id == roles.ExtendingRound)
                {
                    if (counts[i] != 0)
                        return false;
                }
                else if (opening.Contains(id) ? counts[i] != 1 : counts[i] != 2 || winding[i] != 0)
                    return false;
            }
            sides = [.. outward, .. outward.Select(use => use with { IsReversed = !use.IsReversed })];
            return true;
        }

        private void AddToFace(BrepFaceId face, BrepEdgeId edge)
        {
            if (!_added.TryGetValue(face, out var list))
                _added.Add(face, list = []);
            list.Add(edge);
        }

        private BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(_vertices.Count);
            _vertices.Add(new(point));
            return id;
        }

        private BrepEdgeId AddEdge(CoonsCornerSide side, BrepVertexId start, BrepVertexId end)
        {
            var curve = side.Boundary;
            var gap = Math.Max(Start(side).OffsetFrom(_vertices[start.Index].Point).Length,
                End(side).OffsetFrom(_vertices[end.Index].Point).Length);
            if (!(gap <= tolerance))
                throw new ArithmeticException("A mixed-round boundary misses its vertex.");
            var id = new BrepEdgeId(_edges.Count);
            _edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end) { Tolerance = gap });
            return id;
        }

        private static BrepVertexId From(BrepEdge edge, bool reversed) =>
            (reversed ? edge.EndVertex : edge.StartVertex) ??
            throw new ArgumentException("A mixed-round boundary edge needs two vertices.");

        private static Point3d Start(CoonsCornerSide side) => side.Boundary.Evaluate(side.Boundary.DomainStart);

        private static Point3d End(CoonsCornerSide side) => side.Boundary.Evaluate(side.Boundary.DomainEnd);
    }
}
