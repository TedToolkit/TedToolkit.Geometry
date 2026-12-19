// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The two chains crossing a spline extrusion's rounded lip use the straight-rail
// branch of solidcore-blend/src/blend/fillet_geom/p2.rs::rail_crossings (#25628).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct NotchRail(BrepEdgeId Edge, BrepFaceId Outside, BrepFaceId Inside);

    internal Brep? ChamferRoundedNotch(ReadOnlySpan<BrepChamferRequest> requests, double tolerance,
        CancellationToken cancellationToken)
    {
        if (requests.Length != 7 || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            (_faces.Length, _loops.Length, _edges.Length, _vertices.Length, _shells.Length) != (9, 9, 20, 13, 2) ||
            HasMassAttributes() || _faces.Any(face => face.Loops.Length != 1) ||
            requests[0].Size.MeasureAt(Math.PI / 2) is not SetbackChamfer dimensions)
            return null;
        var reach = Math.Max(Tolerance, tolerance);
        if (!(dimensions.FirstDistance > 32 * reach && dimensions.SecondDistance > 32 * reach))
            return null;
        var rails = new List<NotchRail>();
        foreach (var request in requests)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (request.Size != requests[0].Size || GetRadialEdgeUses(request.Edge) is not [var a, var b] ||
                a.Face == b.Face || a.Face != request.FirstSupport && b.Face != request.FirstSupport)
                return null;
            var wall = a.Face == request.FirstSupport ? b.Face : a.Face;
            if (GetFace(wall).Plane is null)
                return null;
            rails.Add(new(request.Edge, request.FirstSupport, wall));
        }
        rails.Sort((a, b) => a.Edge.Index.CompareTo(b.Edge.Index));
        try
        {
            var top = rails.Where(r => GetFace(r.Outside).Plane is not null).ToArray();
            var rounds = rails.Where(r => GetFace(r.Outside).ProceduralBlend?.Definition is CircularRoundSurface3d
                { RadiusLaw: null }).ToArray();
            var uprights = rails.Except(top).Except(rounds).ToArray();
            if (top.Length != 3 || rounds.Length != 2 || uprights.Length != 2 ||
                top.Any(r => r.Outside != top[0].Outside) || uprights[0].Outside != uprights[1].Outside ||
                GetFace(uprights[0].Outside).NurbsForm is not { DegreeU: 3, DegreeV: 1, ControlPointCountV: 2 } ||
                rounds[0].Inside == rounds[1].Inside || rounds[0].Outside == rounds[1].Outside)
                return null;
            var back = top.Single(t => rounds.All(r => t.Inside != r.Inside));
            var builder = new RoundedNotchBuilder(this, rails, dimensions.FirstDistance, dimensions.SecondDistance,
                reach, cancellationToken);
            foreach (var arc in rounds)
                if (!builder.AddChain(back, top.Single(t => t.Inside == arc.Inside), arc,
                        uprights.Single(t => t.Inside == arc.Inside)))
                    return null;
            return builder.Close(uprights[0].Outside);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private sealed class RoundedNotchBuilder(Brep stock, List<NotchRail> rails, double along, double down,
        double reach, CancellationToken cancellationToken)
    {
        private readonly List<BrepVertex> _vertices = new(stock._vertices);
        private readonly List<BrepEdge> _edges = new(stock._edges);
        private readonly Dictionary<BrepVertexId, BrepVertexId> _outside = [];
        private readonly Dictionary<BrepVertexId, double> _feet = [];
        private readonly Dictionary<BrepEdgeId, BSplineCurve> _outerRails = [];
        private readonly Dictionary<BrepEdgeId, BSplineCurve> _innerRails = [];
        private readonly Dictionary<(BrepFaceId Face, BrepEdgeId Edge), ICurve3d> _trims = [];
        private readonly HashSet<BrepEdgeId> _changed = [];

        internal bool AddChain(NotchRail back, NotchRail top, NotchRail arc, NotchRail side)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var corner = Common(back.Edge, top.Edge);
            var crown = Common(top.Edge, arc.Edge);
            var turn = Common(arc.Edge, side.Edge);
            var foot = Other(side.Edge, turn);
            var p = Point(corner);
            var q = Point(crown);
            var r = Point(turn);
            var bottom = Point(foot);
            var face = stock.GetFace(arc.Outside);
            if (face.ProceduralBlend is not { HasVerifiedSplineForm: true, Definition: CircularRoundSurface3d circle } ||
                !p.OffsetFrom(Point(Other(back.Edge, corner))).TryNormalizeDirection(out var across) ||
                !q.OffsetFrom(p).TryGetLengthAndDirection(out var flat, out var forward) ||
                !bottom.OffsetFrom(r).TryGetLengthAndDirection(out var height, out var vertical))
                return false;
            var radius = Math.Abs(circle.First.SignedOffset);
            if (!(radius - down > 32 * reach && height > 32 * reach && flat > 32 * reach) ||
                Math.Abs(circle.Second.SignedOffset) != radius ||
                Math.Abs(across.Dot(forward)) * along > reach || Math.Abs(across.Dot(vertical)) * down > reach ||
                Math.Abs(forward.Dot(vertical)) * down > reach ||
                q.Along(vertical, radius).Along(forward, radius).OffsetFrom(r).Length > reach ||
                !StraightRail(back.Edge, corner, forward.Scale(-1)) || !StraightRail(top.Edge, corner, across))
                return false;

            // The reflex mitre lies on both offset lines, even when the top run
            // ends before the setback. Cut the two inherited lip rails at the
            // displaced wall, retaining the remote seam and both trim clocks.
            var mitre = p.Along(across, along).Along(forward, -along);
            var cap = CutRim(arc.Outside, top.Outside, crown, p, across);
            var rim = CutRim(arc.Outside, side.Outside, turn, p, across);
            if (cap is null || rim is null ||
                !ReadArc(face.NurbsForm, cap.Value, rim.Value, p, across, out var rail, out var guide))
                return false;

            var footUv = Use(side.Outside, side.Edge).ParameterCurve.Evaluate(At(side.Edge, foot));
            var wall = stock.GetFace(side.Outside).NurbsForm;
            var u = rim.Value.Mate.X;
            var basePoint = wall.Evaluate(u, footUv.Y);
            if (basePoint.OffsetFrom(rim.Value.Point.Along(vertical, height)).Length > reach ||
                Math.Abs(basePoint.OffsetFrom(p).Dot(across) - along) > reach)
                return false;
            _feet.Add(foot, u);
            Add(corner, p.Along(vertical, down), mitre);
            var outerCrown = Add(crown, q.Along(vertical, down), cap.Value.Point);
            var outerTurn = Add(turn, r.Along(forward, -down), rim.Value.Point);
            Add(foot, bottom.Along(forward, -down), basePoint);
            if (!BindCut(cap.Value, outerCrown) || !BindCut(rim.Value, outerTurn))
                return false;

            // A common angle parameter keeps the bevel ruling radial on the
            // quarter round. Each wall has its own measured radius and centre.
            var center = q.Along(vertical, radius);
            var outerCenter = cap.Value.Point.Along(vertical, radius);
            var ratio = (radius - down) / radius;
            var controls = rail.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
                controls[i] = center.Along(controls[i].OffsetFrom(outerCenter), ratio);
            controls[0] = _vertices[crown.Index].Point;
            controls[^1] = _vertices[turn.Index].Point;
            var inside = new BSplineCurve(rail.Degree, controls, rail.Knots);
            var reverse = stock.GetEdge(arc.Edge).StartVertex != crown;
            _innerRails.Add(arc.Edge, reverse ? inside.Reverse() : inside);
            _outerRails.Add(arc.Edge, reverse ? rail.Reverse() : rail);
            _trims.Add((arc.Outside, arc.Edge), reverse ? guide.Reverse() : guide);
            var sideUv = new LineSegment3d(new(u, rim.Value.Mate.Y, 0), new(u, footUv.Y, 0)).ToBSplineCurve();
            _trims.Add((side.Outside, side.Edge), stock.GetEdge(side.Edge).StartVertex == turn ? sideUv : sideUv.Reverse());
            return true;
        }

        // Suppress a spurious second crossing only when the offset curvature
        // drops less than the edge tolerance over twice the larger setback.
        private bool StraightRail(BrepEdgeId edgeId, BrepVertexId corner, Vector3d direction)
        {
            var edge = stock.GetEdge(edgeId);
            var jet = edge.Curve.EvaluateJet(At(edgeId, corner), edge.StartVertex == corner ?
                SplineKnotSide.Right : SplineKnotSide.Left);
            var curvature = jet.SecondDerivative.Dot(direction) / jet.FirstDerivative.LengthSquared;
            var shrink = 1 - curvature * along;
            var span = 2 * along;
            return shrink != 0 && .5 * Math.Abs(curvature / shrink) * span * span <= edge.Tolerance;
        }

        private readonly record struct RimCut(BrepEdgeId Edge, bool Start, ParameterInterval Kept, Point3d Point,
            Point3d Blend, Point3d Mate);

        private RimCut? CutRim(BrepFaceId blend, BrepFaceId other, BrepVertexId mouth, Point3d origin, Vector3d across)
        {
            var id = stock.GetLoop(stock.GetFace(blend).Loops[0]).Edges.ToArray().Single(trim =>
                stock.GetRadialEdgeUses(trim.Edge).ToArray().Any(use => use.Face == other)).Edge;
            var edge = stock.GetEdge(id);
            var start = edge.StartVertex == mouth;
            if (!start && edge.EndVertex != mouth)
                return null;
            var near = At(id, mouth);
            var far = At(id, Other(id, mouth));
            if (!(Gap(near) < 0))
                return null;
            // The far end may be on the opposite side of the closed spline.
            // Bracket the first crossing on the local run before bisecting it.
            var high = near;
            for (var fraction = 1d / 65536; fraction <= .125; fraction *= 2)
            {
                high = double.Lerp(near, far, fraction);
                if (Gap(high) >= 0)
                    break;
            }
            if (!(Gap(high) >= 0))
                return null;
            for (var i = 0; i < 54; i++)
            {
                var mid = .5 * (near + high);
                if (mid == near || mid == high)
                    break;
                if (Gap(mid) < 0)
                    near = mid;
                else
                    high = mid;
            }
            if (!(Math.Abs(Gap(high)) < reach / 16))
                return null;
            var range = start ? new ParameterInterval(high, far) : new ParameterInterval(far, high);
            var first = Use(blend, id).ParameterCurve;
            var second = Use(other, id).ParameterCurve;
            return new(id, start, range, edge.Curve.Evaluate(high), first.Evaluate(high), second.Evaluate(high));

            double Gap(double t) => edge.Curve.Evaluate(t).OffsetFrom(origin).Dot(across) - along;
        }

        private bool BindCut(RimCut cut, BrepVertexId vertex)
        {
            var edge = stock.GetEdge(cut.Edge);
            foreach (var use in stock.GetRadialEdgeUses(cut.Edge))
            {
                var trim = Use(use.Face, cut.Edge).ParameterCurve;
                if (BrepCurveGeometry.ReadExactAffineSpline(trim, cut.Kept) is not { } held)
                    return false;
                _trims.Add((use.Face, cut.Edge), held);
            }
            _changed.Add(cut.Edge);
            _edges[cut.Edge.Index] = edge with
            {
                Interval = cut.Kept,
                StartVertex = cut.Start ? vertex : edge.StartVertex,
                EndVertex = cut.Start ? edge.EndVertex : vertex,
            };
            return true;
        }

        private bool ReadArc(BSplineSurface form, RimCut cap, RimCut side, Point3d origin, Vector3d across,
            out BSplineCurve spatial, out BSplineCurve parameters)
        {
            spatial = parameters = null!;
            foreach (var count in new[] { 8, 16, 32, 64 })
            {
                var stations = new BentLoftStation[3 * count + 1];
                stations[0] = new(cap.Point, new(cap.Blend.X, cap.Blend.Y), default);
                stations[^1] = new(side.Point, new(side.Blend.X, side.Blend.Y), default);
                for (var i = 1; i < stations.Length - 1; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var t = (double)i / (stations.Length - 1);
                    var u = double.Lerp(cap.Blend.X, side.Blend.X, t);
                    var v = double.Lerp(cap.Blend.Y, side.Blend.Y, t);
                    for (var step = 0; ; step++)
                    {
                        if (step == 12 || !form.ActiveSurfaceBounds.Contains(new Point2d(u, v)))
                            return false;
                        var (p, du, _) = form.EvaluateWithDerivatives(u, v);
                        var gap = p.OffsetFrom(origin).Dot(across) - along;
                        if (Math.Abs(gap) <= reach / 4096)
                        {
                            stations[i] = new(p, new(u, v), default);
                            break;
                        }
                        u -= gap / du.Dot(across);
                    }
                }
                spatial = FitBentLoftTrace(stations, sample => sample.Spatial);
                parameters = FitBentLoftTrace(stations, sample => new(sample.First.X, sample.First.Y, 0));
                if (CurveGapQueries.TryBoundLiftGapInDomain(spatial, parameters, form, form.ActiveSurfaceBounds,
                        BentLoftClock, reach / 2, cancellationToken, out var gapBound, usePolynomialPieces: true) &&
                    gapBound <= reach / 2)
                    return true;
            }
            return false;
        }

        internal Brep? Close(BrepFaceId wall)
        {
            // Extend the floor edge on the displaced wall's own spline so the
            // two new end rulings can bound the wider floor.
            var front = stock.GetLoop(stock.GetFace(wall).Loops[0]).Edges.ToArray().Single(use =>
                stock.GetEdge(use.Edge) is { StartVertex: { } a, EndVertex: { } b } && _feet.ContainsKey(a) && _feet.ContainsKey(b));
            var original = stock.GetEdge(front.Edge);
            var first = original.StartVertex!.Value;
            var last = original.EndVertex!.Value;
            var floor = stock.GetRadialEdgeUses(front.Edge).ToArray().Single(use => use.Face != wall).Face;
            if (stock.GetFace(floor).Plane is not { } floorPlane)
                return null;
            var v = front.ParameterCurve.Evaluate(original.Interval.Midpoint).Y;
            var range = new ParameterInterval(_feet[first], _feet[last]);
            if (!(range.Length > 0))
                return null;
            var section = stock.GetFace(wall).NurbsForm.CreateIsoCurveAtV(v, range);
            _trims.Add((wall, front.Edge), RailTrim(range, v, range));
            _changed.Add(front.Edge);
            _edges[front.Edge.Index] = new(section, range, _outside[first], _outside[last]) { Tolerance = reach };

            var selected = new Dictionary<BrepEdgeId, BrepEdgeId>();
            foreach (var rail in rails)
            {
                var originalRail = stock.GetEdge(rail.Edge);
                var a = originalRail.StartVertex!.Value;
                var b = originalRail.EndVertex!.Value;
                var inner = _innerRails.GetValueOrDefault(rail.Edge) ?? Line(a, b);
                var outer = _outerRails.GetValueOrDefault(rail.Edge) ?? Line(_outside[a], _outside[b]);
                _edges[rail.Edge.Index] = new(inner, BentLoftClock, a, b) { Tolerance = reach };
                selected.Add(rail.Edge, new(_edges.Count));
                _edges.Add(new(outer, BentLoftClock, _outside[a], _outside[b]) { Tolerance = reach });
                _changed.Add(rail.Edge);
            }

            for (var i = 0; i < stock._edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                var edge = stock.GetEdge(id);
                if (_changed.Contains(id) || edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                    !_outside.ContainsKey(a) && !_outside.ContainsKey(b))
                    continue;
                if (stock.GetRadialEdgeUses(id).ToArray().Any(use => stock.GetFace(use.Face).Plane is null))
                    return null;
                _changed.Add(id);
                _edges[i] = new(Line(a, b), BentLoftClock, a, b) { Tolerance = reach };
            }

            var faces = new List<BrepFace>(stock._faces);
            var loops = new List<BrepLoop>(stock._loops);
            var shell = stock._shells.Single(item => stock._regions[item.Region.Index].IsExterior);
            var outward = shell.Faces.ToArray().ToList();
            var walls = new OpenSheetWalls(_vertices, _edges, loops, faces, outward, reach);
            foreach (var rail in rails)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var inner = Use(rail.Inside, rail.Edge);
                var reverse = outward.Single(side => side.Face == rail.Inside).IsReversed;
                walls.Add(inner, selected[rail.Edge], reverse);
            }

            for (var i = 0; i < stock._faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = new BrepFaceId(i);
                var patch = stock.GetFace(face);
                var loop = patch.Loops[0];
                var boundary = new List<BrepEdgeUse>();
                foreach (var use in stock.GetLoop(loop).Edges)
                {
                    if (!_changed.Contains(use.Edge))
                    {
                        boundary.Add(use);
                        continue;
                    }
                    var id = selected.TryGetValue(use.Edge, out var outer) &&
                        rails.Any(rail => rail.Edge == use.Edge && rail.Outside == face) ? outer : use.Edge;
                    if (!_trims.TryGetValue((face, use.Edge), out var trim))
                    {
                        if (patch.Plane is not { } plane)
                            return null;
                        trim = OnPlane(plane, id);
                    }
                    if (face == floor && id == front.Edge)
                    {
                        AddConnector(use.IsReversed ? last : first, reverse: false);
                        boundary.Add(new(id, use.IsReversed, trim));
                        AddConnector(use.IsReversed ? first : last, reverse: true);
                    }
                    else
                        boundary.Add(new(id, use.IsReversed, trim));
                }
                loops[loop.Index] = new(boundary.ToArray());

                void AddConnector(BrepVertexId inner, bool reverse)
                {
                    var connector = walls.Connector(inner, _outside[inner]);
                    boundary.Add(new(connector, reverse, OnPlane(floorPlane, connector)));
                }
            }

            var oldFloor = stock.GetFace(floor);
            var domain = oldFloor.Surface.ActiveSurfaceBounds;
            foreach (var point in section.ControlPoints)
                domain = domain.Include(floorPlane.GetParameters(point));
            faces[floor.Index] = new BrepFace(floorPlane, domain.Expand(reach), oldFloor.Loops.ToArray(),
                oldFloor.FirstSideIsReversed).WithTolerance(oldFloor.Tolerance);
            var sides = outward.ToArray();
            var result = new Brep([.. _vertices], [.. _edges], [.. loops], [.. faces],
                [new(new(0), sides), new(new(1), Array.ConvertAll(sides, side => side with { IsReversed = !side.IsReversed }))],
                [new(true, [new(0)]), new(false, [new(1)])], reach);
            return result.IsManifoldSolid && result.CheckTopology(cancellationToken).Length == 0 ? result : null;
        }

        private BSplineCurve OnPlane(PlanarSurface3d plane, BrepEdgeId id)
        {
            var edge = _edges[id.Index];
            var spline = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) ??
                throw new NotSupportedException("The notch rail requires a spline in its edge parameter.");
            var controls = spline.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
            {
                var uv = plane.GetParameters(controls[i]);
                if (plane.Evaluate(uv.X, uv.Y).OffsetFrom(controls[i]).Length > reach)
                    throw new ArithmeticException("The new notch rail missed its plane.");
                controls[i] = new(uv.X, uv.Y, 0);
            }
            return new(spline.Degree, controls, spline.Knots, spline.Weights);
        }

        private BrepVertexId Add(BrepVertexId old, Point3d inner, Point3d outer)
        {
            var id = new BrepVertexId(_vertices.Count);
            _vertices[old.Index] = new(inner) { Tolerance = Math.Max(reach, stock.GetVertex(old).Tolerance) };
            _vertices.Add(new(outer) { Tolerance = _vertices[old.Index].Tolerance });
            _outside.Add(old, id);
            return id;
        }

        private BSplineCurve Line(BrepVertexId first, BrepVertexId last) =>
            new LineSegment3d(_vertices[first.Index].Point, _vertices[last.Index].Point).ToBSplineCurve();

        private BrepVertexId Common(BrepEdgeId a, BrepEdgeId b)
        {
            var edge = stock.GetEdge(a);
            var other = stock.GetEdge(b);
            if (edge.StartVertex is { } start && (other.StartVertex == start || other.EndVertex == start))
                return start;
            if (edge.EndVertex is { } end && (other.StartVertex == end || other.EndVertex == end))
                return end;
            throw new InvalidOperationException("The notch selection is disconnected.");
        }

        private BrepVertexId Other(BrepEdgeId id, BrepVertexId vertex)
        {
            var edge = stock.GetEdge(id);
            return (edge.StartVertex == vertex ? edge.EndVertex : edge.StartVertex)!.Value;
        }

        private double At(BrepEdgeId id, BrepVertexId vertex)
        {
            var edge = stock.GetEdge(id);
            return edge.StartVertex == vertex ? edge.Interval.Min : edge.Interval.Max;
        }

        private Point3d Point(BrepVertexId id) => stock.GetVertex(id).Point;

        private BrepEdgeUse Use(BrepFaceId face, BrepEdgeId edge) =>
            stock.GetLoop(stock.GetFace(face).Loops[0]).Edges.ToArray().Single(use => use.Edge == edge);
    }
}
