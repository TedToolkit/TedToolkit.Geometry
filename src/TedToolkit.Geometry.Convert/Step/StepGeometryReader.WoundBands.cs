// Adapts wound_band_seam, meets, and join_by_seam in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static bool IsWoundRim(IBrepFaceLabel label, FaceBoundaryUse[] rim, StepFaceTopology topology, double tolerance)
    {
        var spatial = Array.ConvertAll(rim, use => topology.Modeled[use.Edge] with { IsReversed = use.IsReversed });
        return SurfaceBoundaryExtent.TryMeasure(label, [spatial], tolerance, out var domain) &&
            domain.Width > SurfaceSplineForm.MaximumSingleTurn;
    }

    private void PlanWoundCuts(PreparedStepFace face, StepFaceTopology topology, List<StepBandHit> cuts)
    {
        if (face.Surface is not (CylinderSurface3d or ConeSurface3d) || face.Bounds.Edges.Count == 0)
            return;
        var label = AnalyticLabel(face.Id, face.Surface);
        var tolerance = GetFaceTolerance(face.Id);
        if (face.Seam is not StepBandSeam { IsWound: true })
        {
            var uses = ToParameterUses(face.Bounds.Edges);
            if (face.Seam is not null || !SurfaceBoundaryExtent.TryMeasure(label, SpatialFaceUses(uses, topology), tolerance, out var domain) ||
                domain.Width <= SurfaceSplineForm.MaximumSingleTurn)
                return;
        }
        // Plan on the original edge table so a neighboring face can expand the same occurrences.
        foreach (var id in face.Bounds.Edges.SelectMany(boundary => boundary).Select(use => use.Edge).Distinct())
        {
            foreach (var t in SurfaceParameterCurves.PlanWoundSplits(label, topology.Modeled[id], tolerance))
                cuts.Add(new(id, t));
        }
    }

    private static StepBandSeam PrepareWoundBand(ulong id, StepFaceBounds bounds, Frame3d frame, int lowerLoop, int upperLoop,
        StepFaceTopology topology, double tolerance)
    {
        var loops = new WoundRulingLoop[bounds.Edges.Count];
        for (var i = 0; i < loops.Length; i++)
        {
            var uses = bounds.Edges[i];
            var offsets = new int[uses.Length + 1];
            var pieces = new List<WoundRulingPiece>();
            var buffer = new List<AngularPiece>();
            for (var j = 0; j < uses.Length; j++)
            {
                var use = uses[j];
                offsets[j] = pieces.Count;
                buffer.Clear();
                ReadAngularPieces(topology.Modeled[use.Edge], use.IsReversed, frame, tolerance, buffer, keepGeometry: true);
                pieces.AddRange(buffer.Select(piece => new WoundRulingPiece(use.Edge, piece)));
            }
            offsets[^1] = pieces.Count;
            loops[i] = new(uses, offsets, [.. pieces]);
        }

        foreach (var from in new[] { lowerLoop, upperLoop })
        {
            var onto = from == lowerLoop ? upperLoop : lowerLoop;
            var direction = from == lowerLoop ? 1 : -1;
            var rim = loops[from];
            for (var i = 0; i < Math.Min(100, rim.Uses.Length); i++)
            {
                var after = rim.Offsets[i];
                var before = after == 0 ? rim.Pieces.Length - 1 : after - 1;
                if (rim.Pieces[before].Angular.Direction != direction || rim.Pieces[after].Angular.Direction != direction)
                    continue;
                var startUse = rim.Uses[i];
                var source = topology.Modeled[startUse.Edge];
                var start = new StepBandHit(startUse.Edge, startUse.IsReversed ? source.Interval.Max : source.Interval.Min);
                var vertex = Read(topology.Vertex(topology.StartVertex(startUse)).Point);
                var local = frame.ToLocal(vertex);
                var angle = Math.Atan2(local.Y, local.X);
                if (TryFindWoundRuling(bounds.Vertices, loops, from, onto, before, after, frame, angle, local.Z, direction,
                        tolerance, topology, out var end))
                    return direction > 0 ? new(lowerLoop, upperLoop, start, end, SurfaceParameterAxis.U, IsWound: true) :
                        new(lowerLoop, upperLoop, end, start, SurfaceParameterAxis.U, IsWound: true);
            }
        }
        throw new StepGeometryException(id, "No ruling from a vertex of the wound band reaches the other rim before any obstruction.");
    }

    private static bool TryFindWoundRuling(List<StepVertex> points, WoundRulingLoop[] loops, int from, int onto, int before,
        int after, Frame3d frame, double angle, double height, int direction, double tolerance, StepFaceTopology topology,
        out StepBandHit hit)
    {
        hit = default;
        var obstruction = double.PositiveInfinity;
        foreach (var point in points)
        {
            Span<Point3d> control = [point.Point];
            var distance = direction * (frame.ToLocal(point.Point).Z - height);
            if (distance > -tolerance && (!TryReadAngularHull(control, frame, tolerance, out var arc, out var pad) ||
                    ReachesAngle(PadArc(arc, pad), angle)))
                obstruction = Math.Min(obstruction, Math.Max(0, distance));
        }

        var nearest = double.PositiveInfinity;
        var contact = -1;
        var touch = default(WoundRulingContact);
        var neighbors = new List<(int Piece, double Distance)>();
        for (var i = 0; i < loops.Length; i++)
        {
            var pieces = loops[i].Pieces;
            for (var j = 0; j < pieces.Length; j++)
            {
                if (i == from && (j == before || j == after))
                    continue;
                var piece = pieces[j];
                var meets = MeetWoundRuling(piece.Angular, frame, angle, height, direction, tolerance);
                if (meets is not { } result)
                    continue;
                if (i == onto && result.Crossing && result.Distance > 0)
                {
                    if (result.Distance < nearest)
                    {
                        nearest = result.Distance;
                        contact = j;
                        touch = result;
                    }
                }
                else if (i == onto && !result.Crossing)
                    neighbors.Add((j, result.Distance));
                else if (result.Distance > -tolerance)
                    obstruction = Math.Min(obstruction, Math.Max(0, result.Distance));
            }
        }
        if (contact < 0 || !(nearest > tolerance))
            return false;
        var target = loops[onto].Pieces;
        var crossing = target[contact];
        foreach (var (piece, distance) in neighbors)
        {
            var apart = Math.Abs(contact - piece);
            var continues = crossing.Angular.Direction != 0 && crossing.Angular.Direction == target[piece].Angular.Direction &&
                (apart == 1 || apart == target.Length - 1);
            // A monotone piece next to the hit may come within the angular pad without adding
            // another intersection. It only obstructs the ruling when it reaches back along it.
            if (!continues || distance <= nearest - tolerance)
                obstruction = Math.Min(obstruction, distance);
        }
        if (obstruction <= nearest + tolerance)
            return false;

        var edge = topology.Modeled[crossing.Edge];
        var parameter = edge.Curve is BSplineCurve ? touch.Parameter : ProjectTrimPoint(edge.Curve, touch.Point, tolerance, edge.Interval);
        if (parameter is not { } t || !edge.Interval.Contains(t))
            return false;
        var start = edge.Curve.Evaluate(edge.Interval.Min);
        var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        if (touch.Point.OffsetFrom(start).Length <= tolerance)
            t = edge.Interval.Min;
        else if (touch.Point.OffsetFrom(end).Length <= tolerance)
            t = edge.Interval.Max;
        hit = new(crossing.Edge, t);
        return true;
    }

    private static WoundRulingContact? MeetWoundRuling(AngularPiece piece, Frame3d frame, double angle, double height,
        int direction, double tolerance)
    {
        if (!ReachesAngle(PadArc(piece.Arc, piece.Padding), angle))
            return null;
        if (piece.Geometry is not { } curve)
            return new(0);
        var hull = curve;
        if (piece.Direction != 0)
        {
            var center = piece.Arc.Midpoint;
            var target = center + AngleDifference(angle, center);
            var a = AngleAt(curve.DomainStart);
            var b = AngleAt(curve.DomainEnd);
            const double roundoff = 2e-14;
            if (target >= Math.Min(a, b) - roundoff && target <= Math.Max(a, b) + roundoff)
            {
                var t = FindRoot(target);
                var point = curve.Evaluate(t);
                return new(direction * (frame.ToLocal(point).Z - height), t, point, Crossing: true);
            }

            var useStart = Math.Abs(a - target) < Math.Abs(b - target);
            var near = useStart ? a : b;
            var far = useStart ? b : a;
            var limit = target + Math.CopySign(piece.Padding, near - target);
            if (limit > Math.Min(near, far) && limit < Math.Max(near, far))
            {
                var t = FindRoot(limit);
                if (curve.DomainStart < t && t < curve.DomainEnd)
                    hull = useStart ? curve.Split(t).Left : curve.Split(t).Right;
            }

            double AngleAt(double t)
            {
                var local = frame.ToLocal(curve.Evaluate(t));
                return center + AngleDifference(Math.Atan2(local.Y, local.X), center);
            }

            double FindRoot(double value)
            {
                var low = curve.DomainStart;
                var high = curve.DomainEnd;
                if (Math.Abs(value - a) <= roundoff)
                    return low;
                if (Math.Abs(value - b) <= roundoff)
                    return high;
                for (var i = 0; i < 56; i++)
                {
                    var middle = low * .5 + high * .5;
                    if (middle == low || middle == high)
                        break;
                    if ((AngleAt(middle) < value) == (a < b))
                        low = middle;
                    else
                        high = middle;
                }
                return low * .5 + high * .5;
            }
        }

        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var control in hull.ControlPoints)
        {
            var distance = direction * (frame.ToLocal(control).Z - height);
            min = Math.Min(min, distance);
            max = Math.Max(max, distance);
        }
        return max > -tolerance ? new(Math.Max(0, min)) : null;
    }

    private static bool ReachesAngle(ParameterInterval arc, double angle) =>
        PeriodicParameterMath.PositiveRemainder(angle - arc.Min, Math.Tau) <= arc.Length;

    private static FaceRecord AppendWoundBand(ulong id, ISurface3d surface, StepFaceBounds bounds, StepBandSeam band,
        int lowerVertex, int upperVertex, bool reversed, StepFaceTopology topology, List<LoopRecord> loops, double tolerance)
    {
        var label = AnalyticLabel(id, surface);
        var frame = AxialFrame(surface)!.Value;
        var low = frame.ToLocal(Read(topology.Vertex(lowerVertex).Point));
        var high = frame.ToLocal(Read(topology.Vertex(upperVertex).Point));
        var radial = frame.XAxis.Scale(low.X).Add(frame.YAxis.Scale(low.Y));
        if (!(low.Z < high.Z) || !radial.TryNormalizeDirection(out var direction))
            throw new StepGeometryException(id, "The wound band has a degenerate ruling.");
        var slope = label is ConeFaceLabel cone ? Math.Tan(cone.HalfAngleRadians) : 0;
        var radius = label is ConeFaceLabel conical ? conical.RadiusAtOrigin : ((CylinderFaceLabel)label).Radius;
        var first = frame.Origin.Along(frame.ZAxis, low.Z).Along(direction, radius + slope * low.Z);
        var last = frame.Origin.Along(frame.ZAxis, high.Z).Along(direction, radius + slope * high.Z);
        var line = new LineSegment3d(first, last).ToBSplineCurve().Reparameterize(new(low.Z, high.Z));
        topology.SetVertexReach(lowerVertex, first, tolerance);
        topology.SetVertexReach(upperVertex, last, tolerance);
        var seam = topology.AddSeam(line, lowerVertex, upperVertex);
        var lower = RotateToVertex(id, bounds.Edges[band.LowerLoop], lowerVertex, topology);
        var upper = RotateToVertex(id, bounds.Edges[band.UpperLoop], upperVertex, topology);
        FaceBoundaryUse[] rim = [.. lower, new(seam, false), .. upper, new(seam, true)];
        List<FaceBoundaryUse[]> boundaries = [rim, .. bounds.Edges.Where((_, i) => i != band.LowerLoop && i != band.UpperLoop)];
        var uses = ToParameterUses(boundaries);
        if (!SurfaceBoundaryExtent.TryMeasure(label, SpatialFaceUses(uses, topology), tolerance, out var domain))
            throw new StepGeometryException(id, "The wound band has no usable analytic extent.");
        return AppendWoundFace(id, label, domain, uses, bounds.Vertices, reversed, topology, loops, tolerance);
    }

    private static FaceRecord AppendWoundFace(ulong id, IBrepFaceLabel label, Bounds2d domain, ParameterLoopUse[][] uses,
        List<StepVertex> vertices, bool reversed, StepFaceTopology topology, List<LoopRecord> loops, double tolerance)
    {
        SurfaceSplineForm form;
        try
        {
            // A real turn boundary can lie within the file tolerance of a quarter line.
            // Keep that small extension on the form so the fitted trim remains evaluable.
            form = SurfaceSplineForm.CreateWound(label, domain, tolerance: 0);
        }
        catch (ArgumentException error)
        {
            throw new StepGeometryException(id, "The winding boundary has no usable multi-turn form.", error);
        }
        if (!BrepConverter.TryRecoverWoundParameterLoops(form, topology.Edges, uses, out var recovered, tolerance))
            throw new StepGeometryException(id, "The wound band cannot be represented in one unwrapped parameter chart.");
        var indices = ImmutableArray.CreateBuilder<int>(recovered.Length + vertices.Count);
        foreach (var loop in recovered)
        {
            indices.Add(loops.Count);
            loops.Add(loop);
        }
        AppendVertexLoops(form.Spline, vertices, tolerance, topology, loops, indices);
        return BrepConverter.CreateAnalyticFace(form, indices.MoveToImmutable(), reversed);
    }

    private sealed record WoundRulingLoop(FaceBoundaryUse[] Uses, int[] Offsets, WoundRulingPiece[] Pieces);
    private readonly record struct WoundRulingPiece(int Edge, AngularPiece Angular);
    private readonly record struct WoundRulingContact(double Distance, double Parameter = 0, Point3d Point = default, bool Crossing = false);
}
