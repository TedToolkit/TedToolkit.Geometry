// Adapts SolidCore's ring fillet topology and seam continuation in blend/fillet_removal/ring.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct RingRail(BrepEdgeUse Use, BrepFaceId Face, BrepVertexId Vertex);
    private readonly record struct RingSide(BrepFace Face, BrepEdgeUse Rim, BrepEdgeId? Seam);
    private sealed record RingSideEdit(BrepFace Face, Dictionary<BrepLoopId, BrepTrim[]> Loops,
        BrepEdgeId? Seam, BrepEdge ContinuedSeam);

    private static bool TryRemoveRingRound(Brep body, BrepFaceId selected, BrepFace round, double tolerance,
        [NotNullWhen(true)] out Brep? sharpened, out BrepEdgeId sharpEdge)
    {
        sharpened = null;
        sharpEdge = default;
        var uses = new List<BrepEdgeUse>(4);
        foreach (var id in round.Loops)
        {
            var loop = body.GetLoop(id);
            if (loop.TrimCount != loop.Edges.Length || loop.TrimCount == 0)
                return false;
            uses.AddRange(loop.Edges);
        }
        if (uses.Count is not (2 or 4))
            return false;
        var rails = new List<RingRail>(2);
        BrepEdgeId? seam = null;
        foreach (var group in uses.GroupBy(use => use.Edge))
        {
            var edge = body.GetEdge(group.Key);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            if (start == end)
            {
                if (group.Count() != 1 || FindRoundNeighbor(body, selected, group.Key) is not { } face)
                    return false;
                rails.Add(new(group.Single(), face, start));
            }
            else
            {
                if (seam.HasValue || group.Count() != 2 || group.First().IsReversed == group.Last().IsReversed)
                    return false;
                seam = group.Key;
            }
        }
        if (rails.Count != 2 || rails[0].Face == rails[1].Face || rails[0].Vertex == rails[1].Vertex)
            return false;
        if (seam is { } joining && !JoinsRails(body.GetEdge(joining), rails[0].Vertex, rails[1].Vertex))
            return false;
        var sides = new RingSide[2];
        for (var i = 0; i < sides.Length; i++)
            if (!TryReadRingSide(body, round, rails[i], seam, tolerance, out sides[i]))
                return false;
        var edits = new RingSideEdit[2];
        if (!TryPrepareCircularRing(body, rails, sides, tolerance, edits, out var sharp) &&
            !TryPrepareExtrudedRing(body, rails, sides, tolerance, edits, out sharp))
            return false;
        var point = sharp.Curve.Evaluate(sharp.Interval.Min);
        var result = AssembleRingRemoval(body, selected, rails[0], rails[1], seam, sharp, point, edits);
        if (!result.IsManifoldSolid)
            return false;
        sharpened = result;
        sharpEdge = new(0);
        return true;
    }

    private static bool TryPrepareCircularRing(Brep body, List<RingRail> rails, RingSide[] sides, double tolerance,
        RingSideEdit[] edits, out BrepEdge sharp)
    {
        sharp = default;
        if (!TryReadRingSupport(sides[0].Face, out var firstSupport) ||
            !TryReadRingSupport(sides[1].Face, out var lastSupport) ||
            !TryReadCommonAxis(firstSupport, lastSupport, tolerance, out var axis))
            return false;
        var first = body.GetVertex(rails[0].Vertex).Point;
        var last = body.GetVertex(rails[1].Vertex).Point;
        var firstStation = ToMeridian(axis, first);
        var lastStation = ToMeridian(axis, last);
        var hint = firstStation.Midpoint(lastStation);
        if (!TryReadCircularStation(firstSupport.MeridianAbout(axis), lastSupport.MeridianAbout(axis), hint,
                tolerance, out var station))
            return false;
        var radial = first.OffsetFrom(axis.Origin.Along(axis.Direction, firstStation.Y));
        var center = axis.Origin.Along(axis.Direction, station.Y);
        if (!Frame3d.TryCreateFromStep(center, axis.Direction, radial, out var frame))
            return false;
        var firstEdge = body.GetEdge(rails[0].Use.Edge);
        var firstQuarter = firstEdge.Curve.Evaluate(firstEdge.Interval.Evaluate(.25));
        if (firstQuarter.OffsetFrom(center).Dot(frame.YAxis) < 0 &&
            !Frame3d.TryCreate(center, frame.XAxis, frame.YAxis.Scale(-1), out frame))
            return false;
        var circle = new Circle3d(frame, station.X);
        var curve = circle.ToBSplineCurve().Reparameterize(new(0, 1));
        var point = curve.ControlPoints[0];
        sharp = new(curve, new(0, 1), rails[0].Vertex, rails[0].Vertex) { CurveLabel = circle };
        for (var i = 0; i < rails.Count; i++)
        {
            var support = i == 0 ? firstSupport : lastSupport;
            if (!TryPrepareCircularRingSide(body, rails[i], sides[i], support.Kind, axis, sharp, point, tolerance, out var edit))
                return false;
            edits[i] = edit;
        }
        return true;
    }

    private static bool TryPrepareCircularRingSide(Brep body, RingRail rail, RingSide side, BlendSupportKind kind, Line3d axis,
        BrepEdge sharp, Point3d point, double tolerance, [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var railEdge = body.GetEdge(rail.Use.Edge);
        var oldPoint = body.GetVertex(rail.Vertex).Point;
        var station = ToMeridian(axis, oldPoint);
        var target = ToMeridian(axis, point);
        if (!(station.X > tolerance) || target.OffsetFrom(station).Length <= tolerance)
            return false;
        var vertexRadial = oldPoint.OffsetFrom(axis.Origin.Along(axis.Direction, station.Y));
        var pointRadial = point.OffsetFrom(axis.Origin.Along(axis.Direction, target.Y));
        if (vertexRadial.Dot(pointRadial) <= 0 ||
            vertexRadial.Cross(pointRadial).Length > tolerance * Math.Max(vertexRadial.Length, pointRadial.Length))
            return false;

        var reversed = railEdge.Curve.Evaluate(railEdge.Interval.Evaluate(.25))
            .OffsetFrom(axis.Origin.Along(axis.Direction, station.Y)).Dot(((Circle3d)sharp.CurveLabel!).Frame.YAxis) < 0;
        foreach (var fraction in RingSamples)
        {
            var onRail = railEdge.Curve.Evaluate(railEdge.Interval.Evaluate(fraction));
            if (ToMeridian(axis, onRail).OffsetFrom(station).Length > tolerance)
                return false;
        }
        return kind == BlendSupportKind.Plane
            ? !side.Seam.HasValue && TryMakePlanarRingSide(body, side.Face, rail, sharp, reversed, tolerance, out edit)
            : TryMakeRevolvedRingSide(body, side, rail, sharp, point, reversed, tolerance, out edit);
    }

    private static bool TryReadRingSide(Brep body, BrepFace round, RingRail rail, BrepEdgeId? ringSeam, double tolerance,
        out RingSide side)
    {
        side = default;
        var face = body.GetFace(rail.Face);
        var rim = default(BrepEdgeUse);
        var rimCount = 0;
        foreach (var id in face.Loops)
        {
            var loop = body.GetLoop(id);
            if (loop.Vertex == rail.Vertex)
                return false;
            foreach (var use in loop.Edges)
                if (use.Edge == rail.Use.Edge)
                {
                    rim = use;
                    rimCount++;
                }
        }
        if (rimCount != 1)
            return false;
        foreach (var fraction in RingSamples)
            if (!AreRingTrimsTangent(round.Surface, rail.Use.ParameterCurve, face.Surface, rim.ParameterCurve, fraction, tolerance))
                return false;
        BrepEdgeId? seam = null;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = body.Edges[i];
            if (id == rail.Use.Edge || id == ringSeam || edge.StartVertex != rail.Vertex && edge.EndVertex != rail.Vertex)
                continue;
            if (seam.HasValue || edge.StartVertex is null || edge.EndVertex is null || edge.StartVertex == edge.EndVertex ||
                CountRingSeamUses(body, rail.Face, id) != 2)
                return false;
            seam = id;
        }
        side = new(face, rim, seam);
        return true;
    }

    private static bool TryReadRingSupport(BrepFace face, out RevolvedSupport support)
    {
        support = face.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => new(BlendSupportKind.Cylinder, cylinder.Frame.Origin, cylinder.Frame.ZAxis, cylinder.Radius),
            ConeFaceLabel cone => new(BlendSupportKind.Cone, cone.Frame.Origin, cone.Frame.ZAxis, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereFaceLabel sphere => new(BlendSupportKind.Sphere, sphere.Frame.Origin, default, sphere.Radius),
            TorusFaceLabel torus => new(BlendSupportKind.Torus, torus.Frame.Origin, torus.Frame.ZAxis, torus.MajorRadius, torus.MinorRadius),
            _ when AffineSurfaceChart.TryCreate(face.Surface, out var plane) => new(BlendSupportKind.Plane, plane.Frame.Origin, plane.Frame.ZAxis, 0),
            _ => default,
        };
        return support.Kind != BlendSupportKind.Free;
    }

    private static Point3d ToMeridian(Line3d axis, Point3d point)
    {
        var offset = point.OffsetFrom(axis.Origin);
        var height = offset.Dot(axis.Direction);
        return new(offset.Subtract(axis.Direction.Scale(height)).Length, height, 0);
    }

    private static bool JoinsRails(BrepEdge edge, BrepVertexId first, BrepVertexId last) =>
        (edge.StartVertex == first && edge.EndVertex == last) || (edge.StartVertex == last && edge.EndVertex == first);

    private static int CountRingSeamUses(Brep body, BrepFaceId side, BrepEdgeId seam)
    {
        var count = 0;
        foreach (var loop in body.GetFace(side).Loops)
        foreach (var use in body.GetLoop(loop).Edges)
            if (use.Edge == seam)
                count++;
        return count;
    }

    private static ReadOnlySpan<double> RingSamples => [0d, .13, .26, .41, .57, .71, .87, 1d];

    private static Point3d AtFraction(ICurve3d curve, double fraction) =>
        curve.Evaluate(new ParameterInterval(curve.DomainStart, curve.DomainEnd).Evaluate(fraction));

    private static bool AreRingTrimsTangent(BSplineSurface round, ICurve3d roundTrim, BSplineSurface side, ICurve3d sideTrim,
        double fraction, double tolerance)
    {
        var a = AtFraction(roundTrim, fraction);
        var b = AtFraction(sideTrim, fraction);
        var (p, u, v) = round.EvaluateWithDerivatives(round.ActiveSurfaceBounds.U.Clamp(a.X), round.ActiveSurfaceBounds.V.Clamp(a.Y));
        var (q, s, t) = side.EvaluateWithDerivatives(side.ActiveSurfaceBounds.U.Clamp(b.X), side.ActiveSurfaceBounds.V.Clamp(b.Y));
        return p.OffsetFrom(q).Length <= tolerance && u.Cross(v).TryNormalizeDirection(out var normal) &&
            s.Cross(t).TryNormalizeDirection(out var other) && Math.Abs(normal.Dot(other)) >= Math.Cos(Math.PI / 90);
    }
}
