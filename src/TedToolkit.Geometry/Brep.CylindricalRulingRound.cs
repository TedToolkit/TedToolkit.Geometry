// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts end-face continuation from blend/fillet_geom/p5.rs and the fin roots in solidcore-ops/tests/tangent_rollover.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool IsCylinderRulingRound(BrepBlendEdgeOffsets offsets, double tolerance)
    {
        if (!TryReadRolloverLine(GetEdge(offsets.Edge), out var start, out var end, out var direction))
            return false;
        var a = GetFace(offsets.FirstFace);
        var b = GetFace(offsets.SecondFace);
        var cylinder = ReadSeamCylinder(a) ?? ReadSeamCylinder(b);
        var plane = ReadJoinPlane(a) ?? ReadJoinPlane(b);
        return cylinder is not null && plane is not null &&
            direction.Cross(cylinder.Frame.ZAxis).Length * end.OffsetFrom(start).Length <= tolerance / 8;
    }

    private static bool TryCreateCylindricalRulingRoundSheet(RebuiltRoundRails rails, double tolerance,
        [NotNullWhen(true)] out Brep? sheet)
    {
        sheet = null;
        var center = rails.Centerline;
        var range = new ParameterInterval(center.DomainStart, center.DomainEnd);
        var origin = center.Evaluate(range.Min);
        var shift = center.Evaluate(range.Max, SplineKnotSide.Left).OffsetFrom(origin);
        var first = rails.FirstRail.Evaluate(range.Min);
        var last = rails.SecondRail.Evaluate(range.Min);
        var radial = first.OffsetFrom(origin);
        if (!shift.TryNormalizeDirection(out var axis) || !radial.TryNormalizeDirection(out var x) ||
            !Frame3d.TryReadOrthonormalAxes(origin, x, axis.Cross(x), out var frame) ||
            !ExactRoundBuilder.TryReadRoundSkinSection(origin, first, last, out var section))
            return false;

        var surface = new BSplineSurface(1, section.Degree,
            [.. section.ControlPoints, .. section.ControlPoints.ToArray().Select(point => point.Along(shift, 1))],
            [range.Min, range.Min, range.Max, range.Max], section.Knots, [.. section.Weights, .. section.Weights]);
        if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(frame, radial.Length)) ||
            !surface.CreateIsoCurveAtV(surface.DomainV.Start).FitsAlignedCurve(rails.FirstRail, tolerance / 4) ||
            !surface.CreateIsoCurveAtV(surface.DomainV.End).FitsAlignedCurve(rails.SecondRail, tolerance / 4))
            return false;
        sheet = BrepPrimitives.CreateRoundEnvelopeSheet(surface, new CylinderFaceLabel(frame, radial.Length));
        return true;
    }

    private sealed record CylinderCapContinuation(BrepFaceId Wall, FaceCutGuide Cut, Point3d Contact);

    private CylinderCapContinuation? ReadCylinderCapContinuation(BrepEdgeId guide, BrepVertexId corner, RollSkin skin,
        Point3d contact, bool firstRail, double tolerance)
    {
        var wall = firstRail ? skin.Contacts.First.Face : skin.Contacts.Second.Face;
        var face = GetFace(wall);
        if (ReadSeamCylinder(face) is null || !TryReadSeamBandChart(face, out var chart, out var swapped) ||
            ReadRolloverOccurrence(wall, guide) is not { } use)
            return null;
        var edge = GetEdge(guide);
        var start = edge.StartVertex == corner;
        var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        var root = trim.Evaluate(start ? trim.DomainStart : trim.DomainEnd, start ? SplineKnotSide.Right : SplineKnotSide.Left);
        var rail = (firstRail ? skin.Rails.FirstParameters : skin.Rails.SecondParameters).EmbeddedCurve;
        var end = rail.Evaluate(start ? rail.DomainStart : rail.DomainEnd, start ? SplineKnotSide.Right : SplineKnotSide.Left);
        var a = swapped ? root.Y : root.X;
        var b = swapped ? end.Y : end.X;
        var station = swapped ? end.X : end.Y;
        var domain = chart.ActiveSurfaceBounds;
        var range = new ParameterInterval(Math.Min(a, b), Math.Max(a, b));
        var resolution = FaceUvRegion.ReadResolution(domain);
        if (range.Length <= resolution || range.Length > domain.Width / 2 ||
            !domain.U.Contains(range.Min) || !domain.U.Contains(range.Max) || !domain.V.Contains(station) ||
            Math.Abs((swapped ? root.X : root.Y) - station) > resolution ||
            chart.Evaluate(a, station).OffsetFrom(GetVertex(corner).Point).Length > tolerance ||
            chart.Evaluate(b, station).OffsetFrom(contact).Length > tolerance)
            return null;
        var arc = chart.CreateIsoCurveAtV(station, range);
        var uv = new LineSegment3d(swapped ? new(station, range.Min, 0) : new(range.Min, station, 0),
            swapped ? new(station, range.Max, 0) : new(range.Max, station, 0)).ToBSplineCurve().Reparameterize(range);
        return new(wall, new(arc, new CurveOnSurface(face.Surface, uv)), contact);
    }
}
