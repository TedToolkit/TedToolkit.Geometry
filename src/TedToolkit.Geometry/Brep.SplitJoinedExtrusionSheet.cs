// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the two oriented sheet slices in solidcore-ops/src/split.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Brep Negative, Brep Positive)? SplitByJoinedExtrusionSheet(Brep sheet, CancellationToken cancellationToken)
    {
        if (!IsManifoldSolid)
            throw new NotSupportedException("A body split requires closed manifold material boundaries.");
        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        var stock = GetBounds(BrepBoundsMode.Loose, tolerance);
        if (!TryReadJoinedSheetProfile(sheet, stock, tolerance, cancellationToken, out var profile))
            throw new NotSupportedException("The slicing sheet must form a bounded monotone extrusion across the body.");

        var contacts = ProtoTopologyManager.IntersectBodyFaces(this, sheet, tolerance, cancellationToken,
            preferRegularRuledSections: true);
        if (!contacts.CoincidentFaces.IsEmpty)
            return null;
        if (contacts.Edges.IsEmpty)
            return contacts.IsolatedVertices.IsEmpty ? (this, this) : null;

        var graph = contacts.Topology;
        var degrees = new Dictionary<ProtoVertexId, int>();
        foreach (var id in contacts.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = graph.GetEdge(id);
            if (edge.Start is not { } start || edge.End is not { } end)
                return null;
            degrees[start] = degrees.GetValueOrDefault(start) + 1;
            degrees[end] = degrees.GetValueOrDefault(end) + 1;
        }
        if (degrees.Values.Any(degree => degree != 2))
            return null;

        var (body, tool) = graph.ImprintFaceSections(this, sheet, contacts.Edges.AsSpan(), cancellationToken);
        var negative = new List<BrepFaceUse>();
        var positive = new List<BrepFaceUse>();
        foreach (var material in ReadMaterialSides(body.Body))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (material is not { } side ||
                !body.Body.TryGetFaceInteriorPoint(side.Face, out var sample, cancellationToken))
                return null;
            var sign = profile.Classify(sample.Point, tolerance);
            if (sign == 0)
                return null;
            (sign < 0 ? negative : positive).Add(side with { IsReversed = !side.IsReversed });
        }
        if (negative.Count == 0 || positive.Count == 0)
            return null;

        var caps = new List<BrepFaceUse>();
        var incidences = new Dictionary<BrepEdgeId, (int Count, int Balance)>();
        for (var i = 0; i < tool.Body._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(i);
            if (!tool.Body.TryGetFaceInteriorPoint(face, out var sample, cancellationToken))
                return null;
            var location = ClassifyPoint(sample.Point, includeBoundary: false, tolerance: tolerance, bodyTolerance: tolerance);
            if (location.Region is not { } region)
                return null;
            if (GetRegion(region).IsVoid)
                continue;
            caps.Add(new(face, false));
            foreach (var loop in tool.Body.GetFace(face).Loops)
                foreach (var use in tool.Body.GetLoop(loop).Edges)
                {
                    var previous = incidences.GetValueOrDefault(use.Edge);
                    incidences[use.Edge] = (previous.Count + 1, previous.Balance + (use.IsReversed ? -1 : 1));
                }
        }
        if (caps.Count == 0)
            return null;

        var mates = new List<BooleanEdgeMate>();
        foreach (var id in contacts.Edges)
        {
            if (!tool.Edges.TryGetValue((id, true), out var cap) || !body.Edges.TryGetValue((id, false), out var wall) ||
                !incidences.Remove(cap, out var incidence) || incidence.Count != 1)
                return null;
            var a = body.Body.GetEdge(wall);
            var b = tool.Body.GetEdge(cap);
            if (!ReferenceEquals(a.Curve, b.Curve) || a.Interval != b.Interval)
                return null;
            mates.Add(new(wall, cap, false));
        }
        // Kept cutter fragments can meet along their original rulings. Every such edge
        // stays internal to the cap and needs two opposed uses in the held charts.
        if (incidences.Values.Any(incidence => incidence != (2, 0)))
            return null;

        var back = AssembleBooleanBoundary(body.Body, tool.Body, negative.ToArray(), caps.ToArray(), mates, tolerance, cancellationToken);
        var front = AssembleBooleanBoundary(body.Body, tool.Body, positive.ToArray(),
            caps.Select(side => side with { IsReversed = true }).ToArray(), mates, tolerance, cancellationToken);
        return IsClosed(back) && IsClosed(front) ? (back, front) : null;

        bool IsClosed(Brep part) => part.IsManifoldSolid &&
            part.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid;
    }

    private static bool TryReadJoinedSheetProfile(Brep sheet, Bounds3d stock, double tolerance,
        CancellationToken cancellationToken, out JoinedSheetProfile profile)
    {
        profile = default;
        if (sheet._faces.Length is < 2 or > 8 || !sheet.IsOrientedSheet || stock.IsInitial ||
            !stock.Min.IsFinite || !stock.Max.IsFinite)
            return false;

        var patches = new JoinedSheetPatch[sheet._faces.Length];
        for (var i = 0; i < patches.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = sheet._faces[i];
            if (face.Loops is not [var loop] || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                !TryReadJoinedSheetPatch(face.Surface, sheet.GetLoop(loop), tolerance, out patches[i]))
                return false;
        }

        var from = patches[0].First;
        var to = patches[0].OtherEnd;
        var sweepAxis = -1;
        for (var axis = 0; axis < 3; axis++)
            if (SheetCoordinate(from, axis) != SheetCoordinate(to, axis))
            {
                if (sweepAxis >= 0)
                    return false;
                sweepAxis = axis;
            }
        if (sweepAxis < 0)
            return false;
        var sweepFrom = SheetCoordinate(from, sweepAxis);
        var sweepTo = SheetCoordinate(to, sweepAxis);
        var sweepMin = Math.Min(sweepFrom, sweepTo);
        var sweepMax = Math.Max(sweepFrom, sweepTo);
        if (!(SheetCoordinate(stock.Min, sweepAxis) - sweepMin > tolerance &&
              sweepMax - SheetCoordinate(stock.Max, sweepAxis) > tolerance))
            return false;
        foreach (var patch in patches)
        {
            var controls = patch.Surface.ControlPoints;
            for (var j = 0; j < controls.Length; j += 2)
                if (SheetCoordinate(controls[j], sweepAxis) != sweepFrom ||
                    SheetCoordinate(controls[j + 1], sweepAxis) != sweepTo ||
                    SheetCoordinate(controls[j], (sweepAxis + 1) % 3) != SheetCoordinate(controls[j + 1], (sweepAxis + 1) % 3) ||
                    SheetCoordinate(controls[j], (sweepAxis + 2) % 3) != SheetCoordinate(controls[j + 1], (sweepAxis + 2) % 3))
                    return false;
        }

        for (var heightAxis = 0; heightAxis < 3; heightAxis++)
        {
            if (heightAxis == sweepAxis)
                continue;
            var lateralAxis = 3 - sweepAxis - heightAxis;
            var sign = SheetCoordinate(patches[0].Last, heightAxis) > SheetCoordinate(from, heightAxis) ? 1 : -1;
            var spans = new JoinedSheetSpan[patches.Length];
            var valid = true;
            for (var i = 0; i < spans.Length; i++)
            {
                var controls = patches[i].Surface.ControlPoints;
                var heights = new SheetCubic(sign * SheetCoordinate(controls[0], heightAxis), sign * SheetCoordinate(controls[2], heightAxis),
                    sign * SheetCoordinate(controls[4], heightAxis), sign * SheetCoordinate(controls[6], heightAxis));
                var slope = heights.MinimumDerivative;
                if (!(slope > 0 && double.IsFinite(slope)))
                {
                    valid = false;
                    break;
                }
                var lateral = new SheetCubic(SheetCoordinate(controls[0], lateralAxis), SheetCoordinate(controls[2], lateralAxis),
                    SheetCoordinate(controls[4], lateralAxis), SheetCoordinate(controls[6], lateralAxis));
                spans[i] = new(patches[i], heights, lateral, slope);
            }
            if (!valid)
                continue;
            Array.Sort(spans, static (a, b) => a.Height.First.CompareTo(b.Height.First));
            var low = Math.Min(sign * SheetCoordinate(stock.Min, heightAxis), sign * SheetCoordinate(stock.Max, heightAxis));
            var high = Math.Max(sign * SheetCoordinate(stock.Min, heightAxis), sign * SheetCoordinate(stock.Max, heightAxis));
            if (!(low - spans[0].Height.First > tolerance && spans[^1].Height.Last - high > tolerance) ||
                sheet.GetRadialEdgeUses(spans[0].Patch.UMinEdge).Length != 1 ||
                sheet.GetRadialEdgeUses(spans[^1].Patch.UMaxEdge).Length != 1)
                continue;

            for (var i = 1; i < spans.Length && valid; i++)
            {
                var previous = spans[i - 1].Patch;
                var next = spans[i].Patch;
                valid = previous.Last == next.First && previous.UMaxEdge == next.UMinEdge &&
                    sheet.GetRadialEdgeUses(next.UMinEdge).Length == 2 &&
                    sheet.TryBoundEdgeTrimGap(next.UMinEdge, tolerance, out _, cancellationToken);
            }
            if (!valid)
                continue;

            // The picked chart and its neighbours all increase height in U and follow
            // the same sweep in V. Their U×V normals therefore agree on the lateral sign.
            var lateralSign = ((heightAxis + 1) % 3 == sweepAxis ? 1 : -1) * sign * (sweepFrom < sweepTo ? 1 : -1);
            profile = new(spans, heightAxis, sign, lateralAxis, lateralSign);
            return true;
        }
        return false;
    }

    private static bool TryReadJoinedSheetPatch(BSplineSurface surface, BrepLoop loop, double tolerance, out JoinedSheetPatch patch)
    {
        patch = default;
        if (surface.DegreeU != 3 || surface.DegreeV != 1 || surface.ControlPoints.Length != 8 ||
            !surface.Weights.IsEmpty || loop.TrimCount != 4 || loop.Edges.Length != 4)
            return false;
        var domain = surface.ActiveSurfaceBounds;
        if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)) ||
            !HasHeldBezierKnots(surface.KnotsU, 4, domain.U) || !HasHeldBezierKnots(surface.KnotsV, 2, domain.V))
            return false;
        var uvReach = CertifiedGeometry.Gamma(64) * Math.Max(1,
            Math.Max(domain.Min.OffsetFrom(default).Length, domain.Max.OffsetFrom(default).Length));
        var control = surface.ControlPoints;
        var uSpeed = 0d;
        for (var i = 2; i < control.Length; i += 2)
            uSpeed = Math.Max(uSpeed, 3 * control[i].OffsetFrom(control[i - 2]).Length / domain.Width);
        var vSpeed = control[1].OffsetFrom(control[0]).Length / domain.Height;
        if (!(uvReach * (uSpeed + vSpeed) <= tolerance / 256))
            return false;
        Point2d[] corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        var sides = new BrepEdgeId?[4];
        foreach (var use in loop.Edges)
        {
            if (use.ParameterCurve is not BSplineCurve2d { Degree: 1 } line || line.ControlPoints.Length != 2)
                return false;
            var first = line.ControlPoints[use.IsReversed ? 1 : 0];
            var last = line.ControlPoints[use.IsReversed ? 0 : 1];
            var index = Array.FindIndex(corners, corner => first.OffsetFrom(corner).Length <= uvReach);
            if (index < 0 || sides[index].HasValue || last.OffsetFrom(corners[(index + 1) % 4]).Length > uvReach)
                return false;
            sides[index] = use.Edge;
        }
        patch = new(surface, control[0], control[1], control[6], sides[3]!.Value, sides[1]!.Value);
        return true;

        static bool HasHeldBezierKnots(ReadOnlySpan<double> knots, int count, ParameterInterval domain)
        {
            if (knots.Length != 2 * count)
                return false;
            for (var i = 0; i < count; i++)
                if (knots[i] != domain.Min || knots[i + count] != domain.Max)
                    return false;
            return true;
        }
    }

    private static double SheetCoordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };

    private readonly record struct JoinedSheetPatch(BSplineSurface Surface, Point3d First, Point3d OtherEnd, Point3d Last,
        BrepEdgeId UMinEdge, BrepEdgeId UMaxEdge);

    private readonly record struct JoinedSheetSpan(JoinedSheetPatch Patch, SheetCubic Height, SheetCubic Lateral, double MinimumSlope);

    private readonly record struct JoinedSheetProfile(JoinedSheetSpan[] Spans, int HeightAxis, int HeightSign,
        int LateralAxis, int LateralSign)
    {
        internal int Classify(Point3d point, double tolerance)
        {
            var height = HeightSign * SheetCoordinate(point, HeightAxis);
            foreach (var span in Spans)
            {
                if (height < span.Height.First || height > span.Height.Last)
                    continue;
                var low = 0d;
                var high = 1d;
                for (var step = 0; step < 52; step++)
                {
                    var middle = low + (high - low) / 2;
                    var gap = span.Height.Evaluate(middle).TightSubtract(height);
                    if (gap.High < 0)
                        low = middle;
                    else if (gap.Low > 0)
                        high = middle;
                    else
                    {
                        // A lower derivative bound converts evaluation uncertainty into
                        // a bracket for the root, including a root at the span endpoint.
                        var radius = ((RoundedInterval)gap.Magnitude).TightDivide(span.MinimumSlope).High;
                        low = Math.Max(low, Math.BitDecrement(middle - radius));
                        high = Math.Min(high, Math.BitIncrement(middle + radius));
                        break;
                    }
                }
                var side = ((RoundedInterval)SheetCoordinate(point, LateralAxis))
                    .TightSubtract(span.Lateral.Evaluate(new(low, high))).TightMultiply(LateralSign);
                return side.Low > tolerance ? 1 : side.High < -tolerance ? -1 : 0;
            }
            return 0;
        }
    }

    private readonly record struct SheetCubic(double First, double Second, double Third, double Last)
    {
        internal double MinimumDerivative => Math.Min(Read(First, Second), Math.Min(Read(Second, Third), Read(Third, Last)));

        private static double Read(double a, double b) => ((RoundedInterval)b).TightSubtract(a).TightMultiply(3).Low;

        internal RoundedInterval Evaluate(RoundedInterval t)
        {
            var a = RoundedInterval.InterpolateConvex(First, Second, t);
            var b = RoundedInterval.InterpolateConvex(Second, Third, t);
            var c = RoundedInterval.InterpolateConvex(Third, Last, t);
            return RoundedInterval.InterpolateConvex(RoundedInterval.InterpolateConvex(a, b, t),
                RoundedInterval.InterpolateConvex(b, c, t), t);
        }
    }
}
