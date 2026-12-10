// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular section of blend/fillet_executive/session/trim_at_creases.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundConsumedPlanarWall(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (body is not { Faces.Length: 6, Edges.Length: 12, Vertices.Length: 8, Loops.Length: 6 })
            return false;

        try
        {
            var reach = Math.Min(tolerance / 8, 1e-9);
            var masks = new int[8];
            Span<BrepFaceId> facesBySide = stackalloc BrepFaceId[6];
            if (!TryReadRoundBox(body, selection.Edge, reach, masks, facesBySide, out var frame, out var size))
                return false;

            // A single wall is consumed. The other support must still have a full straight rail
            // strictly inside its boundary. The narrow transverse span determines the consumed side.
            var wallAxis = size.X > size.Y ? 0 : 1;
            var depthAxis = 1 - wallAxis;
            var wallBit = 1 << wallAxis;
            var depthBit = 1 << depthAxis;
            var width = BoxComponent(size, wallAxis);
            var height = BoxComponent(size, depthAxis);
            var radius = selection.Radius;
            var inward = wallAxis == 0 ? frame.XAxis : frame.YAxis;
            var depth = wallAxis == 0 ? frame.YAxis : frame.XAxis;
            if (!(height > 32 * reach && radius >= height && width - radius > 32 * tolerance) ||
                (radius == height ? !HasExactStraightCliffHeight(body, masks, depth, depthBit, height) : radius - height <= reach))
                return false;

            var wall = facesBySide[2 * wallAxis];
            var consumed = body.GetFace(wall);
            var charts = new AffineSurfaceChart[body.Faces.Length];
            for (var index = 0; index < charts.Length; index++)
                if (body.Faces[index] is not { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                        DraftedSurface: null, ScrewSweepDefinition: null } planar ||
                    !AffineSurfaceChart.TryCreate(planar.Surface, out charts[index]))
                    return false;
            if (consumed.MassAttribute is not null ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
                return false;

            var axial = frame.ZAxis;
            // Match the old wall's natural orientation with the round's outward transverse derivative.
            var reverseAxis = axial.Cross(depth).Dot(charts[wall.Index].Frame.ZAxis) < 0;
            var station = frame.Origin.Along(axial, reverseAxis ? size.Z : 0);
            var center = station.Along(inward, radius).Along(depth, radius);
            if (!Frame3d.TryCreate(center, depth.Scale(-1), inward.Scale(-1), out var circleFrame))
                return false;

            // The circle is tangent to the continued wall and to the retained face. Keep its first
            // intersection with the far plane. Rationalize the inset to retain precision at r = h.
            var deficit = (radius - height) / radius;
            var span = Math.Sqrt(height / radius * (2 - height / radius));
            var inset = (radius - height) * deficit / (1 + span);
            var endAngle = Math.Atan2(span, deficit);
            var section = new CircularArc3d(new(circleFrame, radius), 0, endAngle).ToBSplineCurve();
            var form = BSplineSurface.CreateExtrusion(section, axial.Scale(reverseAxis ? -size.Z : size.Z));
            var controls = form.ControlPoints.ToArray();

            var vertices = body.Vertices.ToArray();
            var edges = body.Edges.ToArray();
            var loops = body.Loops.ToArray();
            var faces = body.Faces.ToArray();
            var moved = new bool[vertices.Length];
            var curves = new BSplineCurve?[edges.Length];
            for (var index = 0; index < vertices.Length; index++)
            {
                if ((masks[index] & wallBit) != 0)
                    continue;
                var shift = (masks[index] & depthBit) == 0 ? radius : inset;
                if (shift != 0)
                {
                    if (vertices[index].MassAttribute is not null)
                        return false;
                    moved[index] = true;
                    vertices[index] = vertices[index] with { Point = vertices[index].Point.Along(inward, shift) };
                }

                // The trigonometric section and the two planar rail positions can round differently.
                // Use the same endpoint in the edge, surface, and face loops, including exact-height stock.
                var u = ((masks[index] & 4) != 0) ^ reverseAxis ? form.ControlPointCountU - 1 : 0;
                var v = (masks[index] & depthBit) != 0 ? form.ControlPointCountV - 1 : 0;
                var corner = u * form.ControlPointCountV + v;
                var point = vertices[index].Point;
                if (!(point.OffsetFrom(controls[corner]).Length <= reach))
                    return false;
                controls[corner] = point;
            }

            var surface = new BSplineSurface(form.DegreeU, form.DegreeV, controls, form.KnotsU, form.KnotsV, form.Weights);
            if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(circleFrame, radius)))
                return false;
            var roundDomain = surface.ActiveSurfaceBounds;
            for (var index = 0; index < edges.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var old = edges[index];
                var start = old.StartVertex!.Value.Index;
                var end = old.EndVertex!.Value.Index;
                if (!moved[start] && !moved[end])
                    continue;
                if (old is not { CurveLabel: null, MassAttribute: null } ||
                    BrepCurveGeometry.ReadExactAffineSpline(old.Curve, old.Interval) is not
                        { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true })
                    return false;

                var startMask = masks[start];
                var endMask = masks[end];
                var arc = (startMask & wallBit) == 0 && (endMask & wallBit) == 0 && (startMask ^ endMask) == depthBit;
                if (!arc && old.NativeLineBasis is not null)
                    return false;
                var curve = arc ? ReadSection(startMask) :
                    new LineSegment3d(vertices[start].Point, vertices[end].Point).ToBSplineCurve();
                curve = curve.Reparameterize(old.Interval);
                curves[index] = curve;
                edges[index] = (old with { Curve = curve }).WithNativeCarrier(arc ? null : old.IsNativeBareLine);
            }

            for (var index = 0; index < faces.Length; index++)
            {
                var loopId = faces[index].Loops[0];
                var loop = loops[loopId.Index];
                var trims = new BrepTrim[loop.TrimCount];
                var changed = false;
                for (var position = 0; position < trims.Length; position++)
                {
                    var trim = loop.GetTrim(position);
                    var edge = edges[trim.Edge!.Value.Index];
                    trims[position] = trim;
                    if (index == wall.Index)
                    {
                        var from = RoundUv(masks[edge.StartVertex!.Value.Index]);
                        var to = RoundUv(masks[edge.EndVertex!.Value.Index]);
                        trims[position] = trim with { ParameterCurve = new BSplineCurve2d(1, [from, to],
                            [edge.Interval.Min, edge.Interval.Min, edge.Interval.Max, edge.Interval.Max]) };
                        changed = true;
                    }
                    else if (curves[trim.Edge.Value.Index] is { } curve)
                    {
                        if (!TryProjectStraightCliffTrim(curve, charts[index], reach, out var guide))
                            return false;
                        trims[position] = trim with { ParameterCurve = guide };
                        changed = true;
                    }
                }
                if (changed)
                    loops[loopId.Index] = new(trims);
            }

            faces[wall.Index] = new BrepFace(surface, [consumed.Loops[0]], consumed.FirstSideIsReversed,
                modeledDomain: roundDomain, surfaceLabel: new CylinderFaceLabel(circleFrame, radius)).WithTolerance(consumed.Tolerance);
            var radial = Enumerable.Range(0, edges.Length).Select(body.GetAuthoredRadialUses).ToArray();
            var result = new Brep(vertices, edges, loops, faces, body.Shells.ToArray(), body.Regions.ToArray(), radial,
                tolerance: body.Tolerance);
            if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            for (var index = 0; index < edges.Length; index++)
                if (!result.TryBoundEdgeTrimGap(new(index), tolerance, out _, cancellationToken))
                    return false;

            rounded = result;
            roundFace = wall;
            return true;

            Point2d RoundUv(int mask) => new(((mask & 4) != 0) ^ reverseAxis ? roundDomain.U.Max : roundDomain.U.Min,
                (mask & depthBit) != 0 ? roundDomain.V.Max : roundDomain.V.Min);

            BSplineCurve ReadSection(int from)
            {
                var cut = surface.CreateIsoCurveAtU(RoundUv(from).X);
                return (from & depthBit) == 0 ? cut : cut.Reverse();
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HasExactStraightCliffHeight(Brep body, int[] masks, Vector3d direction, int bit, double height)
    {
        var coordinate = direction switch
        {
            { X: 1 or -1, Y: 0, Z: 0 } => 0,
            { X: 0, Y: 1 or -1, Z: 0 } => 1,
            { X: 0, Y: 0, Z: 1 or -1 } => 2,
            _ => -1,
        };
        if (coordinate < 0)
            return false;
        var sign = BoxComponent(direction, coordinate);
        for (var index = 0; index < masks.Length; index++)
        {
            if ((masks[index] & bit) != 0)
                continue;
            var other = Array.IndexOf(masks, masks[index] | bit);
            var low = BoxComponent(body.Vertices[index].Point.OffsetFrom(default), coordinate);
            var high = BoxComponent(body.Vertices[other].Point.OffsetFrom(default), coordinate);
            var difference = FloatingPointExpansion.AddWithResidual(high, -low);
            if (difference.Residual != 0 || difference.Sum != sign * height)
                return false;
        }
        return true;
    }

    internal static bool TryProjectStraightCliffTrim(BSplineCurve curve, AffineSurfaceChart chart, double reach,
        [NotNullWhen(true)] out ICurve3d? projected)
    {
        projected = null;
        var uv = new Point2d[curve.ControlPoints.Length];
        for (var index = 0; index < uv.Length; index++)
        {
            uv[index] = chart.ParametersOf(curve.ControlPoints[index]);
            if (!chart.U.Contains(uv[index].X, reach) || !chart.V.Contains(uv[index].Y, reach))
                return false;
            uv[index] = new(Math.Clamp(uv[index].X, chart.U.Min, chart.U.Max), Math.Clamp(uv[index].Y, chart.V.Min, chart.V.Max));
        }
        if (curve.Weights.IsEmpty)
            projected = new BSplineCurve2d(curve.Degree, uv, curve.Knots);
        else
        {
            var controls = new HomogeneousPoint2d[uv.Length];
            for (var index = 0; index < uv.Length; index++)
            {
                var weight = curve.Weights[index];
                if (!TryEncodeCoordinate(uv[index].X, chart.U, weight, reach, out var u) ||
                    !TryEncodeCoordinate(uv[index].Y, chart.V, weight, reach, out var v))
                    return false;
                controls[index] = new(new(u, v), weight);
            }
            projected = new HomogeneousBSplineCurve2d(curve.Degree, controls, curve.Knots);
        }
        return true;

        static bool TryEncodeCoordinate(double parameter, ParameterInterval domain, double weight, double reach, out double numerator)
        {
            numerator = 0;
            // Round an endpoint numerator inward when its exact quotient must stay on the modeled cap.
            var min = ((RoundedInterval)domain.Min).TightMultiply(weight).High;
            var max = ((RoundedInterval)domain.Max).TightMultiply(weight).Low;
            if (!(min <= max && double.IsFinite(min) && double.IsFinite(max)))
                return false;
            numerator = Math.Clamp(parameter * weight, min, max);
            return ((RoundedInterval)numerator).TightDivide(weight).TightSubtract(parameter).Magnitude <= reach;
        }
    }
}
