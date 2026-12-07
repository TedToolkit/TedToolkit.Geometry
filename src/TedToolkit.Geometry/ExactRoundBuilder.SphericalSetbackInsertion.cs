// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared rim section in SolidCore's blend/fillet_corner/topology/join.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed partial class CurvedSetbackAttachment
    {
        private BrepFaceId? _sphericalSeamFace;

        private bool TryBuildSphericalRim(int firstRim, int secondRim, BrepEdgeRound continued)
        {
            if ((uint)continued.Edge.Index >= host.Edges.Length)
                return false;
            var guide = host.GetEdge(continued.Edge);
            if (Remote(firstRim) is not { } firstFar || Remote(secondRim) is not { } secondFar)
                return false;
            var crossesFirst = Touches(guide, firstFar);
            if (crossesFirst == Touches(guide, secondFar) || !IsOpen(guide))
                return false;
            var circular = crossesFirst ? firstRim : secondRim;
            var other = crossesFirst ? secondRim : firstRim;
            var seam = crossesFirst ? firstFar : secondFar;
            var supports = Supports(circular);
            var a = input.Faces[Array.IndexOf(input.FaceIds, supports.LowV)];
            var b = input.Faces[Array.IndexOf(input.FaceIds, supports.HighV)];
            if ((a.Surface, b.Surface) is not ((SphereSurface3d, PlanarSurface3d) or (PlanarSurface3d, SphereSurface3d)) ||
                continued.Radius != selected[circular].Radius ||
                !TryReadSector(host, continued.Edge, out var sector) ||
                !((sector.First.Face, sector.Second.Face) == supports ||
                  (sector.Second.Face, sector.First.Face) == supports) ||
                !sector.TryGetConcavity(host, out var concave) ||
                !TryReadRevolvedSupport(a.Surface, out var firstSupport) || !TryReadRevolvedSupport(b.Surface, out var secondSupport) ||
                !TryReadCommonAxis(firstSupport, secondSupport, tolerance, out var axis) ||
                !TryReadOpenCircle(guide, tolerance / 8, out var circle, out var width) ||
                !TryReadLeaving(guide, seam, out var tangent))
                return false;

            var sphere = a.Surface is SphereSurface3d ? supports.LowV : supports.HighV;
            BrepEdgeId? seamGuide = null;
            for (var i = 0; i < host.Edges.Length; i++)
            {
                if (!Touches(host.Edges[i], seam))
                    continue;
                var id = new BrepEdgeId(i);
                var radial = host.GetRadialEdgeUses(id);
                if (radial.Length != 2 || radial[0].Face != sphere || radial[1].Face != sphere)
                    continue;
                if (seamGuide.HasValue)
                    return false;
                seamGuide = id;
            }
            if (seamGuide is not { } side || !_selected.Add(continued.Edge))
                return false;
            _sphericalSeamFace = sphere;
            var at = host.GetVertex(seam).Point;
            var sense = Math.Sign(axis.Direction.Cross(at.OffsetFrom(circle.Center)).Dot(tangent));
            var offset = Math.CopySign(continued.Radius, concave ? 1 : -1);
            if (sense == 0 ||
                !TryCreateCircularRound(new(a.Surface, a.OrientOffset(offset)), new(b.Surface, b.OrientOffset(offset)),
                    at, sense * width, out var arc, tolerance) ||
                !TryJoinSetbackRim(circular, seam, side, sphere, arc.Surface, out var section) ||
                !TryCapRoundEnd(supports, Other(guide, seam), arc.Surface, arc.SurfaceLabel, out var ends, out var cap))
                return false;
            var straight = Enumerable.Range(0, selected.Length).Single(i => i != firstRim && i != secondRim);
            return TryKeepRoundSegment(continued.Edge, supports, arc.Surface, arc.SurfaceLabel, ends, [cap], section, out _) &&
                TryCapRound(other) && TryCapRound(straight);
        }

        private bool TryCloseSphericalLoop(BSplineSurface surface, BrepEdgeUse[] ordered, [NotNullWhen(true)] out BrepLoop? loop)
        {
            loop = null;
            if (!SplineClosure.GetClosedAxes(surface).U)
                return false;
            var chart = surface.ActiveSurfaceBounds;
            var slackU = 1e-8 * chart.Width;
            var slackV = 1e-8 * chart.Height;

            // Projection can choose an adjacent copy of the same periodic rail.
            for (var i = 0; i < ordered.Length; i++)
            {
                var trim = ordered[i].ParameterCurve;
                var a = trim.Evaluate(trim.DomainStart).X;
                var b = trim.Evaluate(trim.DomainEnd).X;
                var min = Math.Min(a, b);
                var max = Math.Max(a, b);
                if (min >= chart.Min.X - slackU && max <= chart.Max.X + slackU)
                    continue;
                var shift = Math.Ceiling((chart.Min.X - slackU - min) / chart.Width) * chart.Width;
                if (max + shift > chart.Max.X + slackU)
                    return false;
                var form = BrepCurveGeometry.ToBoundedSpline(trim, new(trim.DomainStart, trim.DomainEnd), slackU);
                var controls = form.ControlPoints.ToArray();
                for (var j = 0; j < controls.Length; j++)
                    controls[j] = controls[j].Along(new(1, 0, 0), shift);
                ordered[i] = ordered[i] with
                {
                    ParameterCurve = BSplineCurve.FromControlNet(form.Degree, controls, form.Knots, form.Weights),
                };
            }

            var poles = surface.FindSingularities(tolerance / 4);
            var trims = new List<BrepTrim>(ordered.Length + 2);
            for (var i = 0; i < ordered.Length; i++)
            {
                var current = ordered[i];
                var next = ordered[(i + 1) % ordered.Length];
                trims.Add(new(current));
                var end = current.ParameterCurve;
                var start = next.ParameterCurve;
                var a = end.Evaluate(current.IsReversed ? end.DomainStart : end.DomainEnd);
                var b = start.Evaluate(next.IsReversed ? start.DomainEnd : start.DomainStart);
                if (Math.Abs(a.X - b.X) <= slackU && Math.Abs(a.Y - b.Y) <= slackV)
                    continue;

                // A pole joins the two chart boundaries while staying at one spatial vertex.
                double? pole = poles.HasFlag(SurfaceBoundarySides.MinimumV) &&
                    Math.Abs(a.Y - chart.Min.Y) <= slackV && Math.Abs(b.Y - chart.Min.Y) <= slackV ? chart.Min.Y :
                    poles.HasFlag(SurfaceBoundarySides.MaximumV) &&
                    Math.Abs(a.Y - chart.Max.Y) <= slackV && Math.Abs(b.Y - chart.Max.Y) <= slackV ? chart.Max.Y : null;
                var edge = _edges[current.Edge.Index];
                var vertex = current.IsReversed ? edge.StartVertex!.Value : edge.EndVertex!.Value;
                if (pole is not { } v || surface.Evaluate(chart.U.Midpoint, v).OffsetFrom(_vertices[vertex.Index].Point).Length > tolerance / 4)
                    return false;
                trims.Add(new(null, vertex, false, UvLine(chart.U.Clamp(a.X), v, chart.U.Clamp(b.X), v)));
            }
            loop = new(trims.ToArray());
            return true;
        }

        private bool TryJoinSetbackRim(int circular, BrepVertexId seam, BrepEdgeId seamGuide, BrepFaceId flank,
            BSplineSurface next, out BrepEdgeId seamEdge)
        {
            seamEdge = default;
            var current = input.Rounds[circular].Surface;
            var u = current.DomainU.End;
            var v = current.DomainV;
            var section = current.CreateIsoCurveAtU(u);
            var (first, second) = Supports(circular);
            var firstPoint = section.Evaluate(section.DomainStart);
            var secondPoint = section.Evaluate(section.DomainEnd);
            if ((first != flank && second != flank) ||
                next.Evaluate(next.DomainU.Start, double.Lerp(next.DomainV.Start, next.DomainV.End, .5)).OffsetFrom(
                    section.Evaluate(double.Lerp(section.DomainStart, section.DomainEnd, .5))).Length > tolerance / 4)
                return false;
            var start = AddVertex(firstPoint);
            var end = AddVertex(secondPoint);
            if (!TryCut(seamGuide, seam, first == flank ? start : end))
                return false;
            seamEdge = AddEdge(section, start, end);
            return TryKeepRound(circular, current, new() { [first] = new(start, u), [second] = new(end, u) },
                [new(seamEdge, UvLine(u, v.Start, u, v.End))]);
        }
    }
}
