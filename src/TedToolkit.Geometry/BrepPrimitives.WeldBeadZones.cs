// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shaped span boundary in SolidCore's blend/foot_blend.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep? BuildStraightWeldZones(WeldBeadSection section, LineSegment3d joint, Vector3d along,
        Vector3d first, Vector3d second, ReadOnlySpan<WeldBeadEndZone> zones, double tolerance, double fitTolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        var (legA, legB) = section.Rails.GetSetbacks();
        var sectionNormal = first.Cross(second);
        if (!sectionNormal.TryUnitize(out var capNormal))
            return null;
        var startStation = default(WeldZoneStation);
        var lastStation = default(WeldZoneStation);
        for (var index = 0; index < zones.Length; index++)
        {
            var zone = zones[index];
            var span = zone.Span;
            var startRoot = joint.Evaluate(span.StartFraction);
            var endRoot = joint.Evaluate(span.EndFraction);
            BSplineSurface exposed;
            if (zone.Ramp is { } ramp)
            {
                if (!section.TryCreateStraightEndFace(joint, first, second, ramp, out var face, fitTolerance))
                    return null;
                exposed = face;
            }
            else
            {
                if (!WeldBeadGeometry.TryCreateSectionCurve(startRoot, startRoot.Along(first, legA),
                        startRoot.Along(second, legB), along, section.Sagitta, out var transverse))
                    return null;
                exposed = BSplineSurface.CreateExtrusion(transverse, endRoot.OffsetFrom(startRoot), SurfaceParameterAxis.U)
                    .Reparameterize(new(span.StartFraction, 0, span.EndFraction, 1));
            }

            var (u0, u1) = exposed.DomainU;
            if (index == 0)
            {
                startStation = AddStation(exposed, u0, startRoot, zone.Ramp?.TipParameter == u0);
                lastStation = startStation;
            }
            else if (boundary.GetPoint(lastStation.Root).OffsetFrom(startRoot).Length > tolerance)
            {
                return null;
            }
            var next = AddStation(exposed, u1, endRoot, zone.Ramp?.TipParameter == u1);
            var toeA = exposed.CreateIsoCurveAtV(0);
            var toeB = exposed.CreateIsoCurveAtV(1);
            // The projection of the toe's spline onto the joint preserves the
            // end's station law in the two support strips.
            var root = MapProfile(toeA, p => startRoot.Along(along, p.OffsetFrom(startRoot).Dot(along)));
            var rootRail = Rail(root, lastStation.Root, next.Root);
            var firstRail = Rail(toeA, lastStation.First, next.First);
            var secondRail = Rail(toeB, lastStation.Second, next.Second);
            var supportA = BSplineSurface.CreateRuledBand(root, toeA).SwapUV();
            var supportB = BSplineSurface.CreateRuledBand(toeB, root).SwapUV();
            AddSweptFace(boundary, supportA, rootRail, firstRail, lastStation.FirstEdge, next.FirstEdge);
            AddSweptFace(boundary, exposed, firstRail, secondRail, lastStation.ExposedEdge, next.ExposedEdge);
            AddSweptFace(boundary, supportB, secondRail, rootRail, lastStation.SecondEdge, next.SecondEdge);
            lastStation = next;
        }
        if (startStation.FirstEdge is not null)
            AddCap(startStation, capNormal, reverse: false);
        if (lastStation.FirstEdge is not null)
            AddCap(lastStation, capNormal.Scale(-1), reverse: true);
        var solid = boundary.Build(reverseExterior: capNormal.Dot(along) > 0);
        return solid.IsManifoldSolid ? solid : null;

        WeldZoneStation AddStation(BSplineSurface exposed, double u, Point3d root, bool tip)
        {
            var center = boundary.AddVertex(root);
            if (tip)
                return new(center, center, center, null, null, null);
            var transverse = exposed.CreateIsoCurveAtU(u);
            var firstToe = boundary.AddVertex(transverse.ControlPoints[0]);
            var secondToe = boundary.AddVertex(transverse.ControlPoints[^1]);
            return new(center, firstToe, secondToe,
                boundary.AddSplineEdge(ProfileLine(root, boundary.GetPoint(firstToe)), center, firstToe),
                boundary.AddSplineEdge(transverse, firstToe, secondToe),
                boundary.AddSplineEdge(ProfileLine(boundary.GetPoint(secondToe), root), secondToe, center));
        }

        SweepVertex Rail(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(a, b, boundary.AddSplineEdge(curve, a, b), null);

        void AddCap(WeldZoneStation station, Vector3d normal, bool reverse)
        {
            var origin = boundary.GetPoint(station.Root);
            var frame = Frame3d.FromPlane(normal, 0).Translate(origin.OffsetFrom(default));
            var edges = new[] { station.FirstEdge!.Value, station.ExposedEdge!.Value, station.SecondEdge!.Value };
            if (reverse)
                Array.Reverse(edges);
            var shape = Bounds2d.Empty;
            var loop = new BrepEdgeUse[edges.Length];
            for (var i = 0; i < edges.Length; i++)
            {
                var trim = ProjectCurve(boundary.GetSplineEdge(edges[i]), frame);
                foreach (var control in trim.ControlPoints)
                    shape = shape.Include(new(control.X, control.Y));
                loop[i] = new(edges[i], reverse, trim);
            }
            boundary.AddPlanarFace(new(frame.Origin, frame.XAxis, frame.YAxis), shape, [loop]);
        }
    }

    private readonly record struct WeldZoneStation(BrepVertexId Root, BrepVertexId First, BrepVertexId Second,
        BrepEdgeId? FirstEdge, BrepEdgeId? ExposedEdge, BrepEdgeId? SecondEdge);
}
