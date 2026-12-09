// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetMitredCrown(BrepFaceId selected, double distance, double tolerance, CancellationToken cancellationToken)
    {
        if (!(distance > 0))
            return null;
        try
        {
            if (ReadMitredCrownOffsetStock(selected, tolerance, cancellationToken) is not { } stock)
                return null;
            var displacement = stock.Frame.ZAxis.Scale(-distance);
            var axis = stock.Frame.ZAxis;
            var baseAnchor = stock.Frame.Origin.Along(axis, stock.Height);
            var grow = distance / (stock.Height - stock.Radius);
            var scale = Math.Max(stock.WorldScale, distance);
            var budget = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(1024)).High;
            if (!(budget > 0 && budget < Math.Min(tolerance, Tolerance) / 8 && distance > budget && double.IsFinite(grow)))
                return null;

            // The rigid crown and the straight lateral extension agree at the tangent station.
            // A rank-one axial stretch leaves the four wall supports and the base plane fixed.
            var translate = new Transform3d(displacement.AsPoint(), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
            var stretch = new Transform3d(default(Point3d).Along(axis, -grow * baseAnchor.OffsetFrom(default).Dot(axis)),
                new Vector3d(1, 0, 0).Add(axis.Scale(grow * axis.X)),
                new Vector3d(0, 1, 0).Add(axis.Scale(grow * axis.Y)),
                new Vector3d(0, 0, 1).Add(axis.Scale(grow * axis.Z)));

            var vertices = (BrepVertex[])_vertices.Clone();
            for (var i = 0; i < vertices.Length; i++)
                if (stock.VertexLayer[i] != 2)
                    vertices[i] = vertices[i] with { Point = MapPoint(translate, vertices[i].Point) };

            var edges = (BrepEdge[])_edges.Clone();
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = edges[i];
                var a = stock.VertexLayer[edge.StartVertex!.Value.Index] == 2;
                var b = stock.VertexLayer[edge.EndVertex!.Value.Index] == 2;
                if (a && b)
                    continue;
                var motion = a || b ? stretch : translate;
                var label = MapEdgeLabel(edge.CurveLabel, motion);
                if (edge.CurveLabel is not null && label is null)
                    return null;
                edges[i] = (edge with { Curve = MapCurve(edge.Curve, motion), CurveLabel = label })
                    .WithNativeCarrier(edge.IsNativeBareLine, MapNativeLineBasis(edge.NativeLineBasis, motion));
            }

            var faces = (BrepFace[])_faces.Clone();
            faces[selected.Index] = MapFace(faces[selected.Index], translate, reverse: false);
            foreach (var id in stock.Rounds)
            {
                var old = faces[id.Index];
                var moved = MapFace(old, translate, reverse: false);
                if (old.SurfaceLabel is not CylinderFaceLabel original ||
                    moved.SurfaceLabel is not CylinderFaceLabel label || label.Radius != original.Radius)
                    return null;
                faces[id.Index] = moved;
            }
            foreach (var id in stock.Sides)
                faces[id.Index] = MapFace(faces[id.Index], stretch, reverse: false);

            // Reject moves that the actual represented top chart cannot resolve with room.
            foreach (var point in faces[selected.Index].Surface.ControlPoints)
                if (!(ToMitredBottomLocal(stock.Frame, point).Z.TightAdd(distance).Magnitude <= budget))
                    return null;

            var result = new Brep(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            for (var i = 0; i < edges.Length; i++)
            {
                // Certify the resulting lifts on both coedges, including the rails
                // shared by differently transformed old surfaces.
                var within = Math.Min(tolerance, edges[i].Tolerance);
                if (!(within > 0) ||
                    !result.TryBoundMitredBottomLift(new(i), edges[i], stock.Rounds, within, out _, cancellationToken, allowExactRational: true))
                    return null;
            }
            return result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
