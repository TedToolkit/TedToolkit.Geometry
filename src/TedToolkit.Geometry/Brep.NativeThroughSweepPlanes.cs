// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the affine wall isocurves in sweep/trans_sweep_geometry.rs::edge_sweep_higher
// and the restricted face and trim domains retained by topology/brep/p9.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private BrepFace[] ReadNativeThroughSweepPlanes(NativeThroughSweepOrder order, BrepEdge[] edges, BrepLoop[] loops,
        CancellationToken cancellationToken)
    {
        var faces = (BrepFace[])_faces.Clone();
        for (var fi = 0; fi < faces.Length; fi++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces[fi];
            var plane = face.Plane;
            if (plane is null && !TryReadBoxSweepPlane(face.Surface, out plane))
                throw new InvalidOperationException("A through-sweep face must retain its affine carrier.");
            var u = plane.AxisU;
            var v = plane.AxisV;
            if (fi < order.PrimaryCount)
            {
                // An original box boundary uses distance parameters along its authored
                // line. The generated wall keeps the sweep fraction in the travel direction.
                if (!IsAlongTravel(u) && u.TryNormalizeDirection(out var unitU))
                    u = unitU;
                if (!IsAlongTravel(v) && v.TryNormalizeDirection(out var unitV))
                    v = unitV;
            }
            var chart = new PlanarSurface3d(plane.Origin, u, v);
            var id = face.Loops[0];
            var loop = loops[id.Index];
            var trims = new BrepTrim[loop.TrimCount];
            var min = new Point2d(double.PositiveInfinity, double.PositiveInfinity);
            var max = new Point2d(double.NegativeInfinity, double.NegativeInfinity);
            for (var ti = 0; ti < trims.Length; ti++)
            {
                var trim = loop.GetTrim(ti);
                var edge = edges[trim.Edge!.Value.Index];
                var (lo, hi) = (edge.Interval.Min, edge.Interval.Max);
                var start = chart.GetParameters(edge.Curve.Evaluate(lo, SplineKnotSide.Right));
                var end = chart.GetParameters(edge.Curve.Evaluate(hi, SplineKnotSide.Left));
                min = new(Math.Min(min.X, Math.Min(start.X, end.X)), Math.Min(min.Y, Math.Min(start.Y, end.Y)));
                max = new(Math.Max(max.X, Math.Max(start.X, end.X)), Math.Max(max.Y, Math.Max(start.Y, end.Y)));
                trims[ti] = trim with { ParameterCurve = new BSplineCurve2d(1, [start, end], [lo, lo, hi, hi]) };
            }
            loops[id.Index] = new(trims, loop.Vertex);
            faces[fi] = new BrepFace(chart, new Bounds2d(min, max), [id], face.FirstSideIsReversed, face.MassAttribute)
                .WithTolerance(face.Tolerance);
        }
        return faces;

        bool IsAlongTravel(Vector3d axis) => axis.Cross(order.Travel).Length <= 1e-12 * axis.Length;
    }
}
