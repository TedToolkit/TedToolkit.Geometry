// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar edge coverage in solidcore-step/src/assembly.rs::{measure_edges, gap_samples, cover_edge, face_domain, raise_edges}.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const double PlanarSurfaceGapMargin = 3;
    private const double MaximumPlanarEdgeTolerance = 1;

    private HashSet<int>? MeasurePlanarSplineGaps(ulong face, PlanarSurface3d plane, IReadOnlyList<FaceBoundaryUse[]> boundaries,
        ParameterLoopUse[][] uses, StepFaceTopology topology, double tolerance)
    {
        // Rebuilt walls can carry the source ID of an implicit floor. Their edges already lie on the new plane.
        if (!boundaries.Any(loop => loop.Any(use => use.SourceEdge.HasValue)))
            return null;
        var support = ReferenceAt(RequireEntity(face), 2, "face support");
        if (RequireEntity(support).Name != "PLANE" || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return null;

        HashSet<int>? projected = null;
        for (var i = 0; i < uses.Length; i++)
        for (var j = 0; j < uses[i].Length; j++)
        {
            var use = uses[i][j];
            if (boundaries[i][j].SourceEdge is not { } source)
                continue;
            var edge = ReadStepWallCarrier(topology, use.Edge);
            if (edge.Curve is LineSegment3d or Circle3d)
            {
                if (ReadStepWallExtrema(edge, plane.Origin, normal) is { } heights)
                {
                    // A shallow planar mismatch within the native allowance retains the authored rim.
                    var reach = PlanarSurfaceGapMargin * Math.Max(Math.Abs(heights.Lower.Height), Math.Abs(heights.Upper.Height));
                    if (reach > 1.5 * tolerance && reach <= MaximumPlanarEdgeTolerance)
                        uses[i][j] = use with { EdgeTolerance = reach };
                }
                continue;
            }
            if (edge.Curve is not BSplineCurve spline || topology.Edges[use.Edge].CurveLabel is not null)
                continue;

            var gap = MeasurePlanarSplineGap(spline, edge.Interval, plane.Origin, normal);
            if (ReadAuthoredSplineTrims(source, support).Any())
                continue;
            // The samples govern exact recovery. A successful projected trim
            // still needs the whole-interval lift check against its spatial edge.
            (projected ??= []).Add(use.Edge);
            if (gap <= tolerance / 2)
                continue;

            var required = PlanarSurfaceGapMargin * gap;
            if (!(required <= MaximumPlanarEdgeTolerance))
                throw new StepGeometryException(source, "The spline lies off its plane beyond the allowed edge tolerance.");
            uses[i][j] = use with { EdgeTolerance = required };
        }
        return projected;
    }

    private static double MeasurePlanarSplineGap(BSplineCurve spline, ParameterInterval interval, Point3d origin, Vector3d normal)
    {
        const int subdivisions = 16;
        var gap = DistanceAt(interval.Max, SplineKnotSide.Left);
        for (var i = 0; i < subdivisions; i++)
            gap = Math.Max(gap, DistanceAt(interval.Evaluate((double)i / subdivisions), SplineKnotSide.Right));

        // A short knot span can fall entirely between the uniform stations. Include the sides
        // of each interior knot as well, since exact trim recovery checks the ends of every span.
        var previous = interval.Min;
        foreach (var knot in spline.Knots)
        {
            if (knot <= previous)
                continue;
            if (knot >= interval.Max)
                break;
            gap = Math.Max(gap, DistanceAt(.5 * previous + .5 * knot, SplineKnotSide.Right));
            gap = Math.Max(gap, DistanceAt(knot, SplineKnotSide.Left));
            gap = Math.Max(gap, DistanceAt(knot, SplineKnotSide.Right));
            previous = knot;
        }
        return Math.Max(gap, DistanceAt(.5 * previous + .5 * interval.Max, SplineKnotSide.Right));

        double DistanceAt(double parameter, SplineKnotSide side) =>
            Math.Abs(spline.Evaluate(parameter, side).OffsetFrom(origin).Dot(normal));
    }

    private sealed partial class StepFaceTopology
    {
        internal void CoverPlanarSplineGaps(ParameterLoopUse[][] uses)
        {
            // Keep the measured allowances local to successful planar trim recovery.
            foreach (var loop in uses)
            foreach (var use in loop)
                CoverSplineGap(use.Edge, new(use.EdgeTolerance, true));
        }

        // assembly.rs::face_domain encloses all polynomial and positive-weight
        // rational controls so the proof patch covers the whole lifted loop.
        // Padding is applied in each axis of the plane's own STEP chart.
        private static BSplineSurface? CreatePlanarLiftPatch(PlanarSurface3d plane, FaceRecord face, IReadOnlyList<LoopRecord> loops)
        {
            var hull = Bounds2d.Empty;
            foreach (var index in face.Loops)
            foreach (var trim in loops[index].Trims)
            {
                if (trim.ParameterCurve is SplineCurve2dRecord polynomial)
                {
                    foreach (var p in polynomial.Controls)
                        hull = hull.Include(new(p.X, p.Y));
                }
                else if (trim.ParameterCurve is HomogeneousSplineCurve2dRecord rational)
                {
                    foreach (var p in rational.Controls)
                        if (p.Weight > 0)
                            hull = hull.Include(new(p.Numerator.X / p.Weight, p.Numerator.Y / p.Weight));
                }
            }
            if (!(hull.IsDefined && hull.Width > 0 && hull.Height > 0))
                return null;
            var pad = new Vector2d(Pad(hull.Min.X, hull.Max.X), Pad(hull.Min.Y, hull.Max.Y));
            try
            {
                return plane.CreatePatch(hull.Expand(pad));
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException)
            {
                // Keep the measured allowance if the kernel cannot form this plane.
                return null;
            }

            static double Pad(double a, double b) => 1e-6 * (1 + (b - a)) + 1e-9 * Math.Max(Math.Abs(a), Math.Abs(b));
        }

        internal void CoverProjectedSplineLifts(ulong faceId, PlanarSurface3d plane, FaceRecord face,
            IReadOnlyList<LoopRecord> loops, HashSet<int> projected, double tolerance)
        {
            if (CreatePlanarLiftPatch(plane, face, loops) is not { } patch)
                return;

            foreach (var index in face.Loops)
            foreach (var trim in loops[index].Trims)
            {
                if (trim.Edge is not { } edge || !projected.Contains(edge))
                    continue;
                var reach = MeasureFittedSplineEdgeTolerance(patch, trim, edge, tolerance);
                if (!(reach.Tolerance <= MaximumImportTolerance))
                    throw new StepGeometryException(faceId, "An edge lies off the plane beyond the allowed edge tolerance.");
                CoverSplineGap(edge, reach);
            }
        }
    }
}
