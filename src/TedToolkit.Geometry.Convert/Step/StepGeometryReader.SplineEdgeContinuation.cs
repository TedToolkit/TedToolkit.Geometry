// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Assembly::patch_to_edges and assembly/extend.rs::widest in solidcore-step. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    // Without a usable parameter curve, a failed projection can mean that
    // the producer saved only part of the support. Use the wider surface
    // for measurement and continue the original only as far as required.
    private static BSplineSurface? TryContinueSplineForSpatialEdges(BSplineSurface surface,
        IEnumerable<FaceBoundaryUse[]> boundaries, StepFaceTopology topology, double tolerance)
    {
        try
        {
            if (WidestStepPatch(surface, tolerance) is not { } extended)
                return null;
            var initial = new SurfaceProjector(surface);
            var wider = new SurfaceProjector(extended);
            var written = surface.ActiveSurfaceBounds;
            var required = written;
            var outside = false;
            foreach (var loop in boundaries)
            {
                foreach (var use in loop)
                {
                    var curve = topology.Modeled[use.Edge];
                    var reach = Math.Max(DefaultImportTolerance, Math.Max(tolerance, topology.Edges[use.Edge].Tolerance));
                    // assembly.rs::gap_samples inserts extra knot stations only on planes.
                    const int samples = 16;
                    for (var k = 0; k <= samples; k++)
                    {
                        var t = curve.Interval.Evaluate(k / (double)samples);
                        var point = curve.Curve.Evaluate(t, k == samples ? SplineKnotSide.Left : SplineKnotSide.Right);
                        if (initial.TryProject(point, out var near) && near.Distance <= reach)
                            continue;
                        if (!wider.TryProject(point, out var hit) || !(hit.Distance <= reach))
                            return null;
                        var uv = KeepTiedKnotEnds(extended, written, point, hit, reach);
                        required = required.Include(uv);
                        outside = true;
                    }
                }
            }
            return outside ? ContinueStepSplineToTrimBounds(surface, required, tolerance) : null;
        }
        catch (Exception error) when (IsImportFailure(error))
        {
            // Preserve the failed import when this optional repair is unavailable.
            return null;
        }
    }

    // eval/uv.rs::project_with keeps the first equally near station. A
    // projection on the wider net can miss an original end by roundoff
    // in the transverse coordinate. Retain the end only for a tied lift.
    private static Point2d KeepTiedKnotEnds(BSplineSurface extended, Bounds2d written,
        Point3d target, SurfaceProjection hit, double reach)
    {
        var uv = hit.Parameters;
        var end = new Point2d(Station(uv.X, written.U), Station(uv.Y, written.V));
        if (end == uv)
            return uv;

        var seated = extended.Evaluate(end.X, end.Y);
        var gap = seated.OffsetFrom(target).Length;
        var scale = Math.Max(target.MaximumMagnitude, Math.Max(hit.Point.MaximumMagnitude, seated.MaximumMagnitude));
        return gap <= reach && gap - hit.Distance <= CertifiedGeometry.Gamma(16) * scale ? end : uv;

        static double Station(double value, ParameterInterval range)
        {
            var bound = range.Clamp(value);
            var scale = Math.Max(range.MaximumMagnitude, range.Length);
            return Math.Abs(bound - value) <= CertifiedGeometry.Gamma(16) * scale ? bound : value;
        }
    }

    private static BSplineSurface? WidestStepPatch(BSplineSurface surface, double tolerance)
    {
        var result = surface;
        foreach (var direction in new[] { SurfaceParameterAxis.U, SurfaceParameterAxis.V })
        {
            var alongU = direction == SurfaceParameterAxis.U;
            var knots = alongU ? surface.KnotsU : surface.KnotsV;
            var degree = alongU ? surface.DegreeU : surface.DegreeV;
            var count = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
            // Measure the two spans on the unmodified grid. The other direction
            // can already have been continued, so keep its current bounds.
            const double fraction = MaximumStepSplineExtensionFraction * (1 - 1e-9);
            var first = (knots[degree + 1] - knots[degree]) * fraction;
            var last = (knots[count] - knots[count - 1]) * fraction;
            Grow(-first);
            Grow(last);

            void Grow(double length)
            {
                var box = result.ActiveSurfaceBounds;
                var range = alongU ? box.U : box.V;
                var need = length < 0 ? new ParameterInterval(range.Min + length, range.Max)
                    : new ParameterInterval(range.Min, range.Max + length);
                result = ContinueStepSplineToTrimBounds(result,
                    alongU ? new(need, box.V) : new(box.U, need), tolerance) ?? result;
            }
        }
        return ReferenceEquals(result, surface) ? null : result;
    }
}
