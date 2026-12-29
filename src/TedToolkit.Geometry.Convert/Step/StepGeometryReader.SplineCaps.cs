// Adapts spline_axis and pole_seam in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static StepSplineCapSeam? PrepareSplineCap(ulong id, BSplineSurface spline, StepFaceBounds bounds, LoopRecord ring,
        SurfaceParameterAxis axis, ParameterInterval wrap, ParameterInterval across, bool forward, StepFaceTopology topology,
        double tolerance)
    {
        var minimum = PoleAt(across.Min);
        var maximum = PoleAt(across.Max);
        // A rim that already visits the pole has its own closure there.
        foreach (var edge in bounds.Edges[0])
        {
            var start = Read(topology.Vertex(topology.StartVertex(edge)).Point);
            if (Near(minimum, start) || Near(maximum, start))
                return null;
        }

        // In natural UV order, the face lies to the left of the directed rim.
        var target = forward == (axis == SurfaceParameterAxis.V) ? minimum : maximum;
        if (target is not { } pole)
            throw new StepGeometryException(id, "The rim winds toward an open boundary of the spline support.");
        var hit = FindSplineBandHit(ring, axis, wrap, topology, tolerance);
        if (hit is null)
            throw new StepGeometryException(id, "The winding spline rim must meet the support seam at a unique point.");
        var pointBound = bounds.Vertices.FindIndex(vertex => Near(pole, vertex.Point));
        return new(hit.Value, pole, pointBound, axis);

        StepPole? PoleAt(double coordinate)
        {
            if (!spline.TryClassifyCollapsedIsocurve(axis, coordinate, out var collapsed) || !collapsed)
                return null;
            var chart = BandPoint(axis, wrap.Min, coordinate);
            return new(spline.Evaluate(chart.X, chart.Y), coordinate);
        }

        bool Near(StepPole? candidate, Point3d point) =>
            candidate is { } value && value.Point.OffsetFrom(point).Length <= tolerance;
    }

    private FaceRecord AppendSplineCap(PreparedStepFace face, BSplineSurface spline, StepFaceBounds bounds,
        StepSplineCapSeam cap, StepFaceTopology topology, List<LoopRecord> loops)
    {
        var tolerance = GetFaceTolerance(face.Id);
        var support = new PeriodicSplineSurface3d(spline);
        var windU = cap.Axis == SurfaceParameterAxis.U;
        var wrap = windU ? support.DomainU : support.DomainV;
        var across = windU ? support.DomainV : support.DomainU;
        var firstVertex = topology.SeamVertex(cap.Rim);
        var ring = ReadSplineRimAtSeam(face, bounds.Edges[0], firstVertex, topology, support, tolerance);
        var first = TrimEnd(ring.Trims[0], start: true);
        var rimAcross = Math.Clamp(windU ? first.Y : first.X, across.Min, across.Max);
        // assembly/seams.rs::seam_edge projects the spatial vertex, not the
        // fitted rim's first UV point. A vertex exactly at the opposite end of
        // the meridian has zero projection error on that knot.
        var boundary = cap.Pole.Parameter == across.Max ? across.Min : across.Max;
        var shift = Math.Abs(rimAcross - boundary);
        var rounding = 4 * (double.BitIncrement(1d) - 1) * Math.Max(Math.Abs(across.Min), Math.Abs(across.Max));
        if (shift > 0 && shift <= rounding)
        {
            var knots = windU ? spline.KnotsV : spline.KnotsU;
            var degree = windU ? spline.DegreeV : spline.DegreeU;
            var adjacent = boundary == across.Min ? knots[degree + 1] : knots[^(degree + 2)];
            var onGrid = BandPoint(cap.Axis, wrap.Min, boundary);
            // Never absorb a distinct knot or use the file tolerance to move
            // a nearby but different vertex. Both UV uses take the iso's clock.
            if (shift < Math.Abs(adjacent - boundary) &&
                spline.Evaluate(onGrid.X, onGrid.Y) == Read(topology.Vertex(firstVertex).Point))
                rimAcross = boundary;
        }

        StepVertex? declaredPole = cap.PointBound >= 0 ? bounds.Vertices[cap.PointBound] : null;
        var loop = ClosePoleLoop(face.Id, spline, cap.Axis, wrap, ring, firstVertex, rimAcross,
            declaredPole, cap.Pole, tolerance, topology, loops);
        var otherBounds = bounds.Vertices.Where((_, i) => i != cap.PointBound).ToList();
        var indices = ImmutableArray.CreateBuilder<int>(1 + otherBounds.Count);
        indices.Add(loop);
        AppendVertexLoops(spline, otherBounds, tolerance, topology, loops, indices);
        return new(SurfaceConverter.WriteSpline(spline), indices.MoveToImmutable(), face.Reversed, null);
    }

    private sealed record StepSplineCapSeam(StepBandHit Rim, StepPole Pole, int PointBound, SurfaceParameterAxis Axis) : StepFaceSeam(Axis);
}
