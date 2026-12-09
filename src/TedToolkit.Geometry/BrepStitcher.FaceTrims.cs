using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal static bool TrySplitFaceByPlanarLines(Brep source, BrepFaceId face,
        ReadOnlySpan<ICurve3d> cutters, double tolerance, CancellationToken cancellationToken,
        out (Brep Body, ImmutableArray<BrepTrimRegion> Regions)? cut, BrepPlanarFaceSplitTracking? tracking = null)
    {
        cut = null;
        if (PlanarImprintPatch.TryCreate(source, face) is not { } patch)
            return false;
        foreach (var cutter in cutters)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (cutter is not (LineSegment3d or Line3d or Polyline3d or BSplineCurve { Degree: 1 } or HomogeneousBSplineCurve { Degree: 1 }))
                return false;
            var range = new ParameterInterval(cutter.DomainStart, cutter.DomainEnd);
            var spline = BrepCurveGeometry.ToBoundedSpline(cutter, range, tolerance);
            if (spline.Degree != 1)
                return false;

            foreach (var control in spline.ControlPoints)
                if (Math.Abs(patch.Frame.ToLocal(control).Z) > tolerance)
                    return false;

            var previous = spline.DomainStart;
            foreach (var knot in spline.Knots)
            {
                if (knot <= previous || knot > spline.DomainEnd)
                    continue;
                var start = patch.Project(spline.Evaluate(previous));
                var end = patch.Project(spline.Evaluate(knot, SplineKnotSide.Left));
                var segment = new PlanarSegment(start, end);
                foreach (var interval in PlanarArrangement.Clip(segment, patch.Boundary, patch.Epsilon))
                    patch.Cuts.Add(new(segment.At(interval.Min), segment.At(interval.Max)));
                previous = knot;
            }
        }
        if (patch.Cuts.Count == 0)
            return true;

        var pieces = new PlanarArrangement(patch.Boundary, patch.Cuts, patch.Epsilon).Build(cancellationToken);
        if (pieces.Length < 2 || HasHangingVertex(pieces))
            return true;

        var patches = new Dictionary<BrepFaceId, PlanarImprintPatch> { [face] = patch };
        var cells = new Dictionary<BrepFaceId, PlanarArrangement.Cell[]> { [face] = pieces };
        Dictionary<BrepEdgeId, List<BrepEdgeId>>? edgePieces = tracking is null ? null : [];
        Dictionary<BrepEdgeId, BrepEdgeId>? compactedEdges = tracking is null ? null : [];
        Dictionary<BrepVertexId, BrepVertexId>? compactedVertices = tracking is null ? null : [];
        var split = InsertImprintVertices(source, patches, cells, preserveMatchedTrimParameters: true, edgePieces: edgePieces);
        var fragments = new List<(BrepFaceId Source, Point3d? Interior)>();
        var result = BuildImprintedBody(split, face, patches, cells, [], fragments, compactedEdges, compactedVertices);
        tracking?.Record(source, face, fragments, edgePieces!, compactedEdges!, compactedVertices!);
        var regions = ImmutableArray.CreateBuilder<BrepTrimRegion>(pieces.Length);
        for (var i = 0; i < fragments.Count; i++)
            if (fragments[i].Source == face && fragments[i].Interior is { } inside)
                regions.Add(new(new(i), inside));
        cut = (result.Body, regions.MoveToImmutable());
        return true;

        static bool HasHangingVertex(PlanarArrangement.Cell[] cells)
        {
            var neighbors = new Dictionary<Point2d, HashSet<Point2d>>();
            foreach (var cell in cells)
                foreach (var segment in PlanarArrangement.Segments(cell.Loops))
                {
                    Add(segment.Start, segment.End);
                    Add(segment.End, segment.Start);
                }
            return neighbors.Values.Any(adjacent => adjacent.Count == 1);

            void Add(Point2d point, Point2d neighbor)
            {
                if (!neighbors.TryGetValue(point, out var adjacent))
                    neighbors.Add(point, adjacent = []);
                adjacent.Add(neighbor);
            }
        }
    }
}
