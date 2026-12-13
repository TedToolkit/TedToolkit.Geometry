namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool HasFixedPlanarPolylineTrims(BrepEdgeId id, BrepEdge edge, Polyline3d polyline,
            ReadOnlySpan<BrepEdgeUseReference> uses, ReadOnlySpan<FixedPolylineStation> stations)
        {
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                if (face is not { Plane: { } plane, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, OffsetDefinition: null } ||
                    face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPoints.Length: 4, Weights.IsEmpty: true } form)
                    return false;
                var chart = form.ActiveSurfaceBounds;
                if (face.ModeledDomain is { } modeled && modeled != chart)
                    return false;
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
                if (trim.Edge != id || !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;

                var reach = body.Tolerance;
                if (face.Tolerance > 0)
                    reach = Math.Min(reach, face.Tolerance);
                if (edge.Tolerance > 0)
                    reach = Math.Min(reach, edge.Tolerance);
                var room = ((RoundedInterval)reach).TightSubtract(Brep.BoundEdgeTrimPlaneForm(plane, form)).Low;
                if (!(room >= 0 && double.IsFinite(room)) ||
                    !Brep.TryBoundPlanarPolylineTrim(polyline, trim.ParameterCurve, plane, chart, edge.Interval, room, out _) ||
                    !FixedPolylineStationsAreDistinct(polyline, trim.ParameterCurve, stations))
                    return false;
            }
            return true;
        }

        private bool FixedPolylineStationsAreDistinct(Polyline3d polyline, ICurve3d trim,
            ReadOnlySpan<FixedPolylineStation> stations)
        {
            var lastUv = ReadAuthoredGuideUv(trim, stations[0].Parameter);
            var lastPoint = ReadFixedPolylinePosition(polyline, stations[0]);
            foreach (var station in stations[1..])
            {
                var uv = ReadAuthoredGuideUv(trim, station.Parameter);
                var point = ReadFixedPolylinePosition(polyline, station);
                if (uv == lastUv || point == lastPoint)
                    return false;
                lastUv = uv;
                lastPoint = point;
            }
            return true;
        }

        private IEnumerable<FixedPolylineStation> ReadFixedPolylineStations(BrepEdge edge, double nextCorner)
        {
            var interval = edge.Interval;
            // Merge the authored segment breaks into the requested fixed stations.
            for (var i = 0; i <= curvedEdgeSegments; i++)
            {
                var parameter = interval.Evaluate((double)i / curvedEdgeSegments);
                while (nextCorner < interval.Max && nextCorner < parameter)
                    yield return new(nextCorner++, null, true);
                if (nextCorner < interval.Max && parameter == nextCorner)
                    yield return new(nextCorner++, null, true);
                else
                {
                    var vertex = i == 0 ? edge.StartVertex : i == curvedEdgeSegments ? edge.EndVertex : null;
                    yield return new(parameter, vertex, false);
                }
            }
        }

        private Point3d ReadFixedPolylinePosition(Polyline3d polyline, FixedPolylineStation station) =>
            station.Vertex is { } vertex ? body.GetVertex(vertex).Point :
            station.IsCorner ? polyline.Points[(int)station.Parameter] : polyline.Evaluate(station.Parameter);

        private readonly record struct FixedPolylineStation(double Parameter, BrepVertexId? Vertex, bool IsCorner);
    }
}
