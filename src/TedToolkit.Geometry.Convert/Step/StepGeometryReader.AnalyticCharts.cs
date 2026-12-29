// Adapts assembly/frames.rs and kernel::form::edge_on in solidcore-step. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static void AlignAnalyticCharts(PreparedStepFace[][] shells, StepFaceTopology topology, double tolerance, bool solid)
    {
        var charts = new List<AnalyticFaceChart>();
        var locations = new List<(PreparedStepFace[] Shell, int Face)>();
        var incidence = new List<int>?[topology.Edges.Count];
        var fixedEdges = new bool[incidence.Length];
        for (var shellIndex = 0; shellIndex < shells.Length; shellIndex++)
        {
            var shell = shells[shellIndex];
            var sided = ConfirmSectorSides(shell, topology, tolerance, cavity: solid && shellIndex > 0);
            for (var i = 0; i < shell.Length; i++)
            {
                var face = shell[i];
                var bounds = topology.ExpandEdgeUses(face.Bounds);
                var edges = bounds.Edges.SelectMany(loop => loop).Select(use => use.Edge).Distinct();
                if (face.Surface is CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d or PlacedRevolutionSurface3d)
                {
                    var label = AnalyticLabel(face.Id, face.Surface);
                    var domain = default(Bounds2d);
                    var movable = face.Seam is null && bounds.Vertices.Count == 0 && bounds.Edges.Count != 0 &&
                        TryMeasureAnalyticFace(label, bounds, topology, tolerance, out domain, sided.Contains(i)) &&
                        domain.Width <= SurfaceSplineForm.MaximumSingleTurn;
                    foreach (var edge in edges)
                    {
                        if (topology.Edges[edge].CurveLabel is not CircleRecord)
                            continue;
                        (incidence[edge] ??= []).Add(charts.Count);
                        fixedEdges[edge] |= !movable;
                    }
                    // A face with a seam plan still constrains the shared grid. Its
                    // domain is left empty so the alignment keeps that group fixed.
                    charts.Add(new(label, movable ? domain : default));
                    locations.Add((shell, i));
                }
                else if (face.Surface is not PlanarSurface3d)
                {
                    foreach (var edge in edges)
                        fixedEdges[edge] = true;
                }
            }
        }

        var circles = new List<SharedCircularEdge>();
        for (var edge = 0; edge < incidence.Length; edge++)
            if (incidence[edge] is { } uses)
                circles.Add(new((Circle3d)BrepConverter.ReadCurve(topology.Edges[edge].CurveLabel!), uses));
        var aligned = SurfaceChartAlignment.Align(charts, circles, tolerance);
        for (var i = 0; i < aligned.Length; i++)
        {
            if (!(aligned[i].Domain.MinimumLength > 0))
                continue;
            var (shell, index) = locations[i];
            shell[index] = shell[index] with { Chart = aligned[i] };
        }

        for (var i = 0; i < incidence.Length; i++)
        {
            if (fixedEdges[i] || incidence[i] is not { } uses)
                continue;
            var edge = topology.Edges[i];
            var circle = (Circle3d)BrepConverter.ReadCurve(edge.CurveLabel!);
            var adjacent = uses.Select(index => aligned[index]).ToArray();
            if (!SurfaceChartAlignment.TryAlignCircle(circle, adjacent, tolerance, out var relabeled, out var shift) ||
                Math.Abs(shift) <= 1e-12)
                continue;

            // Recover the angle interval before moving it to the replacement quarter grid.
            var first = ConicSplineForm.AngleAtParameter(edge.Start) + shift;
            var last = ConicSplineForm.AngleAtParameter(edge.End) + shift;
            var replacement = BrepConverter.WithAnalyticEdgeForm(edge with
            {
                Curve = BrepConverter.WriteCurve(relabeled),
                CurveLabel = null,
                Start = first,
                End = last,
            });
            topology.ReplaceCircleForm(i, replacement);
        }
    }

    private sealed partial class StepFaceTopology
    {
        internal void ReplaceCircleForm(int index, EdgeRecord edge)
        {
            Edges[index] = edge;
            Modeled[index] = new(BrepConverter.ReadCurve(edge.Curve), new(edge.Start, edge.End));
        }
    }
}
