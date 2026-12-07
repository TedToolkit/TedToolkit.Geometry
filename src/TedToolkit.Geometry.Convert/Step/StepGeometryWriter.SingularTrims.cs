// Adapts the edge and vertex bounds of SolidCore's solidcore-step/src/write/topology.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private sealed partial class BrepOutput
    {
        private void PrepareFaceLoops(int faceIndex)
        {
            var face = _record.Faces[faceIndex];
            ISurface3d? surface = null;
            foreach (var loop in face.Loops)
            foreach (var trim in _record.Loops[loop].Trims)
            {
                if (trim.Edge is int edge)
                {
                    var uses = _edgeUses[edge] ??= [];
                    if (uses.Count < 3)
                        uses.Add((faceIndex, trim));
                }
                else
                {
                    surface ??= face.Plane is { } plane
                        ? SurfaceConverter.ReadPlane(plane)
                        : SurfaceConverter.ReadSpline(face.Surface!);
                    if (!TrimLiftsToVertex(surface, trim, _record.Vertices[trim.SingularVertex!.Value]))
                        throw new ArgumentException("The singular trim does not lie at its recorded vertex.");
                }
            }
        }

        private static bool TrimLiftsToVertex(ISurface3d surface, TrimRecord trim, VertexRecord vertex)
        {
            var authored = TrimSpline(trim).Spline;
            var active = authored.Extract(new(authored.DomainStart, authored.DomainEnd));
            if (!active.TryToBSplineCurve(out var uv))
                return false;
            var pole = Read(vertex.Point);
            var tolerance = Math.Max(Math.Max(vertex.Tolerance, MinimumBrepDistanceUncertainty),
                3.552713678800501e-15 * pole.MaximumMagnitude);
            var bounds = Bounds2d.Empty;
            foreach (var point in uv.ControlPoints)
            {
                if (point.Z != 0)
                    return false;
                if (surface is PlanarSurface3d plane && !(plane.Evaluate(point.X, point.Y).OffsetFrom(pole).Length <= tolerance))
                    return false;
                bounds = bounds.Include(new(point.X, point.Y));
            }

            if (surface is not BSplineSurface spline)
                return true;
            var (min, max) = (bounds.Min, bounds.Max);
            var (u, v) = (bounds.U, bounds.V);
            var (uStart, uEnd) = spline.DomainU;
            var (vStart, vEnd) = spline.DomainV;
            if (!(uStart <= min.X && max.X <= uEnd && vStart <= min.Y && max.Y <= vEnd))
                return false;
            if (min == max)
                return spline.Evaluate(min.X, min.Y).OffsetFrom(pole).Length <= tolerance;

            // The trim's positive-weight convex hull lies in this UV rectangle. The extracted
            // patch's controls bound all its lifts, including the two isoparametric cases.
            scoped ReadOnlySpan<Point3d> controls;
            if (min.X == max.X)
                controls = spline.CreateIsoCurveAtU(min.X, v).ControlPoints;
            else if (min.Y == max.Y)
                controls = spline.CreateIsoCurveAtV(min.Y, u).ControlPoints;
            else
                controls = spline.Extract(bounds).ControlPoints;
            foreach (var control in controls)
                if (!(control.OffsetFrom(pole).Length <= tolerance))
                    return false;
            return true;
        }
    }
}
