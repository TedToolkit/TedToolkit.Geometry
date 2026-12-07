// Adapts the straight-section case of SolidCore's blend/fillet_geom/tangent_end_rib.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryFitTangentCylindricalChamfer(Brep body, BrepVertexId vertex, CylinderSurface3d cylinder,
        BSplineSurface cap, BSplineSurface chamfer, BrepEdgeUse first, BrepEdgeUse second, double tolerance,
        [NotNullWhen(true)] out CylinderPlaneIntersectionCurve? section)
    {
        section = null;
        if (!AffineSurfaceChart.TryCreate(chamfer, out var chart) ||
            !TryReadOpenIsoTrim(cap, first.ParameterCurve, out var a, out var b) ||
            !TryReadOpenIsoTrim(cap, second.ParameterCurve, out var c, out var d))
            return false;
        var plane = OpenBlendPlane(chart);
        var normal = chart.Frame.ZAxis;
        var axis = cylinder.Frame.ZAxis;
        var firstEdge = body.GetEdge(first.Edge);
        var far = firstEdge.StartVertex == vertex ? firstEdge.EndVertex!.Value : firstEdge.StartVertex!.Value;
        var generatorFirst = body.GetVertex(far).Point.OffsetFrom(body.GetVertex(vertex).Point).Cross(axis).Length <= tolerance;
        var (seam, farSeam, arc, farArc) = generatorFirst ? (a, b, c, d) : (c, d, a, b);
        var arcEdge = body.GetEdge(generatorFirst ? second.Edge : first.Edge);
        if (arcEdge.EndVertex == vertex)
            (arc, farArc) = (farArc, arc);
        var angularU = arc.Y == farArc.Y;
        if ((angularU ? seam.X != farSeam.X : seam.Y != farSeam.Y))
            return false;
        var domain = cap.ActiveSurfaceBounds;
        var angular = angularU ? domain.U : domain.V;
        var axial = angularU ? domain.V : domain.U;
        var start = SnapOpenParameter(angularU ? seam.X : seam.Y, angular, angularU ? cap.KnotsU : cap.KnotsV);
        var finish = angularU ? farArc.X : farArc.Y;
        var height = angularU ? arc.Y : arc.X;
        var bounds = new ParameterInterval(start, finish);
        if (!(bounds.Length > 0))
            return false;
        var arcOnCap = angularU ? cap.CreateIsoCurveAtV(height, bounds) : cap.CreateIsoCurveAtU(height, bounds);
        var roots = arcOnCap.IntersectPlane(new Plane3d(plane.Origin, normal), coplanarTolerance: tolerance / 16);
        if (roots.Length != 1 || roots[0].Parameters.Length != 0)
            return false;
        var clip = new ParameterInterval(start, roots[0].Parameters.Midpoint);
        if (!(clip.Length > 0 && clip.Length < bounds.Length))
            return false;
        var ring = arcOnCap.Extract(clip);
        var ruling = EvaluateAt(axial.Max).OffsetFrom(EvaluateAt(axial.Min)).Divide(axial.Length);
        if (!ruling.TryNormalizeDirection(out var direction) || direction.Cross(axis).Length > AngularRoundoff)
            return false;
        section = SurfaceIntersections.FitCylindricalRulingSection(ring, height, ruling, angularU, plane, normal, tolerance / 4);
        return true;

        Point3d EvaluateAt(double parameter) => angularU ? cap.Evaluate(start, parameter) : cap.Evaluate(parameter, start);
    }
}
