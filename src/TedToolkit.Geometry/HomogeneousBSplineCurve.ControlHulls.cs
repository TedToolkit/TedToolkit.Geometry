namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    internal void VisitControlHulls(ParameterInterval interval, bool reversed, CurveControlHullVisitor visit)
    {
        var points = new Point3d[Degree + 1];
        VisitBezierSpans(interval, reversed, (controls, _) => VisitProjectedBezierPieces(controls, (piece, _) => Emit(piece)));

        void Emit(ProjectiveControl[] controls)
        {
            for (var i = 0; i < controls.Length; i++)
            {
                var point = controls[i];
                points[i] = new(point.X.Divide(point.Weight).ToDouble(), point.Y.Divide(point.Weight).ToDouble(),
                    point.Z.Divide(point.Weight).ToDouble());
                if (!points[i].IsFinite)
                    throw new ArithmeticException("A Cartesian control of the projected hull exceeds the finite range.");
            }
            visit(points);
        }
    }
}
