namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal void VisitControlHulls(ParameterInterval interval, bool reversed, CurveControlHullVisitor visit)
    {
        var curve = RefinePointQuerySpans(interval);
        // One subdivision tightens a single quadratic or cubic hull as in the native curve bounds.
        if (curve._controlPoints.Length == Degree + 1 && Degree is 2 or 3)
        {
            var midpoint = interval.Min + interval.Length / 2;
            if (interval.Min < midpoint && midpoint < interval.Max)
            {
                var (left, right) = curve.Split(midpoint);
                Emit(reversed ? right._controlPoints : left._controlPoints, reversed, visit);
                Emit(reversed ? left._controlPoints : right._controlPoints, reversed, visit);
                return;
            }
        }

        var first = Degree;
        var last = curve._controlPoints.Length - 1;
        var buffer = reversed ? new Point3d[Degree + 1] : [];
        for (var position = first; position <= last; position++)
        {
            var index = reversed ? last - (position - first) : position;
            if (curve._knots[index] == curve._knots[index + 1])
                continue;
            var controls = curve._controlPoints.AsSpan(index - Degree, Degree + 1);
            if (reversed)
            {
                controls.CopyTo(buffer);
                buffer.AsSpan().Reverse();
                visit(buffer);
            }
            else
                visit(controls);
        }

        static void Emit(ReadOnlySpan<Point3d> points, bool reversed, CurveControlHullVisitor visit)
        {
            if (reversed)
            {
                var reversedPoints = points.ToArray();
                Array.Reverse(reversedPoints);
                visit(reversedPoints);
            }
            else
                visit(points);
        }
    }
}
