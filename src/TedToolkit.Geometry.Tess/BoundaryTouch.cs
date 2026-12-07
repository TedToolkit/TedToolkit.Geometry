// Adapts touch and inside_out in SolidCore's solidcore-tess/src/mesher/mod.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal static class BoundaryTouch
{
    internal static bool TryProject(Point3d point, Point3d start, Point3d end, double tolerance,
        out double fraction, out double distance)
    {
        var chord = end.OffsetFrom(start);
        var length = chord.Length;
        fraction = default;
        distance = default;
        if (!(length > 0 && double.IsFinite(length)) || point == start || point == end)
            return false;

        var axis = chord.Divide(length);
        var offset = point.OffsetFrom(start);
        var along = offset.Dot(axis);
        fraction = along / length;
        distance = offset.Subtract(axis.Scale(along)).Length;
        return fraction > 0 && fraction < 1 && distance <= tolerance;
    }

    internal static bool WouldFoldLoop(int count, int chord, int node, double tolerance,
        Func<int, Point2d> parameter, Func<int, Point3d> position)
    {
        var winding = ChartArea(0, count - 1);
        return IsReversed((chord + 1) % count, node) || IsReversed(node, chord);

        bool IsReversed(int first, int last)
        {
            var area = ChartArea(first, last);
            if (!(area != 0 && winding != 0 && (area > 0) != (winding > 0)))
                return false;

            var origin = position(first);
            var previous = origin;
            var areaVector = default(Vector3d);
            var perimeter = 0d;
            for (var i = first; i != last;)
            {
                i = (i + 1) % count;
                var next = position(i);
                areaVector = areaVector.Add(previous.OffsetFrom(origin).Cross(next.OffsetFrom(origin)));
                perimeter += next.OffsetFrom(previous).Length;
                previous = next;
            }
            perimeter += origin.OffsetFrom(previous).Length;
            return perimeter > 0 && areaVector.Length / perimeter > tolerance;
        }

        double ChartArea(int first, int last)
        {
            var origin = parameter(first);
            var previous = origin;
            var area = 0d;
            for (var i = first; i != last;)
            {
                i = (i + 1) % count;
                var next = parameter(i);
                area += (previous.X - origin.X) * (next.Y - origin.Y) - (previous.Y - origin.Y) * (next.X - origin.X);
                previous = next;
            }
            return area;
        }
    }
}
