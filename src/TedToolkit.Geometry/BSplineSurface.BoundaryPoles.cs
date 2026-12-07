// Adapts poles_within in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal BSplineSurface RepairBoundaryPoles(double tolerance, IReadOnlyList<Point3d> vertices)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return this;

        var uEnd = (ControlPointCountU - 1) * _countV;
        var vEnd = _countV - 1;
        var alongU = new ControlLine(0, _countV, ControlPointCountU);
        var alongV = new ControlLine(0, 1, _countV);
        var sides = new (ControlLine Line, SurfaceParameterAxis Along, double Across, bool Clamped)[]
        {
            (alongV, SurfaceParameterAxis.V, DomainU.Start, _knotsU[0] == DomainU.Start),
            (alongV with { First = uEnd }, SurfaceParameterAxis.V, DomainU.End, _knotsU[^1] == DomainU.End),
            (alongU, SurfaceParameterAxis.U, DomainV.Start, _knotsV[0] == DomainV.Start),
            (alongU with { First = vEnd }, SurfaceParameterAxis.U, DomainV.End, _knotsV[^1] == DomainV.End),
        };
        var fixedCorners = new Dictionary<int, Point3d>();
        var repairable = new bool[sides.Length];
        Point3d[]? repaired = null;
        for (var i = 0; i < sides.Length; i++)
        {
            var (line, along, across, clamped) = sides[i];
            if (!clamped || line.Spread(_controlPoints, _controlPoints[line.First], 2 * tolerance) > 2 * tolerance)
                continue;
            if (TryClassifyCollapsedIsocurve(along, across, out var collapsed) && collapsed)
            {
                // Preserve an already collapsed side when a neighboring side shares a corner.
                fixedCorners[line.First] = _controlPoints[line.First];
                fixedCorners[line.Last] = _controlPoints[line.Last];
            }
            else
                repairable[i] = true;
        }

        for (var i = 0; i < sides.Length; i++)
        {
            if (!repairable[i])
                continue;
            var (line, along, _, _) = sides[i];
            var firstFixed = fixedCorners.TryGetValue(line.First, out var first);
            var lastFixed = fixedCorners.TryGetValue(line.Last, out var last);
            if (firstFixed && lastFixed && first != last)
                continue;

            var pole = firstFixed ? first : lastFixed ? last : ChoosePole(line);
            if (line.Spread(_controlPoints, pole, tolerance) > tolerance || !HasWidth(along))
                continue;

            repaired ??= _controlPoints.ToArray();
            for (var j = 0; j < line.Count; j++)
                repaired[line.Index(j)] = pole;
            fixedCorners[line.First] = pole;
            fixedCorners[line.Last] = pole;
        }

        return repaired is null ? this : CreateUnclamped(DegreeU, DegreeV, repaired, KnotsU, KnotsV, Weights);

        Point3d ChoosePole(ControlLine line)
        {
            var best = double.PositiveInfinity;
            var nearest = default(Point3d);
            foreach (var vertex in vertices)
            {
                var farthest = line.Spread(_controlPoints, vertex, Math.Min(best, tolerance));
                if (farthest <= tolerance && farthest < best)
                    (best, nearest) = (farthest, vertex);
            }
            return best <= tolerance ? nearest : line.Center(_controlPoints);
        }

        bool HasWidth(SurfaceParameterAxis along)
        {
            var controls = repaired ?? _controlPoints;
            var wide = 10 * tolerance;
            var lastLine = along == SurfaceParameterAxis.U ? vEnd : uEnd;
            var firstLine = along == SurfaceParameterAxis.U ? alongU : alongV;
            var step = along == SurfaceParameterAxis.U ? 1 : _countV;
            for (var start = 0; start <= lastLine; start += step)
            {
                var line = firstLine with { First = start };
                if (line.Spread(controls, line.Center(controls), wide) > wide)
                    return true;
            }
            return false;
        }
    }

    private readonly record struct ControlLine(int First, int Stride, int Count)
    {
        internal int Last => Index(Count - 1);

        internal int Index(int offset) => First + Stride * offset;

        internal Point3d Center(Point3d[] controls)
        {
            // Sum offsets from the first control to retain small variations on translated surfaces.
            var origin = controls[First];
            var offset = default(Vector3d);
            for (var i = 1; i < Count; i++)
                offset = offset.Add(controls[Index(i)].OffsetFrom(origin).Divide(Count));
            return origin.Along(offset, 1);
        }

        internal double Spread(Point3d[] controls, Point3d center, double stop)
        {
            if (!center.IsFinite)
                return double.PositiveInfinity;
            var radius = 0d;
            for (var i = 0; i < Count && radius <= stop; i++)
                radius = Math.Max(radius, controls[Index(i)].OffsetFrom(center).Length);
            return radius;
        }
    }
}
