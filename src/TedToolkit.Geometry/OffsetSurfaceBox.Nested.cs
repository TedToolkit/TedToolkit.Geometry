// Extends the offset lift bound to intermediate oriented normals as evaluated by SolidCore STEP.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class OffsetSurfaceBox
{
    private bool TryResolveDistance(BlendSupportPatch? cell, Interval u, Interval v, out Interval distance)
    {
        distance = _layers.First;
        if (!_layers.IsNested)
            return true;
        return Read(WithUnitRate(u), v, out var pu, out var nu) &&
            Read(u, WithUnitRate(v), out var pv, out var nv) &&
            _layers.TryResolve(pu, nu, pv, nv, out distance);

        bool Read(IntervalTaylor s, IntervalTaylor t, out IntervalTaylorVector point, out IntervalTaylorVector normal) =>
            cell is null ? TryReadRadial(new(s, t, default), true, out point, out normal) :
                cell.TryRead(s, t, out point, out normal);
    }

    private static IntervalTaylor WithUnitRate(Interval value)
    {
        IntervalTaylor result = value;
        result[1] = 1;
        return result;
    }

    private readonly record struct OffsetLayers(double First, double[]? Outer)
    {
        internal bool HasOffset => First != 0;
        internal bool IsNested => Outer is not null;

        internal static OffsetLayers Read(OffsetSurface3d offset, out ISurface3d basis, out OffsetBasisExtension? extension)
        {
            List<double>? distances = null;
            while (offset.Basis is OffsetSurface3d inner)
            {
                if (offset.Distance != 0)
                    (distances ??= []).Add(offset.Distance);
                offset = inner;
            }
            basis = offset.Basis;
            extension = offset.BasisExtension;
            if (distances is null)
                return new(offset.Distance, null);
            if (offset.Distance != 0)
                distances.Add(offset.Distance);
            distances.Reverse();
            return new(distances[0], distances.Count > 1 ? distances.GetRange(1, distances.Count - 1).ToArray() : null);
        }

        internal bool TryResolve(IntervalTaylorVector pointU, IntervalTaylorVector normalU,
            IntervalTaylorVector pointV, IntervalTaylorVector normalV, out Interval distance)
        {
            distance = First;
            var u = pointU.Read(1);
            var v = pointV.Read(1);
            var nu = normalU.Read(1);
            var nv = normalV.Read(1);
            var normal = normalU.Read(0);
            foreach (var step in Outer!)
            {
                // A regular parallel surface's oriented normal is the source
                // normal times the sign of its two displaced tangents.
                var alignment = (u + nu * distance).Cross(v + nv * distance).Dot(normal);
                if (alignment.Low > 0)
                    distance += step;
                else if (alignment.High < 0)
                    distance -= step;
                else
                    return false;
            }
            return double.IsFinite(distance.Magnitude);
        }
    }
}
