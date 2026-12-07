using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal readonly record struct CertifiedDistancePatch(RoundedSplineControl[] Controls, int DegreeU, int DegreeV);

public sealed partial class BSplineSurface
{
    internal static double GetCertifiedDistanceLowerBound(IEnumerable<CertifiedDistancePatch> source, double requestedLowerBound)
    {
        var queue = new PriorityQueue<(CertifiedDistancePatch Patch, double Scale), double>();
        foreach (var patch in source)
        {
            var scale = 0d;
            foreach (var control in patch.Controls)
            {
                var (x, y, z) = ReadDistanceControl(control);
                scale = Math.Max(scale, Math.Max(x.Magnitude, Math.Max(y.Magnitude, z.Magnitude)));
            }
            // Keep reciprocal normalization representable even for subnormal coordinates.
            scale = Math.Max(Math.ScaleB(1d, -1022), scale);
            var normalized = Array.ConvertAll(patch.Controls,
                control => new RoundedSplineControl(control.X / scale, control.Y / scale, control.Z / scale, control.Weight));
            Enqueue(patch with { Controls = normalized }, scale, 0);
        }

        var made = queue.Count;
        while (queue.TryDequeue(out var entry, out var lower))
        {
            var (patch, scale) = entry;
            if (lower >= requestedLowerBound || made > DistancePatchLimit - 4 || patch.DegreeU + patch.DegreeV == 0)
                return lower;

            var (left, right) = Split(patch.Controls, patch, alongU: true);
            var (lowerLeft, upperLeft) = Split(left, patch, alongU: false);
            var center = ReadDistanceControl(lowerLeft[^1]);
            if ((ReadDistanceLength(center) * scale).High < requestedLowerBound)
                return lower;
            Add(lowerLeft);
            if (upperLeft is not null)
                Add(upperLeft);
            if (right is not null)
            {
                var (lowerRight, upperRight) = Split(right, patch, alongU: false);
                Add(lowerRight);
                if (upperRight is not null)
                    Add(upperRight);
            }

            void Add(RoundedSplineControl[] controls)
            {
                Enqueue(patch with { Controls = controls }, scale, lower);
                made++;
            }
        }
        throw new ArithmeticException("The search rectangle has no certified surface patches.");

        void Enqueue(CertifiedDistancePatch patch, double scale, double parentBound)
        {
            var box = ReadDistanceHullBound(patch.Controls);
            queue.Enqueue((patch, scale), Math.Max(parentBound, ((Interval)box * scale).Low));
        }

        static (RoundedSplineControl[] First, RoundedSplineControl[]? Second) Split(
            RoundedSplineControl[] controls, CertifiedDistancePatch patch, bool alongU) =>
            (alongU ? patch.DegreeU : patch.DegreeV) == 0
                ? (controls, null) : BisectControlGrid(controls, patch.DegreeU, patch.DegreeV, alongU);
    }
}
