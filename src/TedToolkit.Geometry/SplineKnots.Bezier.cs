namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    internal static (List<double> Breaks, List<int> FirstControls, List<double> Insertions) PlanBezierRefinement(
        ReadOnlySpan<double> clampedKnots, int degree, int maximumInsertions)
    {
        var end = clampedKnots.Length - degree - 1;
        var breaks = new List<double> { clampedKnots[0] };
        var offsets = new List<int> { 0 };
        var insertions = new List<double>();
        for (var i = degree + 1; i < end;)
        {
            var knot = clampedKnots[i];
            var next = i + 1;
            while (next < end && clampedKnots[next] == knot)
                next++;
            breaks.Add(knot);
            var multiplicity = next - i;
            offsets.Add(offsets[^1] + Math.Max(degree, multiplicity));
            var missing = degree - multiplicity;
            if (missing > maximumInsertions - insertions.Count)
                throw new ArgumentException("The refined Bézier control grid exceeds array capacity.");
            for (var slot = 0; slot < missing; slot++)
                insertions.Add(knot);
            i = next;
        }
        breaks.Add(clampedKnots[^1]);
        return (breaks, offsets, insertions);
    }
}
