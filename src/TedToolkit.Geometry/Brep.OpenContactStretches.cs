// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open_stretches in query/edge_contacts.rs in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds the stretches of a straight contact run whose adjacent space this body leaves open.</summary>
    /// <param name="run">The finite, nonzero segment, its endpoint gaps, and a finite nonzero air direction.</param>
    /// <param name="tolerance">The positive, finite minimum length for returning an open stretch.</param>
    /// <returns>Open stretches in run order, with the gaps interpolated from the original run.</returns>
    /// <remarks>The body tolerance controls face intersections and classification. If a stretch lies on the body,
    /// the query checks two body tolerances into the air direction. Material on that side blocks the stretch.
    /// Thin blocked stretches are preserved when neighboring open stretches are joined.</remarks>
    /// <exception cref="ArgumentException">A run endpoint, gap, or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The body's boundaries or material cannot be resolved on the run.</exception>
    public BrepOpenContactStretch[] FindOpenContactStretches(BrepContactRun run, double tolerance = DefaultTolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!double.IsFinite(run.StartGap) || !double.IsFinite(run.EndGap) ||
            !run.AirDirection.TryNormalizeDirection(out var air))
            throw new ArgumentException("Finite gaps and an air direction of nonzero length are required.", nameof(run));
        var segment = run.Segment;
        var along = segment.End.OffsetFrom(segment.Start);
        if (!segment.Start.IsFinite || !segment.End.IsFinite ||
            !along.TryGetLengthAndDirection(out var length, out _) || length < Line3d.EffectiveZero || !double.IsFinite(length))
            throw new ArgumentException("A finite run at least 1e-12 long is required.", nameof(run));

        var zone = Tolerance;
        var preparation = PrepareRayQueries();
        var cuts = new SortedSet<double> { 0, 1 };
        foreach (var hit in preparation.FindFaceHits(segment.Start, along))
        {
            var parameter = hit.Distance / length;
            if (0 < parameter && parameter < 1)
                cuts.Add(parameter);
        }

        var result = new List<BrepOpenContactStretch>();
        double? start = null;
        var lower = 0d;
        foreach (var upper in cuts)
        {
            if (upper == lower)
                continue;
            var mid = segment.Evaluate((lower + upper) / 2);
            var material = IsContactMaterial(mid);
            var open = material == false || (material is null && IsContactMaterial(mid.Along(air, 2 * zone)) == false);
            if (open)
                start ??= lower;
            else if (start is { } openStart)
            {
                AddStretch(openStart, lower);
                start = null;
            }
            lower = upper;
        }
        if (start is { } remaining)
            AddStretch(remaining, 1);
        return result.ToArray();

        bool? IsContactMaterial(Point3d point)
        {
            var classification = ClassifyPoint(point, tolerance: zone, bodyTolerance: 0);
            if (classification.Region is { } region)
                return !GetRegion(region).IsVoid;
            if (classification.Location == BrepPointLocation.Undetermined)
                throw new ArithmeticException("An open contact query could not classify the body's material.");
            return null;
        }

        void AddStretch(double a, double b)
        {
            if ((b - a) * length > tolerance)
                result.Add(new(new(a, b), new(new(segment.Evaluate(a), segment.Evaluate(b)),
                    double.Lerp(run.StartGap, run.EndGap, a), double.Lerp(run.StartGap, run.EndGap, b), run.AirDirection)));
        }
    }
}
