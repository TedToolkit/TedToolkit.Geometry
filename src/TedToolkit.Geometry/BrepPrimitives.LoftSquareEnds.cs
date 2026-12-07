// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts square ends and planar section layers in sweep/skin_ends.rs and primitive_creation/p3/construct.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Lofts closed planar section loops with one or both end tangents perpendicular to the section planes.</summary>
    /// <param name="sections">Two or more ordered planar regions, with corresponding outer and inner loops.</param>
    /// <param name="startWeight">The positive chord-speed multiplier at the first section, or null for a free tangent.</param>
    /// <param name="endWeight">The positive chord-speed multiplier at the final section, or null for a free tangent.</param>
    /// <param name="capEnds">Whether to attach planar end caps and return a solid.</param>
    /// <param name="modelTolerance">The positive model distance for region preparation and selecting the side of an end plane.</param>
    /// <param name="cancellationToken">Cancels section preparation and loft construction.</param>
    /// <returns>The loft skin or capped solid.</returns>
    /// <remarks>The first tangent points toward the next region's centroid. The final tangent points away
    /// from the preceding centroid. Each loop of a section uses the same end direction.</remarks>
    /// <exception cref="ArgumentException">The conditions, planar regions or neighboring centroids are invalid.</exception>
    /// <exception cref="ArithmeticException">A required curve or surface cannot be represented.</exception>
    public static Brep CreateLoftWithSquareEnds(ReadOnlySpan<ImmutableArray<ICurve3d>> sections, double? startWeight = null,
        double? endWeight = null, bool capEnds = true, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        if (sections.Length is < 2 or > 1000)
            throw new ArgumentOutOfRangeException(nameof(sections));
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (startWeight is null && endWeight is null ||
            startWeight is double w0 && !(w0 > 0 && double.IsFinite(w0)) ||
            endWeight is double w1 && !(w1 > 0 && double.IsFinite(w1)))
            throw new ArgumentException("Supply a positive finite weight for at least one loft end.");
        var input = new BSplineCurve[sections.Length][];
        var centers = new Point3d[sections.Length];
        for (var i = 0; i < input.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sections[i].IsDefaultOrEmpty || sections[i].Length > 1000)
                throw new ArgumentException("Each section requires a closed planar region.", nameof(sections));
            input[i] = ReadSweepProfile(sections[i].AsSpan(), modelTolerance);
            centers[i] = ReadLoftSectionCentroid(input[i], modelTolerance);
        }
        var profiles = new SweepProfile[sections.Length];
        for (var i = 0; i < profiles.Length; i++)
        {
            var toward = i == 0 ? centers[1].OffsetFrom(centers[0]) : centers[i].OffsetFrom(centers[i - 1]);
            var profile = PrepareSweepProfile(input[i], modelTolerance, _ => toward);
            if (profile.CapFrame is null || i > 0 && (!profile.RegionSizes.AsSpan().SequenceEqual(profiles[0].RegionSizes) ||
                !profile.LoopParents.AsSpan().SequenceEqual(profiles[0].LoopParents)))
                throw new ArgumentException("All loft sections must have corresponding planar regions and loops.", nameof(sections));
            profiles[i] = profile;
        }
        var start = SquareLoftTangent(startWeight, profiles[0].CapFrame!.Value, centers[1].OffsetFrom(centers[0]), modelTolerance);
        var end = SquareLoftTangent(endWeight, profiles[^1].CapFrame!.Value, centers[^1].OffsetFrom(centers[^2]), modelTolerance);
        var layers = JoinLoftLayers(profiles, modelTolerance, cancellationToken);
        var fitted = FitLayers([]);
        var planes = Array.ConvertAll(profiles, profile => new Plane3d(profile.CapFrame!.Value.Origin, profile.CapFrame.Value.ZAxis));
        if (LoftSlabParameters(planes, fitted, modelTolerance) is { } replanned)
        {
            try
            {
                fitted = FitLayers(replanned);
            }
            catch (Exception failure) when (failure is ArgumentException or ArithmeticException)
            {
                // Keep the chord-length fit if the plane-distance interpolation is singular.
            }
        }
        return BuildSquareEndLoft(profiles[0], profiles[^1], layers, fitted, capEnds, modelTolerance, cancellationToken);

        BSplineSurface[] FitLayers(ReadOnlySpan<double> sites)
        {
            var result = new BSplineSurface[layers.Length];
            for (var i = 0; i < layers.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                result[i] = BSplineSurface.CreateLoftWithEndTangents(layers[i].Sections, start, end, sites).Surface;
            }
            return result;
        }
    }

    private sealed record LoftLayer(BSplineCurve[] Sections, double[] Breaks);

    private static Point3d ReadLoftSectionCentroid(BSplineCurve[] curves, double tolerance)
    {
        var planar = CreateLinearSweep(curves, default, 0, capEnds: true, tolerance: tolerance);
        var area = 0d;
        var center = default(Point3d);
        for (var i = 0; i < planar.Faces.Length; i++)
        {
            if (!planar.TryGetFaceAreaCentroid(new(i), out var measure, 1e-9))
                throw new ArithmeticException("The loft section centroid could not be measured.");
            area += measure.Area;
            center = center.Along(measure.Centroid.OffsetFrom(center), measure.Area / area);
        }
        return area > 0 && double.IsFinite(area) && center.IsFinite
            ? center : throw new ArgumentException("A loft section must enclose a finite planar area.", nameof(curves));
    }

    private static LoftEndTangent? SquareLoftTangent(double? weight, Frame3d frame, Vector3d travel, double tolerance)
    {
        if (!weight.HasValue)
            return null;
        var side = frame.ZAxis.Dot(travel);
        if (!(Math.Abs(side) > tolerance && double.IsFinite(side)))
            throw new ArgumentException("The adjacent section's centroid lies in the constrained end plane.");
        return new(side > 0 ? frame.ZAxis : frame.ZAxis.Scale(-1), weight.Value);
    }

    private static LoftLayer[] JoinLoftLayers(SweepProfile[] profiles, double tolerance, CancellationToken cancellationToken)
    {
        var offsets = new int[profiles.Length];
        var result = new LoftLayer[profiles[0].LoopSizes.Length];
        for (var layer = 0; layer < result.Length; layer++)
        {
            var sections = new BSplineCurve[profiles.Length];
            var cuts = new SortedSet<double> { 0, 1 };
            var count = profiles[0].LoopSizes[layer];
            var sameCount = profiles.All(profile => profile.LoopSizes[layer] == count);
            for (var i = 0; i < profiles.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var profile = profiles[i];
                var width = profile.LoopSizes[layer];
                var pieces = new BSplineCurve[width];
                for (var j = 0; j < width; j++)
                    pieces[j] = profile.Edges[offsets[i] + j].Curve;
                offsets[i] += width;
                if (i > 0 && profile.CapFrame!.Value.ZAxis.Cross(profiles[i - 1].CapFrame!.Value.ZAxis).Length > 1e-12)
                    pieces = AlignLoftLoop(pieces, sections[i - 1], sameCount, tolerance, cancellationToken);
                var (curve, breaks) = JoinLoftLoop(pieces, sameCount, tolerance);
                sections[i] = curve;
                cuts.UnionWith(breaks);
            }
            result[layer] = new(sections, cuts.ToArray());
        }
        return result;
    }

    private static BSplineCurve[] AlignLoftLoop(BSplineCurve[] pieces, BSplineCurve previous, bool equalWidths,
        double tolerance, CancellationToken cancellationToken)
    {
        if (pieces.Length == 1)
        {
            var curve = pieces[0];
            var knots = curve.Knots.ToArray().Distinct().Where(knot => curve.DomainStart <= knot && knot <= curve.DomainEnd).ToArray();
            pieces = Enumerable.Range(1, knots.Length - 1).Select(i => curve.Extract(new(knots[i - 1], knots[i]))).ToArray();
            equalWidths = false;
        }
        var best = pieces;
        var least = double.PositiveInfinity;
        for (var shift = 0; shift < pieces.Length; shift++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var rotated = shift == 0 ? pieces : [.. pieces.AsSpan(shift), .. pieces.AsSpan(0, shift)];
            var (joined, _) = JoinLoftLoop(rotated, equalWidths, tolerance);
            var score = 0d;
            var at = 0d;
            foreach (var knot in joined.Knots)
            {
                if (knot <= at)
                    continue;
                var middle = double.Lerp(at, knot, .5);
                score += previous.Evaluate(knot).OffsetFrom(joined.Evaluate(knot)).LengthSquared +
                    previous.Evaluate(middle).OffsetFrom(joined.Evaluate(middle)).LengthSquared;
                at = knot;
            }
            if (score < least)
                (least, best) = (score, rotated);
        }
        return best;
    }

    private static (BSplineCurve Curve, double[] Breaks) JoinLoftLoop(BSplineCurve[] pieces, bool equalWidths, double tolerance)
    {
        var breaks = new double[pieces.Length + 1];
        var segments = new BSplineJoinSegment[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var interval = new ParameterInterval(piece.DomainStart, piece.DomainEnd);
            var width = equalWidths ? 1 : piece.MeasureArcLengthAbsolute(interval, tolerance * .1);
            if (!(width > 0 && double.IsFinite(width)))
                throw new ArgumentException("A section loop contains a zero-length segment.");
            breaks[i + 1] = breaks[i] + width;
            segments[i] = new(piece.Reparameterize(new(0, width)));
        }
        var joined = BSplineCurve.Join(segments) ?? throw new ArgumentException("The section loop's segments do not meet.");
        for (var i = 1; i < breaks.Length - 1; i++)
            breaks[i] /= breaks[^1];
        breaks[^1] = 1;
        return (joined.Reparameterize(new(0, 1)), breaks);
    }

    private static double[]? LoftSlabParameters(Plane3d[] planes, BSplineSurface[] surfaces, double tolerance)
    {
        if (planes.Length < 3)
            return null;
        var first = planes[0];
        var normal = first.Normal;
        var heights = new double[planes.Length];
        for (var i = 1; i < heights.Length; i++)
        {
            var section = planes[i];
            if (normal.Cross(section.Normal).Length > 1e-12)
                return null;
            heights[i] = section.Origin.OffsetFrom(first.Origin).Dot(normal);
        }
        var last = heights[^1];
        if (last == 0 || !double.IsFinite(last))
            return null;
        for (var i = 1; i < heights.Length; i++)
        {
            heights[i] /= last;
            if (!(heights[i] > heights[i - 1]))
                return null;
        }
        var lo = Math.Min(0, last) - tolerance;
        var hi = Math.Max(0, last) + tolerance;
        foreach (var surface in surfaces)
        foreach (var point in surface.ControlPoints)
        {
            var height = point.OffsetFrom(first.Origin).Dot(normal);
            if (!(lo <= height && height <= hi))
                return heights;
        }
        return null;
    }

    private static Brep BuildSquareEndLoft(SweepProfile start, SweepProfile end, LoftLayer[] layers,
        BSplineSurface[] fitted, bool capEnds, double tolerance, CancellationToken cancellationToken)
    {
        var surfaces = new List<BSplineSurface>();
        var loopSizes = new int[layers.Length];
        for (var i = 0; i < fitted.Length; i++)
        {
            var surface = fitted[i];
            var breaks = layers[i].Breaks;
            loopSizes[i] = breaks.Length - 1;
            for (var j = 1; j < breaks.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                surfaces.Add(breaks.Length == 2 ? surface : surface.Extract(new(0, breaks[j - 1], 1, breaks[j]))
                    .Reparameterize(new(0, 0, 1, 1)));
            }
        }
        var strips = surfaces.ToArray();
        var first = ReadSections(strips, atStart: true);
        var last = ReadSections(strips, atStart: false);
        var template = ReadSection(first, start);
        var boundary = new SolidBoundary();
        var initial = AddCurveSweepStation(boundary, template, first, tolerance);
        var final = AddCurveSweepStation(boundary, template, last, tolerance);
        AddCurveSweepBand(boundary, template, strips, initial, final);
        if (capEnds)
        {
            AddProfileCaps(boundary, template, template.CapFrame!.Value,
                Array.ConvertAll(initial.Edges, id => id!.Value), reverse: false, analytic: true);
            var lastProfile = ReadSection(last, end);
            AddProfileCaps(boundary, lastProfile, lastProfile.CapFrame!.Value,
                Array.ConvertAll(final.Edges, id => id!.Value), reverse: true, analytic: true);
        }
        var body = boundary.BuildSweep().PromotePlanarSkinWalls(strips.Length, cancellationToken);
        if (capEnds && !body.IsManifoldSolid)
            throw new InvalidOperationException("The loft did not form a capped solid.");
        return body;

        SweepProfile ReadSection(BSplineCurve[] curves, SweepProfile source)
        {
            var vertices = new Point3d[curves.Length];
            var edges = new ProfileEdge[curves.Length];
            var offset = 0;
            foreach (var size in loopSizes)
            {
                for (var j = 0; j < size; j++)
                {
                    var index = offset + j;
                    var curve = curves[index];
                    vertices[index] = curve.ControlPoints[0];
                    edges[index] = new(curve, index, offset + (j + 1) % size);
                }
                offset += size;
            }
            return source with { Vertices = vertices, Edges = edges, LoopSizes = loopSizes };
        }
    }
}
