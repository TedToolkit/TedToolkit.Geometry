// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the knife overflow fallback through incident face boundaries in SolidCore's fit_size.rs.

namespace TedToolkit.Geometry;

/// <summary>A knife-edge chamfer whose chord removes the entire solid.</summary>
/// <param name="SuggestedDistance">The smaller distance after the fit margin, when a bound is available.</param>
/// <param name="BodyLimit">The empty-part limit when it can be read from a uniform prism.</param>
/// <param name="LimitingFace">The face supplying the rail fit when the prism limit is unavailable.</param>
/// <param name="LimitingBoundary">The boundary edge on that face first reached by the rail, when found.</param>
public readonly record struct KnifeEdgeChamferOverflow(double? SuggestedDistance, KnifeEdgeChamferLimit? BodyLimit,
    BrepFaceId? LimitingFace, BrepEdgeId? LimitingBoundary);

public sealed partial class Brep
{
    /// <summary>Identifies a knife-edge chamfer that would leave no material and reports a smaller size when possible.</summary>
    /// <param name="edge">The straight knife edge between the tangent plane and circular cylinder.</param>
    /// <param name="distance">The requested positive equal distance in model units.</param>
    /// <param name="overflow">The fit from the body limit or the contact rails on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for locating the supports and their boundaries.</param>
    /// <returns>True when the chord's retained half-space contains no material of the body.</returns>
    /// <remarks>For a non-prismatic body, the fit comes from the first measured boundary that an incident rail reaches.
    /// The fit margin is applied to that distance before returning it.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, distance or tolerance is invalid.</exception>
    public bool TryFindKnifeEdgeChamferOverflow(BrepEdgeId edge, double distance, out KnifeEdgeChamferOverflow overflow,
        double tolerance = 1e-8)
    {
        ValidateKnifeChamferInputs(distance, tolerance);
        overflow = default;
        if (!TryReadKnifeChamferSite(edge, tolerance, out var site) || !IsManifoldSolid || site.ReadChord(distance) is not { } chord)
            return false;
        if (TryReadKnifeChamferPrism(site, tolerance, out _, out var limit))
        {
            if (distance < limit.EmptyAtDistance)
                return false;
            overflow = new(limit.SuggestedDistance, limit, null, null);
            return true;
        }
        if (!KnifeChordDiscardsBody(site, chord, tolerance))
            return false;
        try
        {
            var fit = MeasureKnifeRailLimit(edge, site, distance, Math.Max(tolerance, site.EdgeZone));
            overflow = fit is { } bound
                ? new(Math.Max(0, bound.Distance - 1000 * site.EdgeZone), null, bound.Face, bound.Edge)
                : default;
            return true;
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            // The empty half-space proof stands if a boundary curve cannot be evaluated for a fit.
            return true;
        }
    }

    private bool KnifeChordDiscardsBody(KnifeChamferSite site, KnifeChord chord, double tolerance)
    {
        foreach (var face in Faces)
        {
            var padding = tolerance + KnifeFaceDeviation(face);
            foreach (var point in face.Surface.ControlPoints)
            {
                var local = site.Frame.ToLocal(point);
                var rounding = 64 * 2.220446049250313e-16 * (point.MaximumMagnitude + site.Frame.Origin.MaximumMagnitude + chord.Pivot.Y);
                if (!(chord.SignedDistance(new(local.X, local.Y)) < -padding - rounding))
                    return false;
            }
        }
        return true;
    }

    private static double KnifeFaceDeviation(BrepFace face) =>
        face.ProceduralBlend?.FormDeviationBound ?? face.ProceduralSweep?.FormDeviationBound ?? 0;

    private KnifeRailBound? MeasureKnifeRailLimit(BrepEdgeId tip, KnifeChamferSite site, double requested, double tolerance)
    {
        var guide = GetEdge(tip);
        var along = Math.Sign(site.Travel.Dot(site.Frame.ZAxis));
        var max = 2 * requested;
        var endClearance = site.Length * (1e-9 * (1 + guide.Interval.Length) / guide.Interval.Length);
        KnifeRailBound? result = null;
        foreach (var (face, planar) in new[] { (site.Plane, true), (site.Cylinder, false) })
        foreach (var id in GetFaceEdgeIds(face))
        {
            if (id == tip)
                continue;
            var edge = GetEdge(id);
            // The cap edges at the original rail endpoints do not bound its usable distance.
            if (edge.StartVertex == guide.StartVertex || edge.StartVertex == guide.EndVertex ||
                edge.EndVertex == guide.StartVertex || edge.EndVertex == guide.EndVertex)
                continue;
            var least = double.PositiveInfinity;
            var at = 0d;
            const int samples = 32;
            for (var i = 0; i <= samples; i++)
            {
                var station = i / (double)samples;
                var value = RadiusAt(station);
                if (value < least)
                    (least, at) = (value, station);
            }
            if (!double.IsFinite(least))
                continue;
            if (least > 0)
            {
                var a = Math.Max(0, at - 1d / samples);
                var b = Math.Min(1, at + 1d / samples);
                const double golden = .6180339887498948;
                var u = b - golden * (b - a);
                var v = a + golden * (b - a);
                var first = RadiusAt(u);
                var second = RadiusAt(v);
                for (var i = 0; i < 60; i++)
                {
                    if (first < second)
                    {
                        (b, v, second) = (v, u, first);
                        u = b - golden * (b - a);
                        first = RadiusAt(u);
                    }
                    else
                    {
                        (a, u, first) = (u, v, second);
                        v = a + golden * (b - a);
                        second = RadiusAt(v);
                    }
                }
                least = Math.Min(least, Math.Min(first, second));
            }
            if (result is null || least < result.Value.Distance)
                result = new(face, id, least);

            double RadiusAt(double fraction)
            {
                var point = site.Frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction),
                    fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right));
                var height = along * point.Z;
                if (!(height > endClearance && height < site.Length - endClearance) || point.X < -tolerance)
                    return double.PositiveInfinity;
                var r = site.Radius;
                double radius;
                if (planar)
                {
                    if (Math.Abs(point.Y) > tolerance)
                        return double.PositiveInfinity;
                    radius = (.5 * point.X / r) * (.5 * point.X);
                }
                else
                {
                    if (!(point.Y > 0 && point.Y < 2 * r) || Math.Abs(double.Hypot(point.X, point.Y - r) - r) > tolerance)
                        return double.PositiveInfinity;
                    radius = r * (point.Y / (2 * r - point.Y));
                }
                return radius > 0 && radius <= max ? radius : double.PositiveInfinity;
            }
        }
        return result;
    }

    private readonly record struct KnifeRailBound(BrepFaceId Face, BrepEdgeId Edge, double Distance);
}
