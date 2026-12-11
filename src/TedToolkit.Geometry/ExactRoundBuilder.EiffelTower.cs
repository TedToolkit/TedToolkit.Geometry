// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cross_section and EiffelTowerCrossSectionFsg::create_surface in blend/fillet_custom_solver.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Builds a ruled Eiffel-tower fillet through the two end sections of parallel, oriented line-segment rails.</summary>
    /// <param name="firstRail">The first nonrational degree-one segment.</param>
    /// <param name="secondRail">The second nonrational degree-one segment, covering the first rail's parameter interval.</param>
    /// <param name="stations">The two solver positions at each end, in rail traversal order.</param>
    /// <param name="tolerance">The model-space distance below which the rails meet in a point section.</param>
    /// <param name="surface">The rational fillet form on the first rail's interval in U and [0,1] in V.</param>
    /// <returns>True when the sections and the ruled surface can be constructed.</returns>
    public static bool TryCreateEiffelTowerRuledSurface(BSplineCurve firstRail, BSplineCurve secondRail,
        ReadOnlySpan<(Point3d First, Point3d Second)> stations, double tolerance, [NotNullWhen(true)] out BSplineSurface? surface)
    {
        ArgumentNullException.ThrowIfNull(firstRail);
        ArgumentNullException.ThrowIfNull(secondRail);
        surface = null;
        if (stations.Length != 2 || secondRail.DomainStart > firstRail.DomainStart || secondRail.DomainEnd < firstRail.DomainEnd ||
            !ReadSegment(firstRail, out var first) || !ReadSegment(secondRail, out var second) || first.AngleTo(second) >= 1e-6)
            return false;
        try
        {
            if (!TryCreateEiffelTowerSection(firstRail.ControlPoints[0], secondRail.Evaluate(firstRail.DomainStart),
                    stations[0].First, stations[0].Second, tolerance, out var start) ||
                !TryCreateEiffelTowerSection(firstRail.ControlPoints[1], secondRail.Evaluate(firstRail.DomainEnd),
                    stations[1].First, stations[1].Second, tolerance, out var end))
                return false;
            surface = BSplineSurface.CreateRuled(start, end, SurfaceParameterAxis.U)
                .Reparameterize(new(firstRail.DomainStart, 0, firstRail.DomainEnd, 1));
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        static bool ReadSegment(BSplineCurve rail, out Vector3d direction)
        {
            direction = default;
            return rail.Degree == 1 && rail.ControlPoints.Length == 2 && rail.IsClamped &&
                (rail.Weights.IsEmpty || rail.Weights[0] == rail.Weights[1]) &&
                rail.ControlPoints[1].OffsetFrom(rail.ControlPoints[0]).TryUnitize(out direction);
        }
    }

    /// <summary>Builds the section of a two-radius fillet from its two rail points and the solver positions of its two centers.</summary>
    /// <remarks>The first arc starts at the first rail. Its final radial line and the bisector of the remaining chord
    /// locate the second center. Coincident rails within tolerance collapse to the first solver position.</remarks>
    public static bool TryCreateEiffelTowerSection(Point3d firstRail, Point3d secondRail, Point3d firstCenter,
        Point3d secondPosition, double tolerance, [NotNullWhen(true)] out BSplineCurve? section)
    {
        section = null;
        if (!firstRail.IsFinite || !secondRail.IsFinite || !firstCenter.IsFinite || !secondPosition.IsFinite ||
            !(double.IsFinite(tolerance) && tolerance >= 0))
            return false;
        var chord = secondRail.OffsetFrom(firstRail);
        if (chord.Length < tolerance)
        {
            section = new LineSegment3d(firstCenter, firstCenter).ToBSplineCurve();
            return true;
        }
        var radial = firstRail.OffsetFrom(firstCenter);
        if (!radial.TryUnitize(out var x))
            return false;
        var cross = radial.Cross(chord);
        if (!cross.IsFinite)
            return false;
        cross.TryUnitize(out var normal); // The native fallback for a zero cross product is +Z.
        var firstAngle = OrientedAngle(normal, radial, secondPosition.OffsetFrom(firstCenter));
        if (!Frame3d.TryCreate(firstCenter, x, normal.Cross(x), out var placement))
            return false;
        try
        {
            // N_CreateCircArc treats equal angles as a full turn (including a projected zero vector).
            const double fullTurnTolerance = 1e-6 * Math.PI / 180;
            var sweep = Math.Abs(firstAngle) < fullTurnTolerance ? Math.Tau : firstAngle < 0 ? Math.Tau + firstAngle : firstAngle;
            var first = new CircularArc3d(new(placement, radial.Length), 0, sweep).ToBSplineCurve();
            var join = first.ControlPoints[^1];
            var remainder = secondRail.OffsetFrom(join);
            if (!normal.Cross(remainder).TryUnitize(out var bisector))
                return false;
            var middle = join.Along(remainder, .5);
            Span<Point3d> hits = stackalloc Point3d[2];
            var hitCount = new LineSegment3d(join, firstCenter).Intersect(
                new(middle, middle.Along(bisector, radial.Length)), hits, 1e-8);
            if (hitCount != 1)
                return false;
            var axis = join.OffsetFrom(hits[0]);
            var lastAngle = OrientedAngle(normal, axis, secondRail.OffsetFrom(hits[0]));
            if (lastAngle <= 1e-6)
            {
                section = first;
                return true;
            }
            if (!axis.TryUnitize(out var axisUnit) || !Frame3d.TryCreate(hits[0], axisUnit, normal.Cross(axisUnit), out var secondFrame))
                return false;
            var last = new CircularArc3d(new(secondFrame, axis.Length), 0, lastAngle).ToBSplineCurve();
            section = first.JoinWith(last, CurveEnd.End, CurveEnd.Start);
            return section is not null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }

    private static double OrientedAngle(Vector3d normal, Vector3d start, Vector3d end)
    {
        var a = normal.Cross(start).Cross(normal);
        var b = normal.Cross(end).Cross(normal);
        if (a.LengthSquared < 1e-22 || b.LengthSquared < 1e-22)
            return 0;
        var angle = a.AngleTo(b);
        return a.Cross(b).Dot(normal) < 0 ? -angle : angle;
    }
}
