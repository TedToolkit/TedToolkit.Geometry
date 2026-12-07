// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/profile.rs::{seg_on_frame,curve_on_frame,to_world}.

namespace TedToolkit.Geometry;

/// <summary>Represents a spatial curve and the forward interval that traces a planar profile segment.</summary>
/// <param name="Curve">The spatial supporting curve.</param>
/// <param name="Interval">The traversal interval in the supporting curve's parameter.</param>
public readonly record struct PlacedProfileCurve(ICurve3d Curve, ParameterInterval Interval);

/// <summary>Places profile segments on oriented planes without sampling the curves.</summary>
public static class PlanarProfilePlacement
{
    /// <summary>Lifts a planar segment to an exact spatial curve and traversal interval.</summary>
    /// <param name="segment">The planar segment to place.</param>
    /// <param name="frame">The orthonormal chart defining the plane.</param>
    /// <param name="level">The signed normal offset from the frame origin.</param>
    /// <returns>The spatial segment. A clockwise arc uses a circle with a reversed normal.</returns>
    /// <exception cref="ArgumentException">The frame or curve definition is invalid.</exception>
    /// <exception cref="ArithmeticException">A point or angular interval cannot be represented.</exception>
    public static PlacedProfileCurve Lift(PlanarProfileSegment segment, Frame3d frame, double level = 0)
    {
        ArgumentNullException.ThrowIfNull(segment);
        ValidatePlacement(frame, level);
        return Place(segment, frame, level, zone: null);
    }

    /// <summary>Places a segment on its own support for edge construction.</summary>
    /// <param name="segment">The planar segment to place.</param>
    /// <param name="frame">The orthonormal chart defining the plane.</param>
    /// <param name="level">The signed normal offset from the frame origin.</param>
    /// <param name="zoneTolerance">The positive distance that governs circular construction and whole-turn closure.</param>
    /// <returns>The placed segment. A circular interval starts at zero on a circle rephased to the start point.</returns>
    /// <exception cref="ArgumentException">The frame, segment, or arc construction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The zone tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A point or parameter interval cannot be represented.</exception>
    public static PlacedProfileCurve LiftForTopology(PlanarProfileSegment segment, Frame3d frame, double level,
        double zoneTolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(segment);
        if (!(zoneTolerance > 0 && double.IsFinite(zoneTolerance)))
            throw new ArgumentOutOfRangeException(nameof(zoneTolerance));
        ValidatePlacement(frame, level);
        return Place(segment, frame, level, zoneTolerance);
    }

    private static PlacedProfileCurve Place(PlanarProfileSegment segment, Frame3d frame, double level, double? zone)
    {
        var normal = frame.XAxis.Cross(frame.YAxis);
        switch (segment)
        {
            case ProfileLine line:
                var a = World(line.Start);
                var b = World(line.End);
                if (zone.HasValue && !LineSegment3d.TryCreate(a, b, out _))
                    throw new ArgumentException("The line does not form an edge.", nameof(segment));
                return new(new LineSegment3d(a, b), new(0, 1));
            case ProfileArc arc:
                var x = frame.XAxis;
                var y = arc.SweepRadians < 0 ? frame.YAxis.Scale(-1) : frame.YAxis;
                var start = arc.SweepRadians < 0 ? -arc.StartAngleRadians : arc.StartAngleRadians;
                var magnitude = Math.Abs(arc.SweepRadians);
                if (!(double.IsFinite(start) && double.IsFinite(magnitude) && magnitude > 0 &&
                      double.IsFinite(arc.Radius) && arc.Radius > 0))
                    throw new ArgumentException("The spatial arc requires finite angles and a positive radius and sweep magnitude.", nameof(segment));
                if (zone is { } tolerance)
                {
                    if (!PlanarProfileTopology.TryGetBuildSweep(arc, tolerance, out var sweep))
                        throw new ArgumentException("The arc does not fit the construction window at the supplied zone.", nameof(segment));
                    var (sine, cosine) = Math.SinCos(start);
                    (x, y) = (x.Scale(cosine).Add(y.Scale(sine)), y.Scale(cosine).Subtract(x.Scale(sine)));
                    magnitude = Math.Abs(sweep);
                    start = 0;
                }
                var end = start + magnitude;
                if (!(end > start && double.IsFinite(end)))
                    throw new ArithmeticException("The angular interval collapses in the stored parameter.");
                if (!Frame3d.TryReadOrthonormalAxes(World(arc.Center), x, y, out var placed))
                    throw new ArgumentException("The spatial arc frame cannot be constructed.", nameof(frame));
                return new(new Circle3d(placed, arc.Radius), new(start, end));
            case ProfileBezier or ProfileConic:
                var controls = segment.BuildSpans()[0];
                var points = new Point3d[controls.Length];
                var weights = new double[controls.Length];
                var knots = new double[2 * controls.Length];
                knots.AsSpan(controls.Length).Fill(1);
                for (var i = 0; i < controls.Length; i++)
                {
                    var control = controls[i];
                    if (!(control.Weight > 0 && double.IsFinite(control.Weight)))
                        throw new ArgumentException("A placed Bézier requires positive finite weights.", nameof(segment));
                    points[i] = World(PlanarProfileSegment.Project(control));
                    weights[i] = control.Weight;
                }
                return new(new BSplineCurve(points.Length - 1, points, knots, weights), new(0, 1));
            default:
                throw new ArgumentException("The spatial profile segment type is unsupported.", nameof(segment));
        }

        Point3d World(Point2d p)
        {
            var world = frame.EvaluatePlane(p).Along(normal, level);
            return world.IsFinite ? world : throw new ArithmeticException("A placed profile point exceeds the finite range.");
        }
    }

    private static void ValidatePlacement(Frame3d frame, double level)
    {
        const double unitTolerance = 1e-12;
        if (!(double.IsFinite(level) && frame.Origin.IsFinite &&
              Math.Abs(frame.XAxis.Length - 1) <= unitTolerance && Math.Abs(frame.YAxis.Length - 1) <= unitTolerance &&
              Math.Abs(frame.XAxis.Dot(frame.YAxis)) <= unitTolerance))
            throw new ArgumentException("A spatial profile requires an orthonormal frame and finite level.");
    }
}
