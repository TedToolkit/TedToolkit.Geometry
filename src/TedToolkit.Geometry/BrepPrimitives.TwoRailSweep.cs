// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep_two_rails, rail_at and chord_frame in sweep/loft_rails.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Sweeps an open profile along two rails and certifies its deviation from both rails.</summary>
    /// <param name="profile">One to 1,000 end-to-end curves whose endpoints coincide with the two rail starts.</param>
    /// <param name="firstRail">The rail starting at either profile endpoint.</param>
    /// <param name="secondRail">The rail starting at the other endpoint.</param>
    /// <param name="options">The fit, degree, tolerance and wire budget. Closed profiles and end caps are unsupported.</param>
    /// <param name="cancellationToken">Cancels station refinement and rail certification.</param>
    /// <returns>The swept sheet, total wire count, and bounds in the supplied rail order.</returns>
    /// <remarks>At each station both rails advance by the same fraction of their natural parameter intervals. The
    /// rail chord sizes the section. The average of the unit rail tangents, projected perpendicular to the chord,
    /// determines its direction of travel.</remarks>
    /// <exception cref="ArgumentException">The profile, rail starts, or station directions do not define a regular sweep.</exception>
    /// <exception cref="NotSupportedException">The profile is closed or end caps were requested.</exception>
    /// <exception cref="RailSkinToleranceException">The wire budget cannot certify the requested deviation.</exception>
    public static RailSkinResult CreateTwoRailSweep(ReadOnlySpan<ICurve3d> profile, ICurve3d firstRail, ICurve3d secondRail,
        RailSkinOptions options, CancellationToken cancellationToken = default)
    {
        ValidateRailSkinOptions(options);
        cancellationToken.ThrowIfCancellationRequested();
        if (options.Closed || options.CapEnds)
            throw new NotSupportedException("A two-rail sweep requires an open profile without end caps.");
        if (profile.Length is < 1 or > 1000)
            throw new ArgumentOutOfRangeException(nameof(profile));
        var tolerance = options.ModelTolerance;
        var curves = ReadSweepProfile(profile, tolerance);
        var start = RailCurveStart(curves[0]);
        var end = RailCurveEnd(curves[^1]);
        for (var i = 1; i < curves.Length; i++)
            if (RailCurveStart(curves[i]).OffsetFrom(RailCurveEnd(curves[i - 1])).Length > tolerance)
                throw new ArgumentException("The profile curves must meet in order.", nameof(profile));
        if (start.OffsetFrom(end).Length <= tolerance)
            throw new NotSupportedException("A two-rail sweep requires distinct profile endpoints.");

        BSplineCurve[] rails = [ReadSweepSpline(firstRail, tolerance, nameof(firstRail)),
            ReadSweepSpline(secondRail, tolerance, nameof(secondRail))];
        var (a, firstTangent) = ReadRailSite(rails[0], 0);
        var (b, secondTangent) = ReadRailSite(rails[1], 0);
        var swapped = !Matches(a, b);
        if (swapped)
        {
            if (!Matches(b, a))
                throw new ArgumentException("The rails must start at the two profile endpoints.", nameof(profile));
            (rails[0], rails[1]) = (rails[1], rails[0]);
            (a, b) = (b, a);
            (firstTangent, secondTangent) = (secondTangent, firstTangent);
        }
        if (firstTangent.Dot(secondTangent) <= 0)
            throw new ArgumentException("The rails must start in the same direction of travel.");

        var chord = b.Position.OffsetFrom(a.Position);
        var length = chord.Length;
        var size = Math.Max(RailProfileBounds(curves).Size.Length, length);
        var (across, along) = TwoRailFrame(chord, firstTangent, secondTangent, size);
        var first = new RailWire(0, curves, [a, b]);
        var swept = RefineRailSkin([first, Place(1)], rails, ResolveRailTolerance(options, size), Place, cancellationToken);
        return swapped ? swept with { RailBounds = [swept.RailBounds[1], swept.RailBounds[0]] } : swept;

        bool Matches(RailContact x, RailContact y) =>
            x.Position.OffsetFrom(start).Length <= tolerance && y.Position.OffsetFrom(end).Length <= tolerance;

        RailWire Place(double station)
        {
            var (left, leftTangent) = ReadRailSite(rails[0], station);
            var (right, rightTangent) = ReadRailSite(rails[1], station);
            var currentChord = right.Position.OffsetFrom(left.Position);
            var (nextAcross, nextAlong) = TwoRailFrame(currentChord, leftTangent, rightTangent, size);
            var scale = currentChord.Length / length;
            return new(station, Array.ConvertAll(curves, curve => MapProfile(curve, MovePoint)), [left, right]);

            Point3d MovePoint(Point3d point) => left.Position.Along(
                MapRailFrame(point.OffsetFrom(a.Position), along, across, nextAlong, nextAcross, scale, options.Fit), 1);
        }
    }

    private static (RailContact Contact, Vector3d Tangent) ReadRailSite(BSplineCurve curve, double fraction)
    {
        var parameter = double.Lerp(curve.DomainStart, curve.DomainEnd, fraction);
        var (point, derivative) = curve.EvaluateWithDerivative(parameter,
            fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
        if (!derivative.TryUnitize(out var tangent))
            throw new ArgumentException("A rail station has no tangent.");
        return (new(parameter, point), tangent);
    }

    private static (Vector3d Across, Vector3d Along) TwoRailFrame(Vector3d chord, Vector3d first, Vector3d second, double size)
    {
        if (!(chord.Length > 1e-6 * Math.Max(size, 1e-9)) || !chord.TryUnitize(out var across))
            throw new ArgumentException("The rails come together at a sweep station.");
        var mean = first.Add(second).Scale(.5);
        var flat = mean.Subtract(across.Scale(mean.Dot(across)));
        if (!(flat.Length > 1e-6) || !flat.TryUnitize(out var along))
            throw new ArgumentException("The rails travel along their chord at a sweep station.");
        return (across, along);
    }

    private static Point3d RailCurveStart(BSplineCurve curve) => curve.Evaluate(curve.DomainStart);

    private static Point3d RailCurveEnd(BSplineCurve curve) => curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);

    private static Bounds3d RailProfileBounds(BSplineCurve[] curves)
    {
        var bounds = Bounds3d.Empty;
        foreach (var curve in curves)
            foreach (var point in curve.ControlPoints)
                bounds = bounds.Include(point);
        return bounds;
    }
}
