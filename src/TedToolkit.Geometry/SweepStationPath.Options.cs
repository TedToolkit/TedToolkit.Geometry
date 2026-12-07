// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fractions, stations and the sweep laws in sweep/stations.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Specifies how a sweep profile changes along a measured path.</summary>
/// <param name="Transport">The section's rotation with the path.</param>
/// <param name="UpDirection">The orientation direction when the transport is upright.</param>
/// <param name="TwistRadians">The signed twist from start to end, in radians.</param>
/// <param name="EndScale">The positive transverse scale at the end. Scale varies linearly with arc length.</param>
/// <param name="Rails">Up to two spatial guides. They require default transport, twist and end scale.</param>
/// <param name="RailFit">Whether a guide scales both transverse axes or stretches only across the rails.</param>
/// <param name="MinimumCrossingRadians">For translate transport, the least angle between the path and the section plane.</param>
/// <param name="MinimumAcross">For upright transport, the least sine of the angle between the path and the up direction.</param>
/// <param name="MaximumTwistRadians">The caller's maximum absolute twist, possibly positive infinity.</param>
/// <param name="MinimumEndScale">The caller's lower end scale limit.</param>
/// <param name="MaximumEndScale">The caller's upper end scale limit.</param>
public sealed record SweepStationOptions(SweepTransport Transport = SweepTransport.Follow, Vector3d UpDirection = default,
    double TwistRadians = 0, double EndScale = 1, ImmutableArray<ICurve3d> Rails = default, RailFit RailFit = RailFit.Scale,
    double MinimumCrossingRadians = 0, double MinimumAcross = 0, double MaximumTwistRadians = double.PositiveInfinity,
    double MinimumEndScale = 0, double MaximumEndScale = double.PositiveInfinity);

public sealed partial class SweepStationPath
{
    /// <summary>Gets the sampling fractions for a cubic skin through the path's sections.</summary>
    /// <param name="options">The sweep laws. Null uses the default transport without guides.</param>
    /// <returns>
    /// The two endpoints, 16 through 2,048 uniform steps chosen from the path turn, twist and rail control counts,
    /// and every internal path join in sorted order.
    /// </returns>
    /// <remarks>The fractions are a sampling rule for interpolation. They provide no model-space distance bound.</remarks>
    /// <exception cref="ArgumentException">A sweep law or rail is invalid.</exception>
    public ImmutableArray<double> GetSkinFractions(SweepStationOptions? options = null)
    {
        options ??= new();
        var rails = ValidateOptions(options);
        var turn = Math.Abs(options.TwistRadians);
        foreach (var piece in _pieces)
        {
            turn += piece.Geometry.TangentTurn;
            if (piece.Corner.StretchFactor > 0)
                turn += 2 * Math.Acos(1 / piece.Corner.StretchFactor);
        }
        var byRail = 0;
        foreach (var rail in rails)
            byRail = Math.Max(byRail, rail.ControlPoints.Length - 1);
        var count = (int)Math.Clamp(Math.Max(byRail, Math.Ceiling(turn / (Math.PI / 180))), 16, 2048);
        var fractions = new SortedSet<double>(JointFractions);
        for (var i = 0; i <= count; i++)
            fractions.Add(i / (double)count);
        return [.. fractions];
    }

    /// <summary>Places one section for each requested path fraction or named corner.</summary>
    /// <param name="profileNormal">The finite nonzero normal of the authored section, used for twisting and scaling.</param>
    /// <param name="requests">One to 100,000 ordinary or mitred stations in caller order.</param>
    /// <param name="options">The sweep laws. Null uses the default transport without guides.</param>
    /// <param name="cancellationToken">Cancels station placement and guide intersection.</param>
    /// <returns>The placed sections in request order.</returns>
    /// <remarks>An ordinary station exactly at a join uses the departing piece. Request the named corner
    /// to get its half-turn and mitre stretch.</remarks>
    /// <exception cref="ArgumentException">The normal, sweep laws, or guide intersections are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The station count or a station request is invalid.</exception>
    /// <exception cref="NotSupportedException">Guide rails were requested along a path with corners.</exception>
    public ImmutableArray<SweepStation> GetStations(Vector3d profileNormal, ReadOnlySpan<SweepStationRequest> requests,
        SweepStationOptions? options = null, CancellationToken cancellationToken = default)
    {
        options ??= new();
        var rails = ValidateOptions(options);
        if (requests.Length is < 1 or > 100_000)
            throw new ArgumentOutOfRangeException(nameof(requests));
        var normal = Unit(profileNormal, "A finite nonzero section normal is required.");
        var first = _pieces[0].Geometry.At(0);
        if (normal.Dot(first.Tangent) < 0)
            normal = normal.Scale(-1);
        if (rails.Length > 0)
            return GetGuidedStations(requests, options.RailFit, first, rails, cancellationToken);

        var direction = options.Transport == SweepTransport.Upright
            ? Unit(options.UpDirection, "The up direction must be finite and nonzero.") : default;
        var initialFrame = options.Transport == SweepTransport.Upright
            ? DirectionFrame(first.Tangent, direction, options.MinimumAcross).Transpose() : default;
        var limit = Math.Sin(options.MinimumCrossingRadians);
        var result = ImmutableArray.CreateBuilder<SweepStation>(requests.Length);
        foreach (var request in requests)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (fraction, site, corner) = Locate(request);
            if (options.Transport == SweepTransport.Translate && site.Tangent.Dot(normal) <= limit)
                throw new ArgumentException("The path does not cross the parallel section plane at the requested angle.");
            var turn = options.Transport switch
            {
                SweepTransport.Follow => site.Rotation,
                SweepTransport.Upright => initialFrame.Then(DirectionFrame(site.Tangent, direction, options.MinimumAcross)),
                _ => Transform3d.Identity,
            };
            var scale = double.Lerp(1, options.EndScale, fraction);
            var (sin, cos) = Math.SinCos(options.TwistRadians * fraction);
            var map = BuildStationMap(Place);
            result.Add(new(fraction, site.Point, map));

            Vector3d Place(Vector3d vector)
            {
                var along = normal.Scale(vector.Dot(normal));
                var transverse = vector.Subtract(along).Scale(scale);
                var moved = turn.Transform(along.Add(transverse.Scale(cos)).Add(normal.Cross(transverse).Scale(sin)));
                return options.Transport != SweepTransport.Translate && corner.StretchFactor > 0
                    ? moved.Add(corner.Stretch.Scale((corner.StretchFactor - 1) * moved.Dot(corner.Stretch))) : moved;
            }
        }
        return result.MoveToImmutable();
    }

    private ImmutableArray<SweepStation> GetGuidedStations(ReadOnlySpan<SweepStationRequest> requests, RailFit fit,
        PathSample first, BSplineCurve[] rails, CancellationToken cancellationToken)
    {
        if (_corners.Length != 0)
            throw new NotSupportedException("Guide rails require a path without corners.");
        var tiny = 1e-9 * (1 + Length);
        var (initialAnchor, initialChord) = ReadGuide(first);
        var initialWidth = initialChord.Length;
        if (initialWidth <= tiny)
            throw new ArgumentException("The guide rails meet each other or the path at its start.");
        var initialAcross = Unit(initialChord, "The starting guide chord is degenerate.");
        var result = ImmutableArray.CreateBuilder<SweepStation>(requests.Length);
        foreach (var request in requests)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (fraction, site, _) = Locate(request);
            var (anchor, chord) = ReadGuide(site);
            var width = chord.Length;
            if (width <= tiny)
                throw new ArgumentException("The guide rails meet each other or the path.");
            var across = Unit(chord, "The guide chord is degenerate.");
            var linear = BuildStationMap(v => BrepPrimitives.MapRailFrame(v, first.Tangent, initialAcross,
                site.Tangent, across, width / initialWidth, fit));
            var origin = anchor.Along(linear.Transform(initialAnchor.OffsetFrom(first.Point)), -1);
            result.Add(new(fraction, origin, linear));
        }
        return result.MoveToImmutable();

        (Point3d Anchor, Vector3d Chord) ReadGuide(PathSample site)
        {
            var plane = new Plane3d(site.Point, site.Tangent);
            var hit = rails[0].FindSweepRailCrossing(plane).Point;
            var anchor = rails.Length == 1 ? site.Point : hit;
            var chord = rails.Length == 1 ? hit.OffsetFrom(anchor) : rails[1].FindSweepRailCrossing(plane).Point.OffsetFrom(anchor);
            return (anchor, chord.Subtract(site.Tangent.Scale(chord.Dot(site.Tangent))));
        }
    }

    private static BSplineCurve[] ValidateOptions(SweepStationOptions options)
    {
        if (options.Transport is not (SweepTransport.Follow or SweepTransport.Translate or SweepTransport.Upright) ||
            options.RailFit is not (RailFit.Scale or RailFit.Stretch) ||
            !double.IsFinite(options.TwistRadians) || !(Math.Abs(options.TwistRadians) <= options.MaximumTwistRadians) ||
            !(options.EndScale > 0 && double.IsFinite(options.EndScale) &&
              options.MinimumEndScale <= options.EndScale && options.EndScale <= options.MaximumEndScale) ||
            !(options.MinimumAcross >= 0 && options.MinimumAcross < 1) ||
            !(options.MinimumCrossingRadians >= 0 && options.MinimumCrossingRadians < Math.PI / 2) ||
            options.Transport == SweepTransport.Upright && !options.UpDirection.IsFinite)
            throw new ArgumentException("The sweep laws are outside their geometric or caller-supplied limits.", nameof(options));
        if (options.Rails.IsDefaultOrEmpty)
            return [];
        if (options.Rails.Length > 2 || options.Transport != SweepTransport.Follow || options.TwistRadians != 0 || options.EndScale != 1)
            throw new ArgumentException("Up to two rails can supply the sweep orientation, twist and scale.", nameof(options));
        return [.. options.Rails.Select(rail => BrepPrimitives.ReadSweepSpline(rail, Brep.DefaultTolerance, nameof(options.Rails)))];
    }

    private static Transform3d DirectionFrame(Vector3d tangent, Vector3d direction, double minimumAcross)
    {
        var projection = direction.Subtract(tangent.Scale(direction.Dot(tangent)));
        if (projection.Length <= minimumAcross)
            throw new ArgumentException("The path runs along the orientation direction.");
        var across = Unit(projection, "The path runs along the orientation direction.");
        return new(default, tangent, across, tangent.Cross(across));
    }

    private static Transform3d BuildStationMap(Func<Vector3d, Vector3d> place)
    {
        var x = place(new(1, 0, 0));
        var y = place(new(0, 1, 0));
        var z = place(new(0, 0, 1));
        if (!x.IsFinite || !y.IsFinite || !z.IsFinite)
            throw new ArithmeticException("The station's linear map exceeds double precision.");
        return new(default, x, y, z);
    }
}
