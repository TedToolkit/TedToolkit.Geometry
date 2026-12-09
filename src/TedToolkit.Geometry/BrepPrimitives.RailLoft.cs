// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Loft, station_map and loft_rails in sweep/loft_rails.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A guided loft section with an optional authored crossing plane.</summary>
/// <param name="Curves">The ordered curves corresponding to those of the other sections.</param>
/// <param name="Plane">The guide crossing plane, or null to locate anchors on the curves in space.</param>
public sealed record SpatialRailLoftSection(ImmutableArray<ICurve3d> Curves, Plane3d? Plane = null);

public static partial class BrepPrimitives
{
    /// <summary>Lofts ordered sections and places intermediate wires against up to sixteen guide rails.</summary>
    /// <param name="sections">Two to 100 sections with corresponding curves, consistent spline bases and section planes.</param>
    /// <param name="rails">One to sixteen rails, each crossing every section plane exactly once on its profile.</param>
    /// <param name="options">The fit, end conditions, tolerance and wire budget.</param>
    /// <param name="cancellationToken">Cancels station construction and rail certification.</param>
    /// <returns>The loft and an upper bound on the deviation of each guided path from its rail.</returns>
    /// <remarks>The authored sections are retained. Between them, each interpolated section is moved and
    /// scaled to follow one or two rails. Three or more rails use an affine fit and a smooth correction field.
    /// A straight section curve with unit weights can adopt the weights of its rational counterpart.
    /// This can change the parameterization along the straight rim. Every rail must meet the same deviation tolerance.</remarks>
    /// <exception cref="ArgumentException">The input or an intermediate rail crossing does not define a regular loft.</exception>
    /// <exception cref="NotSupportedException">The corresponding section curves use incompatible spline bases.</exception>
    /// <exception cref="RailSkinToleranceException">The wire budget cannot certify the requested deviation.</exception>
    public static RailSkinResult CreateRailLoft(ReadOnlySpan<RailLoftSection> sections, ReadOnlySpan<ICurve3d> rails,
        RailSkinOptions options, CancellationToken cancellationToken = default)
    {
        ValidateRailLoftInput(sections.Length, rails.Length, options, cancellationToken);
        var profiles = new SpatialRailLoftSection[sections.Length];
        for (var i = 0; i < profiles.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            profiles[i] = new(section.Curves, section.Plane);
        }
        return CreateRailLoftCore(profiles, rails, options, cancellationToken);
    }

    /// <summary>Lofts through planar sections and spatial wires along up to sixteen guide rails.</summary>
    /// <param name="sections">Two to 100 ordered profiles with corresponding spline bases.</param>
    /// <param name="rails">The ordered guide curves. Each guide meets every section in sequence.</param>
    /// <param name="options">The fit, end conditions, rail tolerance and wire budget.</param>
    /// <param name="cancellationToken">Cancels guide location, station construction and certification.</param>
    /// <returns>The loft and one certified deviation bound per rail in input order.</returns>
    /// <remarks>A section without a plane uses its nearest guide contact and the unguided loft's run direction.
    /// Its contact gap must fit the larger of the rail and model tolerances. A straight section curve with unit weights
    /// can adopt the weights of its rational counterpart. A capped loft requires planar end loops.</remarks>
    /// <inheritdoc cref="CreateRailLoft" path="/exception"/>
    public static RailSkinResult CreateSpatialRailLoft(ReadOnlySpan<SpatialRailLoftSection> sections, ReadOnlySpan<ICurve3d> rails,
        RailSkinOptions options, CancellationToken cancellationToken = default)
    {
        ValidateRailLoftInput(sections.Length, rails.Length, options, cancellationToken);
        return CreateRailLoftCore(sections, rails, options, cancellationToken);
    }

    private static void ValidateRailLoftInput(int sections, int rails, RailSkinOptions options, CancellationToken cancellationToken)
    {
        ValidateRailSkinOptions(options);
        cancellationToken.ThrowIfCancellationRequested();
        if (sections is < 2 or > 100)
            throw new ArgumentOutOfRangeException(nameof(sections));
        if (rails is < 1 or > 16)
            throw new ArgumentOutOfRangeException(nameof(rails));
    }

    private static RailSkinResult CreateRailLoftCore(ReadOnlySpan<SpatialRailLoftSection> sections, ReadOnlySpan<ICurve3d> rails,
        RailSkinOptions options, CancellationToken cancellationToken)
    {
        var guideCurves = new BSplineCurve[rails.Length];
        for (var i = 0; i < rails.Length; i++)
            guideCurves[i] = ReadSweepSpline(rails[i], options.ModelTolerance, nameof(rails));
        var loft = new RailLoftPlacement(sections, guideCurves, options, cancellationToken);
        return RefineRailSkin(loft.Wires, guideCurves, loft.Options, loft.Place, cancellationToken);
    }

    private readonly record struct RailAnchor(double WireParameter, Vector3d Shift);

    private sealed class RailLoftPlacement
    {
        private readonly RailSkinOptions _options;
        private readonly BSplineCurve[] _rails;
        private readonly RailWire[] _sections;
        private readonly Vector3d[] _normals;
        private readonly double[] _sites;
        private readonly RailAnchor[][] _anchors;
        private readonly BSplineCurve[][]? _controlPaths;
        private readonly double _size;
        private readonly CancellationToken _cancellationToken;

        internal RailLoftPlacement(ReadOnlySpan<SpatialRailLoftSection> input, BSplineCurve[] rails,
            RailSkinOptions options, CancellationToken cancellationToken)
        {
            _rails = rails;
            _cancellationToken = cancellationToken;
            _sections = new RailWire[input.Length];
            _normals = new Vector3d[input.Length];
            _sites = new double[input.Length];
            _anchors = new RailAnchor[input.Length][];
            var box = Bounds3d.Empty;
            for (var i = 0; i < input.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var section = input[i] ?? throw new ArgumentException("A loft section is null.", nameof(input));
                if (section.Curves.IsDefaultOrEmpty || section.Curves.Length > 1000 ||
                    section.Plane is { } plane && (!plane.Origin.IsFinite || !plane.Normal.TryUnitize(out _)))
                    throw new ArgumentException("Each section needs one to 1,000 curves and a valid plane when supplied.", nameof(input));
                var curves = ReadSweepProfile(section.Curves.AsSpan(), options.ModelTolerance);
                box = box.Union(RailProfileBounds(curves));
                if (i > 0)
                {
                    var first = _sections[0].Curves;
                    if (curves.Length != first.Length)
                        throw new NotSupportedException("The rail loft sections do not have corresponding curves.");
                    var step = 0d;
                    for (var j = 0; j < first.Length; j++)
                    {
                        RequirePairedRailCurveBases(first[j], curves[j]);
                        step += curves[j].ControlPoints[0].OffsetFrom(_sections[i - 1].Curves[j].ControlPoints[0]).Length;
                    }
                    _sites[i] = _sites[i - 1] + step / first.Length;
                }
                _sections[i] = new(0, curves, new RailContact[rails.Length]);
                _anchors[i] = new RailAnchor[rails.Length];
            }
            PairRailLoftWeights(_sections, cancellationToken);
            _size = box.Size.Length;
            var total = _sites[^1];
            if (!(total > 1e-9 && double.IsFinite(_size)))
                throw new ArgumentException("The loft needs distinct, finite sections.", nameof(input));
            _options = ResolveRailTolerance(options, _size);
            for (var i = 1; i < _sites.Length; i++)
            {
                var next = _sites[i] / total;
                if (!(next - _sites[i - 1] > 1e-9))
                    throw new ArgumentException("Two successive loft sections coincide.", nameof(input));
                _sites[i] = next;
                _sections[i] = _sections[i] with { Station = next };
            }
            // Contact locations refer to the original section geometry. The optional warp refinement
            // retains its parameterization and supplies the extra controls for intermediate stations.
            LocateAuthoredRailContacts(input);
            if (rails.Length > 2)
                RefineRailWarpProfiles(_sections, rails.Length, cancellationToken);
            if (_sections.Length > 2)
                _controlPaths = InterpolateLoftControls(_sections.Select(section => section.Curves).ToArray(), _sites);
            for (var i = 0; i < input.Length; i++)
            {
                var normal = input[i].Plane is { } plane && plane.Normal.TryUnitize(out var supplied)
                    ? supplied : ReadRailRunDirection(_sites[i]);
                _normals[i] = i > 0 && normal.Dot(_normals[i - 1]) < 0 ? normal.Scale(-1) : normal;
            }
        }

        private void LocateAuthoredRailContacts(ReadOnlySpan<SpatialRailLoftSection> input)
        {
            var hasSpatialSections = false;
            for (var i = 0; i < input.Length; i++)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var wire = _sections[i];
                var anchors = _anchors[i];
                if (input[i].Plane is { } plane)
                {
                    for (var r = 0; r < _rails.Length; r++)
                    {
                        wire.Hits[r] = FindRailCrossing(_rails[r], plane);
                        var (anchor, gap) = FindRailAnchor(wire.Curves, wire.Hits[r].Position);
                        if (!(gap <= _options.ModelTolerance))
                            throw new ArgumentException("The rail crosses a section plane away from its profile.", nameof(input));
                        anchors[r] = anchor;
                    }
                }
                else
                {
                    hasSpatialSections = true;
                    var search = new SpatialRailAnchorSearch(wire.Curves, _cancellationToken);
                    var limit = Math.Max(_options.Tolerance, _options.ModelTolerance);
                    for (var r = 0; r < _rails.Length; r++)
                        (wire.Hits[r], anchors[r]) = search.Locate(_rails[r], limit, _cancellationToken);
                }
                if (anchors.Select(anchor => anchor.WireParameter).Distinct().Count() != anchors.Length)
                    throw new ArgumentException("Guide rails must meet distinct locations on each section.", nameof(input));
            }
            if (!hasSpatialSections)
                return;
            for (var r = 0; r < _rails.Length; r++)
            {
                var direction = Math.Sign(_sections[1].Hits[r].Parameter - _sections[0].Hits[r].Parameter);
                for (var i = 1; i < _sections.Length; i++)
                    if (direction == 0 || Math.Sign(_sections[i].Hits[r].Parameter - _sections[i - 1].Hits[r].Parameter) != direction)
                        throw new ArgumentException("A guide rail must meet the spatial sections in sequence.", nameof(input));
            }
        }

        internal List<RailWire> Wires => [.. _sections];
        internal RailSkinOptions Options => _options;

        internal RailWire Place(double station)
        {
            var span = Math.Clamp(~Array.BinarySearch(_sites, station) - 1, 0, _sites.Length - 2);
            var fraction = (station - _sites[span]) / (_sites[span + 1] - _sites[span]);
            var nextNormal = _normals[span + 1].Subtract(_normals[span]);
            if (!_normals[span].Add(nextNormal.Scale(fraction)).TryUnitize(out var normal))
                throw new ArgumentException("The section planes do not define a station plane.");
            var curves = PlainAt(station);
            var hits = new RailContact[_rails.Length];
            var from = new Point3d[_rails.Length];
            var to = new Point3d[_rails.Length];
            var stations = new double[_rails.Length];
            for (var r = 0; r < _rails.Length; r++)
            {
                var a = _anchors[span][r];
                var b = _anchors[span + 1][r];
                var g = InterpolateWireParameter(a.WireParameter, b.WireParameter, fraction, curves.Length,
                    _options.Closed || _options.CapEnds);
                stations[r] = g;
                from[r] = EvaluateRailWire(curves, g);
                hits[r] = FindRailCrossing(_rails[r], new(from[r], normal));
                to[r] = hits[r].Position.Along(a.Shift.Add(b.Shift.Subtract(a.Shift).Scale(fraction)), 1);
            }
            if (from.Length > 2)
                return new(station, WarpRailStation(curves, stations, from, to, normal, _size, _cancellationToken), hits);

            var middle = RailWireCentroid(curves);
            var along = ReadRailRunDirection(station);
            var two = from.Length == 2;
            var pivot = two ? from[0] : middle;
            var target = two ? to[0] : middle;
            var sourceSpan = from[^1].OffsetFrom(pivot);
            var targetSpan = to[^1].OffsetFrom(target);
            var sourceFlat = sourceSpan.Subtract(along.Scale(sourceSpan.Dot(along)));
            var targetFlat = targetSpan.Subtract(along.Scale(targetSpan.Dot(along)));
            var small = 1e-6 * Math.Max(1e-9, _size);
            if (!(sourceFlat.Length > small && targetFlat.Length > small) ||
                !sourceFlat.TryUnitize(out var across) || !targetFlat.TryUnitize(out var nextAcross))
                throw new ArgumentException(two ? "The rails collapse the station chord." : "The rail passes through the station's center.");
            var scale = targetFlat.Length / sourceFlat.Length;
            var lead = targetSpan.Subtract(sourceSpan).Dot(along);
            var lean = two ? lead / sourceFlat.Length : 0;
            var origin = two ? target : target.Along(along, lead);
            return new(station, Array.ConvertAll(curves, curve => MapProfile(curve, MovePoint)), hits);

            Point3d MovePoint(Point3d point)
            {
                var v = point.OffsetFrom(pivot);
                return origin.Along(MapRailFrame(v, along, across, along, nextAcross, scale, _options.Fit)
                    .Add(along.Scale(lean * v.Dot(across))), 1);
            }
        }

        private BSplineCurve[] PlainAt(double station) =>
            BlendLoftCurves(_sections[0].Curves, _sections[^1].Curves, _controlPaths, station);

        private Vector3d ReadRailRunDirection(double station)
        {
            var before = RailWireCentroid(PlainAt(Math.Max(0, station - 1e-4)));
            var after = RailWireCentroid(PlainAt(Math.Min(1, station + 1e-4)));
            if (!after.OffsetFrom(before).TryUnitize(out var along))
                throw new ArgumentException("The loft has no direction at this station.");
            return along;
        }
    }

    private static void RequirePairedRailCurves(BSplineCurve first, BSplineCurve next)
    {
        RequirePairedRailCurveBases(first, next);
        if (!RailLoftWeightsMatch(first, next))
            throw new NotSupportedException("Corresponding curves must have matching knots and weights.");
    }

    private static void RequirePairedRailCurveBases(BSplineCurve first, BSplineCurve next)
    {
        if (first.Degree != next.Degree || first.ControlPoints.Length != next.ControlPoints.Length)
            throw new NotSupportedException("The loft section curves must have corresponding spline bases.");
        for (var i = 0; i < first.Knots.Length; i++)
            if (!RailLoftCoefficientsMatch(first.Knots[i], next.Knots[i]))
                throw new NotSupportedException("Corresponding curves must have matching knots and weights.");
    }

    private static void PairRailLoftWeights(RailWire[] sections, CancellationToken cancellationToken)
    {
        for (var column = 0; column < sections[0].Curves.Length; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var lead = sections[0].Curves[column];
            if (sections.All(section => RailLoftWeightsMatch(lead, section.Curves[column])))
                continue;

            // Pair the entire column before finding anchor parameters or refining the warp controls.
            var partner = sections.Select(section => section.Curves[column]).FirstOrDefault(HasNonunitRailLoftWeights);
            if (partner is not null)
                foreach (var section in sections)
                {
                    var curve = section.Curves[column];
                    if (!HasNonunitRailLoftWeights(curve) && AreRailLoftControlsCollinear(curve.ControlPoints))
                        section.Curves[column] = BSplineCurve.FromControlNet(curve.Degree, curve.ControlPoints, curve.Knots, partner.Weights);
                }

            lead = sections[0].Curves[column];
            if (sections.Any(section => !RailLoftWeightsMatch(lead, section.Curves[column])))
                throw new NotSupportedException("Corresponding curves must have matching knots and weights.");
        }
    }

    private static bool RailLoftWeightsMatch(BSplineCurve first, BSplineCurve next)
    {
        var a = first.Weights;
        var b = next.Weights;
        for (var i = 0; i < first.ControlPoints.Length; i++)
            if (!RailLoftCoefficientsMatch(a.IsEmpty ? 1 : a[i], b.IsEmpty ? 1 : b[i]))
                return false;
        return true;
    }

    private static bool HasNonunitRailLoftWeights(BSplineCurve curve)
    {
        foreach (var weight in curve.Weights)
            if (Math.Abs(weight - 1) > 1e-12)
                return true;
        return false;
    }

    private static bool RailLoftCoefficientsMatch(double a, double b) => Math.Abs(a - b) <= 1e-9 * (1 + Math.Abs(a));

    private static bool AreRailLoftControlsCollinear(ReadOnlySpan<Point3d> points)
    {
        var anchor = points[0];
        var bounds = new Bounds3d(anchor);
        var farthest = default(Vector3d);
        var reach = 0d;
        foreach (var point in points[1..])
        {
            bounds = bounds.Include(point);
            var offset = point.OffsetFrom(anchor);
            var length = offset.Length;
            if (length >= reach)
                (farthest, reach) = (offset, length);
        }

        var extent = bounds.Size.Length;
        if (extent == 0 || reach < 1e-12)
            return true;
        if (!double.IsFinite(extent) || !farthest.TryNormalizeDirection(out var direction))
            return false;

        // Fractional distance to the supporting line, measured at the control polygon's scale.
        // A cubic can have controls beyond its endpoints and still traverse the chord monotonically.
        foreach (var point in points[1..])
        {
            var offset = point.OffsetFrom(anchor);
            if (!(offset.Subtract(direction.Scale(offset.Dot(direction))).Length <= 1e-9 * extent))
                return false;
        }
        return true;
    }

    private static (RailAnchor Anchor, double Distance) FindRailAnchor(BSplineCurve[] curves, Point3d point)
    {
        var nearest = double.PositiveInfinity;
        var anchor = default(RailAnchor);
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            if (curve.DropPoint(point).Solution is not { } hit || hit.Distance >= nearest)
                continue;
            nearest = hit.Distance;
            var fraction = (hit.Parameters.Min - curve.DomainStart) / (curve.DomainEnd - curve.DomainStart);
            anchor = new(i + Math.Clamp(fraction, 0, 1), hit.Point.OffsetFrom(point));
        }
        return (anchor, nearest);
    }

    private static RailContact FindRailCrossing(BSplineCurve rail, Plane3d plane)
    {
        var contact = rail.FindSweepRailCrossing(plane);
        return new(contact.Parameters.Min, contact.Point);
    }

    private static double InterpolateWireParameter(double start, double end, double fraction, int count, bool closed)
    {
        if (!closed)
            return double.Lerp(start, end, fraction);
        var difference = end - start;
        if (difference > count * .5)
            difference -= count;
        else if (difference < -count * .5)
            difference += count;
        var value = (start + fraction * difference) % count;
        return value < 0 ? value + count : value;
    }

    private static BSplineCurve[][] InterpolateLoftControls(BSplineCurve[][] sections, double[] sites)
    {
        var profile = sections[0];
        var paths = new BSplineCurve[profile.Length][];
        var points = new Point3d[sites.Length];
        for (var i = 0; i < profile.Length; i++)
        {
            paths[i] = new BSplineCurve[profile[i].ControlPoints.Length];
            for (var j = 0; j < paths[i].Length; j++)
            {
                for (var k = 0; k < sections.Length; k++)
                    points[k] = sections[k][i].ControlPoints[j];
                paths[i][j] = BSplineCurve.Interpolate(points, sites, Math.Min(3, sites.Length - 1));
            }
        }
        return paths;
    }

    private static BSplineCurve[] BlendLoftCurves(BSplineCurve[] first, BSplineCurve[] last, BSplineCurve[][]? paths, double station)
    {
        var result = new BSplineCurve[first.Length];
        for (var i = 0; i < first.Length; i++)
        {
            var start = first[i];
            var end = last[i];
            var controls = new Point3d[start.ControlPoints.Length];
            for (var j = 0; j < controls.Length; j++)
                controls[j] = paths is null
                    ? start.ControlPoints[j].Along(end.ControlPoints[j].OffsetFrom(start.ControlPoints[j]), station)
                    : paths[i][j].Evaluate(station);
            result[i] = BSplineCurve.FromControlNet(start.Degree, controls, start.Knots, start.Weights);
        }
        return result;
    }

    private static Point3d RailWireCentroid(BSplineCurve[] curves)
    {
        var nodes = GaussLegendreRule.GetNodes(8);
        var center = default(Vector3d);
        var length = 0d;
        var anchor = curves[0].ControlPoints[0];
        foreach (var curve in curves)
        {
            var knots = curve.Knots;
            for (var i = curve.Degree; i < curve.ControlPoints.Length; i++)
            {
                if (knots[i] == knots[i + 1])
                    continue;
                foreach (var node in nodes)
                {
                    var site = node.MapTo(knots[i], knots[i + 1]);
                    var (point, derivative) = curve.EvaluateWithDerivative(site.Location, SplineKnotSide.Left);
                    var ds = site.Weight * derivative.Length;
                    center = center.Add(point.OffsetFrom(anchor).Scale(ds));
                    length += ds;
                }
            }
        }
        if (!(length > 0 && double.IsFinite(length)) || !center.IsFinite)
            throw new ArgumentException("The section has no finite positive arc length.");
        return anchor.Along(center.Divide(length), 1);
    }
}
