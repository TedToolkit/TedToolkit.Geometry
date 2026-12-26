// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/reach.rs::local_extension_reach.

using System.Collections.Immutable;
using Section = TedToolkit.Geometry.OffsetSectionGeometry;

namespace TedToolkit.Geometry;

/// <summary>Specifies a new support surface for a face in a local offset calculation.</summary>
/// <param name="Face">The input face ID.</param>
/// <param name="Surface">The replacement support with its own geometry and placement.</param>
public readonly record struct BrepFaceReplacement(BrepFaceId Face, ISurface3d Surface);

/// <summary>Represents the geometric bounds and edge classifications after a local surface replacement.</summary>
/// <param name="Reach">An upper bound on the distance from the old boundary to the new meetings.</param>
/// <param name="Shift">An upper bound on the old boundary's distance from the moved supports.</param>
/// <param name="ApartEdges">Boundary edge IDs whose new supports stay separated in the modeled sections.</param>
/// <param name="CrossingEdges">Boundary edge IDs with certified transverse sections.</param>
public sealed record BrepLocalOffsetReach(double Reach, double Shift, ImmutableArray<BrepEdgeId> ApartEdges,
    ImmutableArray<BrepEdgeId> CrossingEdges);

public sealed partial class Brep
{
    /// <summary>Bounds how far a face and its neighbors reach after selected support surfaces are replaced.</summary>
    /// <param name="faceUse">The face and side supplying its radial neighbors.</param>
    /// <param name="replacements">Distinct face IDs paired with their new supports.</param>
    /// <param name="tangencyToleranceRadians">The parallel-plane threshold in radians, from zero to π/2.</param>
    /// <param name="cancellationToken">Cancels the boundary and corner scans.</param>
    /// <param name="retainedSupports">Optional explicit supports for faces that stay in place.</param>
    /// <returns>The reach and support shift, or null if no other face borders the requested side.</returns>
    /// <remarks>Supports planes, circular cylinder rims and generators, exact parallel-axis cylinder meetings,
    /// certified sections of planes, spherical and conical supports, and verified plane sections on B-spline supports.
    /// Corners include all incident faces at the vertex. A closed-form circular section can certify transverse rims
    /// that an interval search leaves undecided. The source topology remains available for reuse.</remarks>
    /// <exception cref="ArgumentException">A face appears twice or a replacement surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face or the tangency threshold is invalid.</exception>
    /// <exception cref="NotSupportedException">A support or boundary section cannot be bounded by the available exact constructions.</exception>
    /// <exception cref="ArithmeticException">A finite bound cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepLocalOffsetReach? GetLocalOffsetReach(BrepFaceUse faceUse, ReadOnlySpan<BrepFaceReplacement> replacements,
        double tangencyToleranceRadians = 1e-3, CancellationToken cancellationToken = default,
        ReadOnlySpan<BrepFaceReplacement> retainedSupports = default)
    {
        var face = RequireFaceForQuery(faceUse.Face);
        ValidateSectorAngle(tangencyToleranceRadians);
        var supplied = new Dictionary<BrepFaceId, ISurface3d>();
        ReadSupports(replacements, nameof(replacements));
        var moved = supplied.Keys.ToHashSet();
        ReadSupports(retainedSupports, nameof(retainedSupports));
        cancellationToken.ThrowIfCancellationRequested();
        var boundary = new Dictionary<BrepEdgeId, BrepFaceId?>();
        for (var li = 0; li < face.Loops.Length; li++)
        {
            var loop = GetLoop(face.Loops[li]);
            for (var ti = 0; ti < loop.TrimCount; ti++)
            {
                if (loop.GetTrim(ti).Edge is not { } edge)
                    continue;
                var (other, _, _, _) = ReadRadialSector(new(faceUse.Face, li, ti, false), faceUse);
                var neighbor = other is { } use && use.Face != faceUse.Face ? use.Face : (BrepFaceId?)null;
                if (!boundary.TryAdd(edge, neighbor) && boundary[edge] != neighbor)
                    throw new NotSupportedException("The same edge has different neighbors on this face.");
            }
        }
        if (!boundary.Values.Any(other => other.HasValue))
            return null;
        if (moved.Count == 0)
            return new(0, 0, [], []);

        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        var sine = Math.Sin(tangencyToleranceRadians);
        var classes = new Dictionary<BrepFaceId, LocalReachSupport>();
        var vertices = new Dictionary<BrepVertexId, HashSet<BrepFaceId>>();
        var apart = new List<BrepEdgeId>();
        var crossing = new List<BrepEdgeId>();
        var shift = 0d;
        var reach = 0d;
        var ownMoved = moved.Contains(faceUse.Face);
        foreach (var (id, other) in boundary)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.StartVertex is { } start)
                vertices.TryAdd(start, []);
            if (edge.EndVertex is { } end)
                vertices.TryAdd(end, []);
            var otherMoved = other is { } candidate && moved.Contains(candidate);
            if (!ownMoved && !otherMoved)
                continue;

            var first = Support(faceUse.Face);
            var curve = ExactBoundarySpline(edge) ?? throw new NotSupportedException("The edge has no bounded positive-weight spline form.");
            var firstRim = CoaxialRim.Read(curve, first.Radial, tolerance, cancellationToken);
            if (ownMoved && first.Net is null)
                shift = Math.Max(shift, firstRim?.Shift(tolerance) ?? LocalEdgeShift(curve, first, tolerance, cancellationToken));
            if (other is not { } next)
            {
                if (ownMoved && first.Net is not null)
                    throw new NotSupportedException("The moved spline on an open edge has no certified meeting.");
                continue;
            }
            var second = Support(next);
            var secondRim = CoaxialRim.Read(curve, second.Radial, tolerance, cancellationToken);
            if (otherMoved && second.Net is null)
                shift = Math.Max(shift, secondRim?.Shift(tolerance) ?? LocalEdgeShift(curve, second, tolerance, cancellationToken));
            var meeting = firstRim?.Meet(second.Plane) ?? secondRim?.Meet(first.Plane) ??
                LocalEdgeMeeting(curve, first, second, tolerance, sine, cancellationToken);
            reach = Math.Max(reach, meeting.Reach);
            if (ownMoved && first.Net is not null || otherMoved && second.Net is not null)
                shift = Math.Max(shift, meeting.Reach);
            if (meeting.Apart)
                apart.Add(id);
            if (meeting.Crossing)
                crossing.Add(id);
        }

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            ReadIncidentFaces(edge.StartVertex, new(i));
            if (edge.EndVertex != edge.StartVertex)
                ReadIncidentFaces(edge.EndVertex, new(i));
        }
        foreach (var (id, incident) in vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ownMoved && !incident.Any(moved.Contains))
                continue;
            var at = GetVertex(id).Point;
            var first = Support(faceUse.Face);
            var sides = incident.Select(other => (Id: other, Support: Support(other))).ToArray();
            var unresolvedNets = new HashSet<BrepFaceId>();
            var ownNetMoved = ownMoved && first.Net is not null;
            if (ownNetMoved)
                unresolvedNets.Add(faceUse.Face);
            foreach (var side in sides)
                if (moved.Contains(side.Id))
                {
                    if (side.Support.Net is not null)
                        unresolvedNets.Add(side.Id);
                    else
                        shift = Math.Max(shift, side.Support.Distance(at, tolerance));
                }
            for (var i = 0; i < sides.Length; i++)
                for (var j = i + 1; j < sides.Length; j++)
                {
                    var meeting = LocalCornerMeeting(at, first, sides[i].Support, sides[j].Support, tolerance, sine, cancellationToken, out var onNet);
                    reach = Math.Max(reach, meeting);
                    if (onNet && (ownNetMoved || moved.Contains(sides[i].Id) && sides[i].Support.Net is not null ||
                        moved.Contains(sides[j].Id) && sides[j].Support.Net is not null))
                    {
                        shift = Math.Max(shift, meeting);
                        unresolvedNets.Remove(faceUse.Face);
                        unresolvedNets.Remove(sides[i].Id);
                        unresolvedNets.Remove(sides[j].Id);
                    }
                }
            if (unresolvedNets.Count != 0)
                throw new NotSupportedException("The moved spline has no certified meeting at the vertex.");
        }
        if (!double.IsFinite(reach) || !double.IsFinite(shift))
            throw new ArithmeticException("The local offset reach exceeds available coordinate precision.");
        return new(reach, shift, [.. apart.OrderBy(edge => edge.Index)], [.. crossing.OrderBy(edge => edge.Index)]);

        void ReadSupports(ReadOnlySpan<BrepFaceReplacement> supports, string name)
        {
            foreach (var replacement in supports)
            {
                RequireFaceForQuery(replacement.Face);
                ArgumentNullException.ThrowIfNull(replacement.Surface, name);
                if (!supplied.TryAdd(replacement.Face, replacement.Surface))
                    throw new ArgumentException("Provide one support per face.", name);
            }
        }

        void ReadIncidentFaces(BrepVertexId? id, BrepEdgeId edge)
        {
            if (id is not { } vertex || !vertices.TryGetValue(vertex, out var incident))
                return;
            foreach (var use in GetRadialEdgeUses(edge))
                if (use.Face != faceUse.Face)
                    incident.Add(use.Face);
        }

        LocalReachSupport Support(BrepFaceId id)
        {
            if (!classes.TryGetValue(id, out var support))
            {
                var original = GetFace(id);
                var explicitSupport = supplied.TryGetValue(id, out var surface);
                if (!explicitSupport)
                {
                    if (original.ProceduralBlend is not null || original.ProceduralSweep is not null)
                        throw new NotSupportedException("A procedural support has no analytic section for this calculation.");
                    surface = (ISurface3d?)original.Plane ?? ReadLocalRadialSupport(original) ?? original.NurbsForm;
                }
                support = ClassifyLocalSupport(surface!, explicitSupport, original.SurfaceLabel is null);
                classes.Add(id, support);
            }
            return support;
        }
    }

    private readonly record struct LocalReachSupport(Plane3d? Plane = null, CylinderSurface3d? Cylinder = null,
        LocalOffsetSplineNet? Net = null, SphereSurface3d? Sphere = null, ConeSurface3d? Cone = null)
    {
        internal Section.AxialSupport? Radial => Cylinder is { } cylinder ? new(cylinder.Frame, cylinder.Radius, 0)
            : Cone is { } cone ? new(cone.Frame, cone.RadiusAtOrigin, cone.Slope) : null;

        internal Section.Quadric Quadric => Plane is { } plane ? new(plane) : Sphere is { } sphere ? new(sphere)
            : Radial is { } wall ? new(wall) : throw new NotSupportedException("The support has no quadratic equation.");

        internal double Distance(Point3d at, double tolerance) => Plane is { } plane ? Section.PlaneDistance(at, new(plane)) :
            Cylinder is { } cylinder ? Section.CylinderDistance(at, cylinder).Magnitude : Radial is { } radial ? radial.Distance(at, tolerance) :
            Quadric.Distance(new(at)).High;
    }

    private static ISurface3d? ReadLocalRadialSupport(BrepFace face)
    {
        var support = face.SurfaceLabel is SphereFaceLabel sphere ? new SphereSurface3d(sphere.Frame, sphere.Radius)
            : DraftedFaceSurface.ReadRadialSupport(face.SurfaceLabel);
        return support is not null && face.Surface.LiesOnAnalyticSupport(support) ? support : null;
    }

    private static LocalReachSupport ClassifyLocalSupport(ISurface3d surface, bool explicitlySupplied, bool bareFace) => surface switch
    {
        PlanarSurface3d plane => new(new Plane3d(plane.Origin, plane.Normal), null),
        CylinderSurface3d cylinder => new(null, cylinder),
        SphereSurface3d sphere => new(Sphere: sphere),
        ConeSurface3d cone => new(Cone: cone),
        BSplineSurface spline when explicitlySupplied => new(null, null, new(spline)),
        BSplineSurface spline when AffineSurfaceChart.TryCreate(spline, out var chart) => new(new Plane3d(chart.Frame.Origin, chart.Frame.ZAxis), null),
        BSplineSurface spline when spline.RecognizeAnalyticSupport(0) is CylinderSurface3d cylinder => new(null, cylinder),
        BSplineSurface spline when bareFace => new(null, null, new(spline)),
        HomogeneousBSplineSurface homogeneous when ExactRoundBuilder.ReadRoundSupportSpline(homogeneous) is { } spline => new(null, null, new(spline)),
        _ => throw new NotSupportedException("This support has no available certificate for local offset reach."),
    };

    private static double LocalEdgeShift(BSplineCurve curve, LocalReachSupport support, double tolerance, CancellationToken cancellationToken)
    {
        if (support.Cylinder is { } cylinder)
        {
            ReadCylindricalSection(curve, cylinder.Frame, out var at, out _, out _);
            return AddCylindricalRoundoff(curve, Section.CylinderDistance(at, cylinder).Magnitude);
        }
        if (support.Cone is not null)
        {
            try
            {
                return BoundConicalShift(curve, support.Radial!.Value, tolerance);
            }
            catch (NotSupportedException)
            {
                return LocalOffsetQuadricSections.BoundShift(curve, support.Quadric, tolerance, cancellationToken);
            }
        }
        if (support.Sphere is not null)
            return LocalOffsetQuadricSections.BoundShift(curve, support.Quadric, tolerance, cancellationToken);
        return BoundLocalConvexEdge(curve, point => support.Distance(point, tolerance), tolerance, cancellationToken);
    }

    private static Section.Meeting LocalEdgeMeeting(BSplineCurve curve, LocalReachSupport a, LocalReachSupport b,
        double tolerance, double sine, CancellationToken cancellationToken)
    {
        if (a.Net is { } firstNet)
            return new(LocalOffsetSplineSections.BoundEdge(curve, b.Plane ?? throw UnsupportedNetPair(), firstNet, tolerance, cancellationToken));
        if (b.Net is { } secondNet)
            return new(LocalOffsetSplineSections.BoundEdge(curve, a.Plane ?? throw UnsupportedNetPair(), secondNet, tolerance, cancellationToken));
        if (a.Plane is { } first && b.Plane is { } second)
        {
            if (AreLocalPlanesParallel(first, second, sine))
                return Section.PlaneDistance(second.Origin, new(first)) <= tolerance
                    ? new(BoundLocalConvexEdge(curve, point => a.Distance(point, tolerance), tolerance, cancellationToken)) : new(0, Apart: true);
            return new(BoundLocalConvexEdge(curve, point => Section.LineDistance(point, new(first), new(second)), tolerance, cancellationToken));
        }
        if (a.Sphere is not null || b.Sphere is not null || a.Cone is not null || b.Cone is not null)
        {
            try
            {
                return LocalConicEdgeMeeting(curve, a, b, tolerance);
            }
            catch (NotSupportedException)
            {
                return LocalOffsetQuadricSections.BoundEdge(curve, a.Quadric, b.Quadric, tolerance, cancellationToken);
            }
        }
        if (b.Plane.HasValue)
            (a, b) = (b, a);
        var cylinder = b.Cylinder!;
        ReadCylindricalSection(curve, cylinder.Frame, out var at, out var transverse, out var circular);
        Section.Meeting result;
        if (a.Plane is { } plane)
        {
            var alignment = Math.Abs(plane.Normal.Dot(cylinder.Frame.ZAxis));
            if (circular ? Math.Abs(alignment - 1) > 1e-13 : alignment > 1e-13)
                throw new NotSupportedException("The replacement plane varies across the cylindrical edge sections.");
            result = Section.MeetCylinder(at, new(plane), new(at, transverse), cylinder, tolerance);
        }
        else
        {
            if (circular)
                throw new NotSupportedException("A parallel-cylinder meeting needs a longitudinal edge.");
            var other = a.Cylinder!;
            var radical = Section.ReadRadicalPlane(cylinder, other);
            if (radical is null)
            {
                if (Math.Abs(cylinder.Radius - other.Radius) > tolerance)
                    return new(0, Apart: true);
                return new(AddCylindricalRoundoff(curve, Section.CylinderDistance(at, cylinder).Magnitude));
            }
            result = Section.MeetCylinder(at, radical.Value, new(at, transverse), cylinder, tolerance);
        }
        return result.Apart ? result : result with { Reach = AddCylindricalRoundoff(curve, result.Reach) };
    }

    private static double LocalCornerMeeting(Point3d at, LocalReachSupport a, LocalReachSupport b, LocalReachSupport c,
        double tolerance, double sine, CancellationToken cancellationToken, out bool onNet)
    {
        onNet = false;
        if (a.Plane is null && b.Plane is not null)
            (a, b) = (b, a);
        if (b.Plane is null && c.Plane is not null)
            (b, c) = (c, b);
        if (a.Plane is null && b.Plane is not null)
            (a, b) = (b, a);
        if (a.Net is not null || b.Net is not null || c.Net is not null)
        {
            if (a.Plane is not { } plane || b.Plane is not { } other || c.Net is not { } net)
                throw UnsupportedNetPair();
            if (AreLocalPlanesParallel(plane, other, sine))
                return 0;
            onNet = true;
            return LocalOffsetSplineSections.BoundCorner(at, plane, other, net, tolerance);
        }
        if (a.Sphere is not null || b.Sphere is not null || c.Sphere is not null || a.Cone is not null || b.Cone is not null || c.Cone is not null)
        {
            try
            {
                return LocalConicCornerMeeting(at, a, b, c, tolerance);
            }
            catch (NotSupportedException) when (a.Plane is { } plane)
            {
                if (b.Plane is { } other && AreLocalPlanesParallel(plane, other, sine))
                    return 0;
                return LocalOffsetQuadricSections.BoundCorner(at, plane, b.Quadric, c.Quadric, cancellationToken);
            }
        }
        if (a.Plane is not { } first)
        {
            if (a.Cylinder!.Frame.ZAxis.Cross(b.Cylinder!.Frame.ZAxis).Length <= 1e-13 &&
                a.Cylinder.Frame.ZAxis.Cross(c.Cylinder!.Frame.ZAxis).Length <= 1e-13)
                return 0;
            throw new NotSupportedException("The cylindrical corner has no supported closed-form meeting.");
        }
        if (b.Plane is not { } second)
            return Section.ReadRadicalPlane(b.Cylinder!, c.Cylinder!) is { } radical
                ? Section.MeetCylinder(at, new(first), radical, b.Cylinder!, tolerance).Reach : 0;
        if (c.Plane is not { } third)
            return AreLocalPlanesParallel(first, second, sine) ? 0 : Section.MeetCylinder(at, new(first), new(second), c.Cylinder!, tolerance).Reach;
        var determinant = first.Normal.Dot(second.Normal.Cross(third.Normal));
        return Math.Abs(determinant) <= Math.Max(sine, 1e-12) ? 0 : Section.CornerDistance(at, new(first), new(second), new(third));
    }

    private static bool AreLocalPlanesParallel(Plane3d a, Plane3d b, double sine) =>
        a.Normal.Cross(b.Normal).LengthSquared <= Math.Max(sine * sine, 1e-12);

    private static NotSupportedException UnsupportedNetPair() => new("A spline meeting requires a plane at the edge and two planes at the corner.");

    private static void ReadCylindricalSection(BSplineCurve curve, Frame3d frame, out Point3d at,
        out Vector3d transverse, out bool circular)
    {
        at = curve.Evaluate(curve.DomainStart);
        var axis = frame.ZAxis;
        if (curve.TryGetAnalyticGeometry(out var geometry))
        {
            if (geometry is LineSegment3d line && line.End.OffsetFrom(line.Start).TryNormalizeDirection(out var unit) &&
                unit.Cross(axis).Length <= 1e-13)
            {
                transverse = axis;
                circular = false;
                return;
            }
            if (geometry is CircularArc3d arc && arc.Circle.Frame.ZAxis.Cross(axis).Length <= 1e-13 &&
                arc.Circle.Center.OffsetFrom(frame.Origin).Cross(axis).Length <= CertifiedGeometry.Gamma(128) *
                    (1 + arc.Circle.Center.MaximumMagnitude + frame.Origin.MaximumMagnitude) &&
                axis.Cross(at.OffsetFrom(arc.Circle.Center)).TryNormalizeDirection(out transverse))
            {
                circular = true;
                return;
            }
        }
        throw new NotSupportedException("The edge is neither a longitudinal cylinder line nor a coaxial circular rim.");
    }

    private static double AddCylindricalRoundoff(BSplineCurve curve, double value)
    {
        var size = 1 + value;
        foreach (var point in curve.ControlPoints)
            size = Math.Max(size, point.MaximumMagnitude);
        return Math.BitIncrement(value + CertifiedGeometry.Gamma(512) * size);
    }

    private static double BoundLocalConvexEdge(BSplineCurve curve, Func<Point3d, double> distance, double tolerance,
        CancellationToken cancellationToken)
    {
        var size = 1d;
        foreach (var control in curve.ControlPoints)
            size = Math.Max(size, control.MaximumMagnitude);
        var pending = new Stack<(BSplineCurve Span, int Depth)>(curve.GetBezierSpans().Select(span => (span, 0)));
        var result = 0d;
        var seen = 0;
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (span, depth) = piece;
            seen++;
            var hull = 0d;
            foreach (var control in span.ControlPoints)
                hull = Math.Max(hull, distance(control));
            var minWeight = 1d;
            var maxWeight = 1d;
            foreach (var weight in span.Weights)
            {
                minWeight = Math.Min(minWeight, weight);
                maxWeight = Math.Max(maxWeight, weight);
            }
            var error = CertifiedGeometry.Gamma(16 * (span.Degree + 2) * (depth + 1)) * size * (maxWeight / minWeight);
            hull = Math.BitIncrement(hull + error);
            var terminals = Math.Max(distance(span.ControlPoints[0]), distance(span.ControlPoints[^1]));
            var middle = span.DomainStart + (span.DomainEnd - span.DomainStart) * .5;
            if (hull > Math.Max(result, terminals + tolerance) && depth < 40 && seen < 4096 &&
                span.DomainStart < middle && middle < span.DomainEnd)
            {
                pending.Push((span.Extract(new(span.DomainStart, middle)), depth + 1));
                pending.Push((span.Extract(new(middle, span.DomainEnd)), depth + 1));
            }
            else
                result = Math.Max(result, hull);
        }
        return result;
    }
}
