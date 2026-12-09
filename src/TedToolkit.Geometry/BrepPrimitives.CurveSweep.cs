// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmPrimitiveCreation::CreateCurveSweep in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls profile placement, transport, and capping in a curve sweep.</summary>
/// <param name="CapEnds">Cap the ends of an open sweep of closed planar profiles.</param>
/// <param name="TranslateProfile">Keep the initial section orientation and size fixed along the path.</param>
/// <param name="CenterProfile">Anchor the profile control bounds' center. False anchors the first curve's initial point.</param>
/// <param name="OrientProfilePerpendicular">Align the profile plane with the initial path tangent before sweeping.</param>
/// <param name="MoveToProfile">Anchor the result at the original profile location. False places it at the start of the path.</param>
/// <param name="Tolerance">The positive model-space fitting and connection tolerance.</param>
public sealed record CurveSweepOptions(bool CapEnds = false, bool TranslateProfile = false,
    bool CenterProfile = false, bool OrientProfilePerpendicular = false, bool MoveToProfile = false, double Tolerance = 1e-5)
{
    /// <summary>Uses the path's first point as the section anchor, preserving the authored position at the first station.</summary>
    public bool ProfileAtPathStart { get; init; }

    /// <summary>Gets the world-space direction used to keep rotating sweep sections upright.</summary>
    /// <value>A finite nonzero vector, or <see langword="null"/> to use the default moving frame.</value>
    /// <remarks>The moving frame projects this direction perpendicular to the path tangent. Translational sweeps ignore it.</remarks>
    public Vector3d? UpDirection { get; init; }
}

/// <summary>Defines the scale of a transported profile from the distance between two curves.</summary>
/// <param name="Reference">The bounded spline that receives the closest-point projections.</param>
/// <param name="Guide">The source of the sampled positions. Its domain is mapped to that of the path.</param>
public sealed record CurveSweepScale(BSplineCurve Reference, BSplineCurve Guide);

/// <summary>A swept body and the face IDs produced for each part of its boundary.</summary>
public sealed class CurveSweepResult
{
    private readonly BrepFaceId[] _startFaces;
    private readonly BrepFaceId[] _sideFaces;
    private readonly BrepFaceId[] _endFaces;

    internal CurveSweepResult(Brep body, int sideCount, int startCount)
    {
        Body = body;
        _sideFaces = FaceRange(0, sideCount);
        _startFaces = FaceRange(sideCount, startCount);
        _endFaces = FaceRange(sideCount + startCount, body.Faces.Length - sideCount - startCount);
    }

    /// <summary>Gets the body containing the faces.</summary>
    public Brep Body { get; }

    /// <summary>Gets the start-cap face IDs.</summary>
    public ReadOnlySpan<BrepFaceId> StartFaces => _startFaces;

    /// <summary>Gets the swept side face IDs.</summary>
    public ReadOnlySpan<BrepFaceId> SideFaces => _sideFaces;

    /// <summary>Gets the end-cap face IDs.</summary>
    public ReadOnlySpan<BrepFaceId> EndFaces => _endFaces;

    private static BrepFaceId[] FaceRange(int start, int count) => Enumerable.Range(start, count).Select(i => new BrepFaceId(i)).ToArray();
}

public static partial class BrepPrimitives
{
    /// <summary>Sweeps bounded profile splines along a spline path and returns the generated face IDs.</summary>
    /// <param name="profileCurves">The profile boundary splines. Capped sweeps require closed planar loops.</param>
    /// <param name="path">The bounded path, with regular tangents for rotating sections.</param>
    /// <param name="options">Placement, transport, and cap choices. Null uses the native defaults.</param>
    /// <param name="scale">Optional uniform scaling for rotating sections based on normalized guide distances.</param>
    /// <returns>The body and the start-cap, side, and end-cap face IDs in that body.</returns>
    /// <remarks>Path and profile geometry remain unchanged. The guide is sampled at equally spaced path
    /// parameters after reparameterization. Each closest distance to its reference is divided by the first distance.
    /// A terminal section collapsed by zero scale has a singular trim. It cannot bound a planar cap.</remarks>
    /// <exception cref="ArgumentNullException">The path or a supplied curve is null.</exception>
    /// <exception cref="ArgumentException">The profile, requested caps, path, or reference distance is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fitting tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The scale, connecting sections, or output geometry cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The path runs along the upright direction.</exception>
    public static CurveSweepResult CreateCurveSweep(ReadOnlySpan<BSplineCurve> profileCurves, BSplineCurve path,
        CurveSweepOptions? options = null, CurveSweepScale? scale = null) =>
        CreateCurveSweepCore(profileCurves, path, options ?? new(), scale);

    private static CurveSweepResult CreateCurveSweepCore(ReadOnlySpan<BSplineCurve> profileCurves, BSplineCurve path,
        CurveSweepOptions options, CurveSweepScale? scale, Span<Transform3d> placements = default,
        Vector3d? upDirection = null, bool? closedPath = null)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (options.TranslateProfile)
            upDirection = null;
        else if (options.UpDirection is { } requested)
        {
            if (!requested.TryNormalizeDirection(out var unit))
                throw new ArgumentException("An upright sweep needs a finite nonzero up direction.", nameof(options));
            upDirection = unit;
        }
        var tolerance = options.Tolerance;
        var input = SplitSweepCurves(profileCurves, tolerance);
        var trajectory = path.Extract(new(path.DomainStart, path.DomainEnd));
        var (pathStart, firstTangent) = trajectory.EvaluateWithDerivative(trajectory.DomainStart);
        var (pathEnd, lastTangent) = trajectory.EvaluateWithDerivative(trajectory.DomainEnd, SplineKnotSide.Left);
        if (!firstTangent.TryNormalizeDirection(out var tangent) ||
            !Frame3d.TryCreateAxes(tangent, null, out _, out var transverse, out _))
            throw new ArgumentException("The trajectory is missing a regular initial tangent.", nameof(path));
        var frame = MakeFrame(default, tangent, transverse);
        if (upDirection is { } up)
            frame = MakeFrame(default, tangent, BSplineSurface.GetUprightSweepNormal(tangent, up).Cross(tangent));
        else if (!placements.IsEmpty && CurvePlanarity.TryGetPlane([trajectory], 1e-5, out var planar) &&
            Math.Abs(planar.Plane.Normal.Dot(tangent)) < 1e-6)
            frame = MakeFrame(default, tangent, planar.Plane.Normal.Cross(tangent));
        var scaleField = scale is null || options.TranslateProfile ? null : BuildCurveSweepScale(trajectory, scale);
        var anchor = options.ProfileAtPathStart ? pathStart : options.CenterProfile ? GetProfileCenter(input) : input[0].ControlPoints[0];
        if (options.MoveToProfile)
            trajectory = MapProfile(trajectory, point => anchor.Along(point.OffsetFrom(pathStart), 1));

        var local = Array.ConvertAll(input, curve => MapProfile(curve, point => frame.ToLocal(point.OffsetFrom(anchor)).AsPoint()));
        if (options.OrientProfilePerpendicular)
            OrientSweepSections(local, tolerance);
        var profile = BuildSweepProfile(local, tolerance, _ => new(1, 0, 0));
        if (options.CapEnds && profile.CapFrame is null)
            throw new ArgumentException("Capping a curve sweep requires closed coplanar profiles.", nameof(profileCurves));

        var pieces = options.TranslateProfile ? SplitSweepCurves([trajectory], tolerance, normalizeParameters: false,
            requireParametricContinuity: options.ProfileAtPathStart) : [trajectory];
        var walls = new BSplineSurface[pieces.Length][];
        var wallDefinitions = new BrepSweepSurface3d?[pieces.Length][];
        for (var band = 0; band < walls.Length; band++)
        {
            var span = pieces[band];
            var translate = options.TranslateProfile || placements.IsEmpty && upDirection is null && scaleField is null &&
                span.TryReadOffsetLine(tolerance / 1000, out _);
            var surfaces = new BSplineSurface[profile.Edges.Length];
            var definitions = new BrepSweepSurface3d?[surfaces.Length];
            for (var edge = 0; edge < surfaces.Length; edge++)
            {
                var section = profile.Edges[edge].Curve;
                if (translate)
                    surfaces[edge] = BSplineSurface.CreateTranslationalSweep(MapProfile(section, frame.ToWorld), span).SwapUV();
                else if (placements.IsEmpty && upDirection is null)
                    surfaces[edge] = BSplineSurface.CreatePathFrameSweep(section, span, frame.ZAxis, tolerance, scaleField);
                else
                {
                    surfaces[edge] = BSplineSurface.CreatePlacedPathFrameSweep(section, span, frame.ZAxis, upDirection,
                        tolerance, edge == 0 ? placements : default, scaleField, out var definition);
                    if (definition is not null)
                        definitions[edge] = new(definition);
                }
            }
            walls[band] = surfaces;
            wallDefinitions[band] = definitions;
        }
        if (!placements.IsEmpty)
        {
            var fromWorld = Transform3d.FromFrame(frame.Translate(pathStart.OffsetFrom(default)).Inverse());
            placements[0] = Transform3d.Identity;
            placements[1] = fromWorld.Then(placements[1]);
            placements[2] = fromWorld.Then(placements[2]);
        }

        var first = ReadSections(walls[0], atStart: true);
        var last = ReadSections(walls[^1], atStart: false);
        var closed = (closedPath ?? (pathEnd.OffsetFrom(pathStart).Length <= tolerance &&
            (options.TranslateProfile && options.ProfileAtPathStart ||
                lastTangent.TryNormalizeDirection(out var endDirection) && tangent.Subtract(endDirection).Length <= 1e-7))) &&
            SectionsAgree(first, last);
        var boundary = new SolidBoundary();
        var start = AddCurveSweepStation(boundary, profile, first, tolerance);
        var previous = start;
        for (var i = 0; i < walls.Length; i++)
        {
            var band = walls[i];
            if (i > 0 && !SectionsAgree(previous.Sections, ReadSections(band, atStart: true)))
                throw new ArithmeticException("Adjacent sweep bands do not meet.");
            var final = i == walls.Length - 1;
            var next = final && closed ? start :
                AddCurveSweepStation(boundary, profile, final ? last : ReadSections(band, atStart: false), tolerance);
            AddCurveSweepBand(boundary, profile, band, previous, next, definitions: wallDefinitions[i]);
            previous = next;
        }

        var sideCount = boundary.FaceCount;
        if (closed && profile.CapFrame is not null)
            return new(boundary.BuildClosedPathSweep(profile, walls.Length), sideCount, 0);
        var startCount = 0;
        if (!closed && options.CapEnds)
        {
            Cap(start, reverse: false);
            startCount = boundary.FaceCount - sideCount;
            Cap(previous, reverse: true);
        }
        return new(boundary.BuildSweep(), sideCount, startCount);

        bool SectionsAgree(BSplineCurve[] a, BSplineCurve[] b)
        {
            for (var i = 0; i < a.Length; i++)
                if (!SweepSectionsAgree(a[i], b[i], tolerance))
                    return false;
            return true;
        }

        void Cap(CurveSweepStation station, bool reverse)
        {
            if (Array.Exists(station.Edges, edge => edge is null) ||
                !CurveLoops.TryOrder(station.Sections, out var ordering, tolerance))
                throw new ArgumentException("The generated section does not bound a planar cap.", nameof(profileCurves));
            var plane = ordering.Plane;
            foreach (var section in station.Sections)
                foreach (var point in section.ControlPoints)
                    if (!(Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance))
                        throw new ArgumentException("The generated section exceeds the cap planarity tolerance.", nameof(profileCurves));
            var chart = Frame3d.FromPlane(plane.Normal, 0).Translate(plane.Origin.OffsetFrom(default));
            var edges = new ProfileEdge[profile.Edges.Length];
            for (var i = 0; i < edges.Length; i++)
                edges[i] = profile.Edges[i] with { Curve = station.Sections[i] };
            var ids = Array.ConvertAll(station.Edges, edge => edge!.Value);
            AddProfileCaps(boundary, profile with { Edges = edges, CapFrame = chart }, chart, ids, reverse);
        }
    }

    private static void OrientSweepSections(BSplineCurve[] sections, double tolerance)
    {
        var x = new Vector3d(1, 0, 0);
        var normal = CurveLoops.TryOrder(sections, out var ordering, tolerance) ? ordering.Plane.Normal :
            InferProfileTurnNormal(sections, closed: false);
        if (normal == default && !x.Cross(sections[0].EvaluateWithDerivative(0).Derivative).TryNormalizeDirection(out normal))
            throw new ArgumentException("The profile is missing an orientation for alignment.", nameof(sections));
        if (normal.X < 0)
            normal = normal.Scale(-1);
        var rotation = RotateProfileToX(normal);
        for (var i = 0; i < sections.Length; i++)
            sections[i] = MapProfile(sections[i], rotation.ToWorld);
    }

    private static BSplineCurve BuildCurveSweepScale(BSplineCurve path, CurveSweepScale scale)
    {
        ArgumentNullException.ThrowIfNull(scale.Reference);
        ArgumentNullException.ThrowIfNull(scale.Guide);
        var domain = new ParameterInterval(path.DomainStart, path.DomainEnd);
        var guide = scale.Guide.Reparameterize(domain);
        var divisions = Math.Max(30, checked(10 * Math.Max(CountUnique(path.Knots), CountUnique(guide.Knots))));
        var parameters = new double[divisions + 1];
        var values = new Point3d[parameters.Length];
        var distance0 = Distance(domain.Min);
        if (!(distance0 > 0 && double.IsFinite(distance0)))
            throw new ArgumentException("The starting guide-to-reference distance must be positive.", nameof(scale));
        for (var i = 0; i <= divisions; i++)
        {
            var site = domain.Evaluate((double)i / divisions);
            parameters[i] = site;
            var factor = i == 0 ? 1 : Distance(site) / distance0;
            if (!double.IsFinite(factor))
                throw new ArithmeticException("A sweep scale is outside the finite coordinate range.");
            values[i] = new(factor, factor, factor);
        }
        return BSplineCurve.Interpolate(values, parameters);

        double Distance(double site) => scale.Reference.DropPoint(guide.Evaluate(site)).Solution is { } projection
            ? projection.Distance : throw new ArithmeticException("A scale guide point could not be projected.");

        static int CountUnique(ReadOnlySpan<double> knots)
        {
            var count = 1;
            for (var i = 1; i < knots.Length; i++)
                if (knots[i] != knots[i - 1])
                    count++;
            return count;
        }
    }

    private static BSplineCurve[] ReadSections(BSplineSurface[] band, bool atStart) =>
        Array.ConvertAll(band, surface => surface.CreateIsoCurveAtU(atStart ? surface.DomainU.Start : surface.DomainU.End));

    private static CurveSweepStation AddCurveSweepStation(SolidBoundary boundary, SweepProfile profile,
        BSplineCurve[] sections, double tolerance, BrepVertexId?[]? sharedVertices = null)
    {
        var vertices = new BrepVertexId[profile.Vertices.Length];
        var edges = new BrepEdgeId?[sections.Length];
        var endpoint = sections[0].ControlPoints[0];
        if (sections.All(section => section.ControlPoints.IndexOfAnyExcept(endpoint) < 0))
        {
            Array.Fill(vertices, sharedVertices?.FirstOrDefault(vertex => vertex.HasValue) ?? boundary.AddVertex(endpoint));
            return new(vertices, sections, edges);
        }
        var points = new Point3d?[vertices.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = profile.Edges[i];
            var section = sections[i];
            var firstVertex = GetVertex(edge.Start, section.ControlPoints[0]);
            var lastVertex = GetVertex(edge.End, section.ControlPoints[^1]);
            edges[i] = boundary.AddSplineEdge(section, firstVertex, lastVertex);
        }
        return new(vertices, sections, edges);

        BrepVertexId GetVertex(int vertex, Point3d point)
        {
            if (points[vertex] is not { } current)
            {
                points[vertex] = point;
                vertices[vertex] = sharedVertices?[vertex] ?? boundary.AddVertex(point);
            }
            else if (current.OffsetFrom(point).Length > tolerance)
                throw new ArithmeticException("The swept section endpoints do not meet.");
            return vertices[vertex];
        }
    }

    private static void AddCurveSweepBand(SolidBoundary boundary, SweepProfile profile, BSplineSurface[] band,
        CurveSweepStation start, CurveSweepStation end, ReadOnlySpan<IBrepFaceLabel?> labels = default,
        ReadOnlySpan<BrepSweepSurface3d?> definitions = default, double collapseTolerance = 0)
    {
        var rails = new SweepVertex?[profile.Vertices.Length];
        for (var i = 0; i < band.Length; i++)
        {
            var surface = band[i];
            var edge = profile.Edges[i];
            var low = Rail(edge.Start, surface, surface.DomainV.Start);
            var high = Rail(edge.End, surface, surface.DomainV.End);
            AddSweptFace(boundary, surface, low, high, start.Edges[i], end.Edges[i],
                label: labels.IsEmpty ? null : labels[i], sweep: definitions.IsEmpty ? null : definitions[i]);
        }

        SweepVertex Rail(int index, BSplineSurface surface, double v)
        {
            if (rails[index] is { } existing)
                return existing;
            var from = start.Vertices[index];
            var to = end.Vertices[index];
            var path = surface.CreateIsoCurveAtV(v);
            BrepEdgeId? rail = from == to && FitsSweepPoint(path, path.ControlPoints[0], collapseTolerance)
                ? null : boundary.AddSplineEdge(path, from, to);
            var created = new SweepVertex(from, to, rail, null);
            rails[index] = created;
            return created;
        }
    }

    private static bool FitsSweepPoint(BSplineCurve curve, Point3d point, double tolerance)
    {
        if (tolerance == 0)
            return curve.ControlPoints.IndexOfAnyExcept(point) < 0;
        foreach (var control in curve.ControlPoints)
            if (control.OffsetFrom(point).Length > tolerance)
                return false;
        return true;
    }

    private sealed record CurveSweepStation(BrepVertexId[] Vertices, BSplineCurve[] Sections, BrepEdgeId?[] Edges);
}
