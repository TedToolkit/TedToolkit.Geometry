// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the split toroidal chain continuation in SolidCore's blend/fillet_removal/chain.rs. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Removes both patches of a closed toroidal round between a hemisphere and its base plane.</summary>
    /// <param name="body">The outward solid containing the round.</param>
    /// <param name="faces">The two round faces in the source snapshot, in either order.</param>
    /// <param name="sharpened">The restored solid on success, or <see langword="null"/> on refusal.</param>
    /// <param name="sharpEdges">The two restored circular edge IDs in the order of <paramref name="faces"/>, or an empty array on refusal.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for certifying the selected chain.</param>
    /// <returns>True when the two patches form the complete compatible round and the restored solid passes validation.</returns>
    /// <remarks>The surviving support coordinates are extended to the two crest segments. Each source contact rail must provide a positive stored tolerance.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or a face ID is invalid.</exception>
    public static bool TryRemoveRoundChain(Brep body, ReadOnlySpan<BrepFaceId> faces,
        [NotNullWhen(true)] out Brep? sharpened, out BrepEdgeId[] sharpEdges, double tolerance = 1e-8)
    {
        sharpEdges = [];
        if (!TryRemoveRoundChainCore(body, faces, out sharpened, out _, out var firstBandStartsAtSeam, out _, tolerance))
            return false;
        sharpEdges = firstBandStartsAtSeam ? [new(0), new(1)] : [new(1), new(0)];
        return true;
    }

    /// <summary>Removes the closed round chain and identifies each restored entity's source in the original solid.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="faces">The two round faces in the source snapshot.</param>
    /// <param name="sharpened">The restored solid on success, or <see langword="null"/> on refusal.</param>
    /// <param name="faceSources">Original face IDs in new face index order, or an empty array on refusal.</param>
    /// <param name="edgeSources">Original retained edge IDs in new edge index order, or an empty array on refusal.</param>
    /// <param name="trimRefusal">A paired source rail whose replacement trim failed lift certification.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for certifying the selected chain.</param>
    /// <returns>True when the chain can be removed and its retained source entities can be identified.</returns>
    internal static bool TryRemoveRoundChainWithSources(Brep body, ReadOnlySpan<BrepFaceId> faces,
        [NotNullWhen(true)] out Brep? sharpened, out ImmutableArray<BrepFaceId> faceSources,
        out ImmutableArray<BrepEdgeId> edgeSources, out RoundChainRailTrimRefusal? trimRefusal, double tolerance)
    {
        sharpened = null;
        faceSources = [];
        edgeSources = [];
        if (!TryRemoveRoundChainCore(body, faces, out var result, out var section, out var firstBandStartsAtSeam,
                out trimRefusal, tolerance) ||
            !TryGetHemisphereCrestSource(body, faces[0], faces[1], section.First, out var first) ||
            !TryGetHemisphereCrestSource(body, faces[1], faces[0], section.Second, out var second))
            return false;
        sharpened = result;
        faceSources = [section.Dome, section.Cap];
        edgeSources = firstBandStartsAtSeam ? [first, second, section.Seam] : [second, first, section.Seam];
        return true;
    }

    private static bool TryRemoveRoundChainCore(Brep body, ReadOnlySpan<BrepFaceId> faces,
        [NotNullWhen(true)] out Brep? sharpened, out HemisphereChainSection section, out bool firstBandStartsAtSeam,
        out RoundChainRailTrimRefusal? trimRefusal, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        foreach (var id in faces)
            if ((uint)id.Index >= (uint)body.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));

        sharpened = null;
        section = default;
        firstBandStartsAtSeam = false;
        trimRefusal = null;
        if (faces is not [var first, var second] || first == second ||
            (body.Faces.Length, body.Loops.Length, body.Edges.Length, body.Vertices.Length, body.Shells.Length) != (4, 4, 7, 5, 2) ||
            body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            if (!HasBoundedHemisphereChainGeometry(body, first, second) ||
                !TryReadHemisphereChain(body, first, second, tolerance, out section) || !body.CheckOutwardSolid().IsOutward ||
                !TryContinueHemisphereChain(body, section, tolerance, out var result, out firstBandStartsAtSeam, out trimRefusal) ||
                !result.CheckOutwardSolid().IsOutward)
                return false;
            sharpened = result;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    internal readonly record struct RoundChainRailTrimRefusal(BrepEdgeId CapRail, BrepEdgeId OppositeRail, double Tolerance);

    private readonly record struct HemisphereChainSection(Frame3d Frame, double Radius, double Level, double DomeHeight,
        BrepFaceId Dome, BrepFaceId Cap, AffineSurfaceChart CapChart, BrepVertexId Pole, BrepEdgeId Seam,
        BrepVertexId OppositeDomeVertex, Circle3d CapCircle, HemisphereRailPair First, HemisphereRailPair Second);

    private readonly record struct HemisphereRailPair(BrepEdgeId Dome, BrepEdgeId Cap, double Tolerance);

    private static bool TryGetHemisphereCrestSource(Brep body, BrepFaceId band, BrepFaceId otherBand,
        HemisphereRailPair pair, out BrepEdgeId source)
    {
        source = default;
        var loop = body.GetLoop(body.GetFace(band).Loops[0]);
        if (loop.TrimCount != 4)
            return false;
        // SolidCore begins at the first selected rib in the upward loop and keeps the following rail.
        // The stored trims are in natural loop order, regardless of the face's primary side.
        for (var i = 0; i < loop.TrimCount; i++)
        {
            if (loop.GetTrim(i).Edge is not { } id || body.GetRadialEdgeUses(id) is not [var a, var b] ||
                !(a.Face == band && b.Face == otherBand || a.Face == otherBand && b.Face == band))
                continue;
            if (loop.GetTrim((i + 1) % loop.TrimCount).Edge is not { } keep || keep != pair.Cap && keep != pair.Dome)
                return false;
            source = keep;
            return true;
        }
        return false;
    }

    private static bool TryReadHemisphereChain(Brep body, BrepFaceId first, BrepFaceId second, double tolerance,
        out HemisphereChainSection section, bool requireEquatorialCap = true)
    {
        section = default;
        var fixedFaces = Enumerable.Range(0, 4).Select(i => new BrepFaceId(i)).Where(id => id != first && id != second).ToArray();
        if (!AffineSurfaceChart.TryCreate(body.GetFace(fixedFaces[0]).Surface, out var capChart))
        {
            (fixedFaces[0], fixedFaces[1]) = (fixedFaces[1], fixedFaces[0]);
            if (!AffineSurfaceChart.TryCreate(body.GetFace(fixedFaces[0]).Surface, out capChart))
                return false;
        }
        var cap = fixedFaces[0];
        var dome = fixedFaces[1];
        if (body.GetFace(cap).SurfaceLabel is not null || body.GetFace(dome).SurfaceLabel is not (null or SphereFaceLabel))
            return false;
        var firstEdges = body.GetFaceEdgeIds(first);
        var secondEdges = body.GetFaceEdgeIds(second);
        var ribs = firstEdges.Intersect(secondEdges).ToArray();
        var capRails = body.GetFaceEdgeIds(cap);
        var domeEdges = body.GetFaceEdgeIds(dome);
        var domeRails = domeEdges.Intersect(firstEdges.Union(secondEdges)).ToArray();
        if (firstEdges.Length != 4 || secondEdges.Length != 4 || ribs.Length != 2 || capRails.Length != 2 ||
            domeEdges.Length != 3 || domeRails.Length != 2 || !OwnsOneRailPerBand(capRails) || !OwnsOneRailPerBand(domeRails) ||
            !TryReadRailPair(body, capRails, tolerance / 8, out var capCircle, out var capVertices) ||
            !TryReadRailPair(body, domeRails, tolerance / 8, out var domeCircle, out var domeVertices) ||
            capVertices.Intersect(domeVertices).Any())
            return false;

        var seamId = domeEdges.Except(domeRails).Single();
        var seam = body.GetEdge(seamId);
        if (seam.StartVertex is not { } start || seam.EndVertex is not { } end || start == end ||
            domeVertices.Contains(start) == domeVertices.Contains(end) ||
            body.GetRadialEdgeUses(seamId) is not [var sideA, var sideB] || sideA.Face != dome || sideB.Face != dome)
            return false;
        var poleId = domeVertices.Contains(start) ? end : start;
        if (capVertices.Contains(poleId))
            return false;

        var fit = tolerance / 8;
        var pole = body.GetVertex(poleId).Point;
        var axis = capChart.Frame.ZAxis;
        if (pole.OffsetFrom(capCircle.Center).Dot(axis) < 0)
            axis = axis.Scale(-1);
        var height = pole.OffsetFrom(domeCircle.Center).Dot(axis);
        if (!(height > tolerance))
            return false;
        var radius = .5 * (height + domeCircle.Radius * (domeCircle.Radius / height));
        var major = capCircle.Radius;
        var minor = radius * ((domeCircle.Radius - major) / domeCircle.Radius);
        var center = pole.Along(axis, -radius);
        var level = capCircle.Center.OffsetFrom(center).Dot(axis);
        var domeHeight = domeCircle.Center.OffsetFrom(center).Dot(axis);
        if (!(minor > tolerance && radius - minor > tolerance && major - minor > tolerance && domeHeight > level + tolerance) ||
            requireEquatorialCap && Math.Abs(level) > fit || Math.Abs(capChart.Frame.ToLocal(capCircle.Center).Z) + capChart.Resolution > fit ||
            !OnAxis(capCircle.Center, major, capCircle.Frame.ZAxis) || !OnAxis(domeCircle.Center, domeCircle.Radius, domeCircle.Frame.ZAxis) ||
            Math.Abs(domeHeight - radius / (radius - minor) * (level + minor)) > fit)
            return false;
        var anchor = domeVertices.Contains(start) ? start : end;
        var radial = Radial(body.GetVertex(anchor).Point);
        var domeSupport = body.GetFace(dome).Surface;
        if (!Frame3d.TryCreateFromStep(center, axis, radial, out var frame) ||
            !domeSupport.LiesOnAnalyticSupport(new SphereSurface3d(frame, radius)) || !FitsHeight(domeSupport, domeHeight, radius) ||
            body.GetFace(dome).SurfaceLabel is SphereFaceLabel sphereLabel &&
            !domeSupport.LiesOnAnalyticSupport(new SphereSurface3d(sphereLabel.Frame, sphereLabel.Radius)))
            return false;

        var torus = new TorusSurface3d(frame.Translate(axis.Scale(level + minor)), major, minor);
        foreach (var id in new[] { first, second })
        {
            var face = body.GetFace(id);
            var surface = face.Surface;
            if (face.SurfaceLabel is not (null or TorusFaceLabel) || !surface.LiesOnAnalyticSupport(torus) || !FitsHeight(surface, level, domeHeight))
                return false;
        }
        var ribDomeJunctions = new HashSet<BrepVertexId>();
        foreach (var id in ribs)
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                !(capVertices.Contains(a) && domeVertices.Contains(b) || capVertices.Contains(b) && domeVertices.Contains(a)) ||
                !ribDomeJunctions.Add(domeVertices.Contains(a) ? a : b))
                return false;
            var p = Radial(body.GetVertex(a).Point);
            var q = Radial(body.GetVertex(b).Point);
            if (!p.TryNormalizeDirection(out var longitude) || p.Dot(q) <= 0 || longitude.Cross(q).Length > fit ||
                !TryReadOpenCircle(edge, fit, out var rib, out var span) ||
                rib.Center.OffsetFrom(torus.Frame.Origin.Along(longitude, major)).Length > fit || Math.Abs(rib.Radius - minor) > fit ||
                rib.Frame.ZAxis.Cross(axis.Cross(longitude)).Length * minor > fit ||
                Math.Abs(span - (Math.PI / 2 + Math.Atan2(domeHeight - level - minor, domeCircle.Radius - major))) * minor > fit)
                return false;
        }
        if (!LiesInMeridian(seam, frame.YAxis) || !CheckHemisphereChainSeams(body, firstEdges.Union(secondEdges), seamId, tolerance))
            return false;
        if (!TryReadPair(firstEdges, out var firstPair) || !TryReadPair(secondEdges, out var secondPair))
            return false;
        var opposite = domeVertices.Single(id => id != anchor);
        section = new(frame, radius, level, domeHeight, dome, cap, capChart, poleId, seamId, opposite, capCircle, firstPair, secondPair);
        return true;

        bool OwnsOneRailPerBand(BrepEdgeId[] rails) =>
            rails.Count(firstEdges.Contains) == 1 && rails.Count(secondEdges.Contains) == 1;

        bool TryReadPair(BrepEdgeId[] bandEdges, out HemisphereRailPair pair)
        {
            pair = default;
            var onDome = domeRails.Single(bandEdges.Contains);
            var onCap = capRails.Single(bandEdges.Contains);
            var a = body.GetEdge(onDome).Tolerance;
            var b = body.GetEdge(onCap).Tolerance;
            if (!(a > 0 && b > 0 && double.IsFinite(a) && double.IsFinite(b)))
                return false;
            pair = new(onDome, onCap, Math.Min(a, b));
            return true;
        }

        Vector3d Radial(Point3d point)
        {
            var offset = point.OffsetFrom(center);
            return offset.Subtract(axis.Scale(offset.Dot(axis)));
        }

        bool OnAxis(Point3d point, double scale, Vector3d normal) =>
            Radial(point).Length <= fit && axis.Cross(normal).Length * scale <= fit;

        bool FitsHeight(BSplineSurface surface, double min, double max)
        {
            foreach (var point in surface.ControlPoints)
            {
                var z = point.OffsetFrom(center).Dot(axis);
                if (!(min - fit <= z && z <= max + fit))
                    return false;
            }
            return true;
        }

        bool LiesInMeridian(BrepEdge edge, Vector3d normal)
        {
            // Use the complete bounded carrier's positive-weight control hull for the meridian condition.
            var carrier = edge.Curve switch
            {
                BSplineCurve curve => curve,
                HomogeneousBSplineCurve value when value.TryToBSplineCurve(out var converted) => converted,
                CircularArc3d arc => arc.ToBSplineCurve(),
                _ => null,
            };
            return carrier is not null && carrier.Extract(edge.Interval).ControlPoints.ToArray()
                .All(point => Math.Abs(point.OffsetFrom(center).Dot(normal)) <= fit);
        }
    }

    private static bool TryReadRailPair(Brep body, BrepEdgeId[] ids, double fit, out Circle3d first, out BrepVertexId[] ends)
    {
        first = default;
        ends = [];
        var a = body.GetEdge(ids[0]);
        var b = body.GetEdge(ids[1]);
        if (a.StartVertex is not { } start || a.EndVertex is not { } end || start == end || !JoinsRails(b, start, end) ||
            !TryReadOpenCircle(a, fit, out first, out var sweepA) || !TryReadOpenCircle(b, fit, out var second, out var sweepB) ||
            Math.Abs(first.Radius - second.Radius) > fit || first.Center.OffsetFrom(second.Center).Length > fit ||
            first.Frame.ZAxis.Cross(second.Frame.ZAxis).Length * first.Radius > fit ||
            Math.Max(Math.Abs(sweepA - Math.PI), Math.Abs(sweepB - Math.PI)) * first.Radius > fit)
            return false;
        var diameter = body.GetVertex(end).Point.OffsetFrom(body.GetVertex(start).Point);
        if (!first.Frame.ZAxis.Cross(diameter).TryNormalizeDirection(out var lateral))
            return false;
        var acrossA = a.Curve.Evaluate(a.Interval.Midpoint).OffsetFrom(first.Center).Dot(lateral);
        var acrossB = b.Curve.Evaluate(b.Interval.Midpoint).OffsetFrom(first.Center).Dot(lateral);
        if (!(Math.Abs(acrossA) > fit && Math.Abs(acrossB) > fit && Math.Sign(acrossA) != Math.Sign(acrossB)))
            return false;
        ends = [start, end];
        return true;
    }

    private static bool CheckHemisphereChainSeams(Brep body, IEnumerable<BrepEdgeId> boundary, BrepEdgeId sphereSeam, double tolerance)
    {
        if (!body.TryBoundEdgeTrimGap(sphereSeam, tolerance, out _))
            return false;
        var exterior = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region).IsExterior);
        var uses = exterior.Faces.ToArray().ToDictionary(use => use.Face);
        foreach (var id in boundary)
        {
            if (body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                !body.TryBoundEdgeTrimGap(id, tolerance, out _))
                return false;
            var interval = body.GetEdge(id).Interval;
            foreach (var station in new[] { .25, .5, .75 })
            {
                var parameter = interval.Evaluate(station);
                if (!body.TryGetEdgeUseFaceFrame(a, parameter, uses[a.Face], out var frameA) ||
                    !body.TryGetEdgeUseFaceFrame(b, parameter, uses[b.Face], out var frameB) ||
                    frameA.Normal.Direction.Dot(frameB.Normal.Direction) < 1 - 1e-9)
                    return false;
            }
        }
        return true;
    }

    private static bool HasBoundedHemisphereChainGeometry(Brep body, BrepFaceId first, BrepFaceId second)
    {
        foreach (var face in body.Faces)
            if (face.Loops.Length != 1 || face.Surface is not { DegreeU: <= 3, DegreeV: <= 3, ControlPointCountU: <= 16, ControlPointCountV: <= 16 } ||
                face.MassAttribute is not null || face.ScrewSweepDefinition is not null || face.ProceduralSweep is not null ||
                face.ProceduralBlend is not null || face.DraftedSurface is not null || face.SurfaceLabel is not (null or SphereFaceLabel or TorusFaceLabel))
                return false;
        foreach (var vertex in body.Vertices)
            if (vertex.MassAttribute is not null)
                return false;
        foreach (var loop in body.Loops)
        {
            if (loop.Vertex is not null || loop.TrimCount is < 2 or > 6)
                return false;
            for (var i = 0; i < loop.TrimCount; i++)
                if (!Bounded(loop.GetTrim(i).ParameterCurve))
                    return false;
        }
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = body.GetEdge(id);
            if (edge.MassAttribute is not null || !Bounded(edge.Curve) && !IsComposedRib(id, edge.Curve))
                return false;
        }
        return true;

        bool IsComposedRib(BrepEdgeId id, ICurve3d curve)
        {
            // The exact torus/plane split can compose a degree-12 circular meridian.
            // Only a shared rib qualifies for this work budget. TryReadHemisphereChain still proves its conic.
            if (curve is not BSplineCurve { Degree: 12, ControlPoints.Length: <= 100 } carrier || carrier.Weights.IsEmpty ||
                body.GetRadialEdgeUses(id) is not [var a, var b] ||
                !(a.Face == first && b.Face == second || a.Face == second && b.Face == first))
                return false;
            foreach (var weight in carrier.Weights)
                if (!(weight > 0 && double.IsFinite(weight)))
                    return false;
            return true;
        }

        static bool Bounded(ICurve3d curve)
        {
            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            return curve is LineSegment3d or CircularArc3d or
                BSplineCurve { Degree: <= 5, ControlPoints.Length: <= 32 } or
                HomogeneousBSplineCurve { Degree: <= 5, ControlPoints.Length: <= 32 } or
                BSplineCurve2d { Degree: <= 5, ControlPoints.Length: <= 32 } or
                HomogeneousBSplineCurve2d { Degree: <= 5, ControlPoints.Length: <= 32 };
        }
    }
}
