// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the square horn-torus turn in blend/blend_corner/swept.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Identifies the outcome of preparing a swept round corner.</summary>
public enum BrepSweptRoundRefusalKind
{
    /// <summary>The patch was constructed.</summary>
    None,
    /// <summary>The corner or its contact geometry falls outside the supported square planar configuration.</summary>
    UnsupportedCorner,
    /// <summary>The requested constant radii differ by more than the model tolerance.</summary>
    UnequalRadii,
    /// <summary>The sharp side edge has the same concavity as the two rounds.</summary>
    SharpSideEdge,
}

/// <summary>Represents the reason a swept round corner could not be prepared.</summary>
/// <param name="Kind">The reason for refusal, or <see cref="BrepSweptRoundRefusalKind.None"/> on success.</param>
/// <param name="SideEdge">The blocking sharp edge in the source body, when identified by the sharp-edge refusal.</param>
/// <param name="LeastRadius">The minimum round radius for that edge in model units, when identified.</param>
public readonly record struct BrepSweptRoundRefusal(BrepSweptRoundRefusalKind Kind, BrepEdgeId? SideEdge = null,
    double? LeastRadius = null);

/// <summary>Represents a detached horn-torus turn between two round sections.</summary>
/// <param name="Sheet">The single open face with its three spatial boundaries and shared pole.</param>
/// <param name="Torus">The equal-radius analytic support of the sheet.</param>
/// <param name="SideEdge">The upright edge in the source body.</param>
/// <param name="CommonFace">The shared planar support in the source body.</param>
/// <param name="FirstSection">The sheet boundary matching the first requested round.</param>
/// <param name="SecondSection">The sheet boundary matching the second requested round.</param>
/// <param name="CommonArc">The sheet boundary on the common support plane.</param>
public sealed record BrepSweptRoundCorner(Brep Sheet, TorusFaceLabel Torus, BrepEdgeId SideEdge, BrepFaceId CommonFace,
    BrepEdgeId FirstSection, BrepEdgeId SecondSection, BrepEdgeId CommonArc);

public sealed partial class Brep
{
    /// <summary>Creates the swept turn between two constant rounds at a square planar material corner.</summary>
    /// <param name="vertex">The common endpoint of both selected edges in this body.</param>
    /// <param name="firstRound">The first selected edge and its positive finite radius.</param>
    /// <param name="secondRound">The second selected edge and its positive finite radius.</param>
    /// <param name="patch">The detached turn patch on success, with section edges in request order.</param>
    /// <param name="refusal">The reason on refusal and the side edge and minimum radius when it blocks the turn.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for matching the guide and section geometry.</param>
    /// <returns>True when the two equal concave rounds admit a quarter horn-torus patch around a convex side edge.</returns>
    /// <remarks>The three straight edges meet pairwise at right angles on three planar faces of a closed manifold
    /// solid. The source body remains unchanged. The result supplies the corner face for a later attachment.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, radius, or tolerance is invalid.</exception>
    public bool TryCreateSweptRoundCorner(BrepVertexId vertex, BrepEdgeRound firstRound, BrepEdgeRound secondRound,
        [NotNullWhen(true)] out BrepSweptRoundCorner? patch, out BrepSweptRoundRefusal refusal, double tolerance = 1e-8)
    {
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        if ((uint)firstRound.Edge.Index >= (uint)_edges.Length || !(firstRound.Radius > 0 && double.IsFinite(firstRound.Radius)))
            throw new ArgumentOutOfRangeException(nameof(firstRound));
        if ((uint)secondRound.Edge.Index >= (uint)_edges.Length || !(secondRound.Radius > 0 && double.IsFinite(secondRound.Radius)))
            throw new ArgumentOutOfRangeException(nameof(secondRound));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        patch = null;
        refusal = new(BrepSweptRoundRefusalKind.UnsupportedCorner);
        if (firstRound.Edge == secondRound.Edge || !IsManifoldSolid)
            return false;

        BrepEdgeId? sideEdge = null;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = _edges[i];
            if (id == firstRound.Edge || id == secondRound.Edge || edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            if (sideEdge.HasValue)
                return false;
            sideEdge = id;
        }
        if (sideEdge is not { } sideId)
            return false;

        var radius = Math.Min(firstRound.Radius, secondRound.Radius);
        // Bound the proof by the requested feature size even for a loose model tolerance.
        var reach = Math.Min(tolerance, radius * 1e-8);
        var angular = Math.Min(1e-9, reach / radius);
        if (!(reach > 0))
            return false;
        var origin = GetVertex(vertex).Point;
        try
        {
            if (!TryReadSweptCornerGuide(firstRound.Edge, vertex, origin, reach, out var first) ||
                !TryReadSweptCornerGuide(secondRound.Edge, vertex, origin, reach, out var second) ||
                !TryReadSweptCornerGuide(sideId, vertex, origin, reach, out var side) || first.IsConcave != second.IsConcave ||
                !SweptCornerSquare(first.Away, second.Away, angular) || !SweptCornerSquare(first.Away, side.Away, angular) ||
                !SweptCornerSquare(second.Away, side.Away, angular))
                return false;

            var common = second.HasFace(first.FirstFace) ? first.FirstFace : first.SecondFace;
            var firstWall = first.OtherFace(common);
            var secondWall = second.OtherFace(common);
            if (!second.HasFace(common) || firstWall == secondWall || !side.HasFace(firstWall) || !side.HasFace(secondWall) ||
                !IsSweptCornerSupportPlane(common, origin, side.Away, reach) ||
                !IsSweptCornerSupportPlane(firstWall, origin, second.Away, reach) ||
                !IsSweptCornerSupportPlane(secondWall, origin, first.Away, reach))
                return false;

            if (Math.Abs(firstRound.Radius - secondRound.Radius) > tolerance)
            {
                refusal = new(BrepSweptRoundRefusalKind.UnequalRadii);
                return false;
            }
            if (first.IsConcave == side.IsConcave)
            {
                refusal = new(BrepSweptRoundRefusalKind.SharpSideEdge, sideId, Math.Max(firstRound.Radius, secondRound.Radius));
                return false;
            }
            if (firstRound.Radius != secondRound.Radius || !first.IsConcave || side.Length - radius <= reach)
                return false;

            var pole = origin.Along(side.Away, radius);
            var x = second.Away.Scale(-1);
            var y = first.Away.Scale(-1);
            if (!Frame3d.TryCreateFromStep(pole, x.Cross(y), x, out var frame))
                return false;
            var a = origin.Along(frame.XAxis, radius);
            var b = origin.Along(frame.YAxis, radius);
            if (!MatchesSweptCornerStation(firstRound.Edge, first.AtStart, common, firstWall,
                    pole.Along(frame.XAxis, radius), a, pole, radius, reach) ||
                !MatchesSweptCornerStation(secondRound.Edge, second.AtStart, common, secondWall,
                    pole.Along(frame.YAxis, radius), b, pole, radius, reach) ||
                !TryGetFaceParametersAtPoint(common, a, reach, out _) || !TryGetFaceParametersAtPoint(common, b, reach, out _))
                return false;

            var torus = new TorusFaceLabel(frame, radius, radius, 0);
            var down = frame.ZAxis.Dot(side.Away) < 0;
            var v = down ? new ParameterInterval(Math.PI / 2, Math.PI) : new ParameterInterval(-Math.PI, -Math.PI / 2);
            // Concave rounds add material. Transposing the natural torus chart points the face towards the ball.
            var surface = SurfaceSplineForm.Create(torus, new(new(0, Math.PI / 2), v)).Spline.SwapUV();
            var sheet = BrepPrimitives.CreateSurfaceFaces(surface, modelTolerance: reach);
            if (sheet._faces.Length != 1 || sheet._vertices.Length != 3 || sheet._edges.Length != 3 ||
                FindSweptCornerBoundary(sheet, pole, a, reach) is not { } firstSection ||
                FindSweptCornerBoundary(sheet, pole, b, reach) is not { } secondSection ||
                FindSweptCornerBoundary(sheet, a, b, reach) is not { } commonArc ||
                firstSection == secondSection || firstSection == commonArc || secondSection == commonArc)
                return false;

            var face = sheet._faces[0].WithSurfaceLabel(torus);
            sheet = new(sheet._vertices, sheet._edges, sheet._loops, [face], sheet._shells, sheet._regions,
                sheet._authoredRadialUses, tolerance: sheet.Tolerance);
            patch = new(sheet, torus, sideId, common, firstSection, secondSection, commonArc);
            refusal = default;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadSweptCornerGuide(BrepEdgeId id, BrepVertexId vertex, Point3d origin, double reach,
        out SweptCornerGuide guide)
    {
        guide = default;
        var edge = GetEdge(id);
        var atStart = edge.StartVertex == vertex;
        if ((!atStart && edge.EndVertex != vertex) || edge.StartVertex == edge.EndVertex ||
            (atStart ? edge.EndVertex : edge.StartVertex) is not { } far ||
            !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)) ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } line)
            return false;
        foreach (var weight in line.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        var distant = GetVertex(far).Point;
        if (!SweptCornerNear(line.ControlPoints[atStart ? 0 : 1], origin, reach) ||
            !SweptCornerNear(line.ControlPoints[atStart ? 1 : 0], distant, reach) ||
            !distant.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var away) || length <= reach ||
            !TryReadStraightWedgeMaterial(id, out var use, out var first, out _, out var second) || first.Face == second.Face ||
            IsRadialSectorConvex(use, first, 10) is not bool concave)
            return false;
        guide = new(first.Face, second.Face, atStart, away, length, concave);
        return true;
    }

    private bool IsSweptCornerSupportPlane(BrepFaceId faceId, Point3d origin, Vector3d normal, double reach)
    {
        var face = GetFace(faceId);
        if (face.ProceduralBlend is not null)
            return false;
        var surface = face.Surface;
        foreach (var weight in surface.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;

        // Positive rational weights keep the full support within this control-net slab.
        var basePoint = new RoundedVector3d(origin);
        var direction = new RoundedVector3d(normal);
        foreach (var point in surface.ControlPoints)
            if (!((new RoundedVector3d(point) - basePoint).Dot(direction).Magnitude <= reach))
                return false;
        return true;
    }

    private bool MatchesSweptCornerStation(BrepEdgeId edge, bool atStart, BrepFaceId common, BrepFaceId wall,
        Point3d center, Point3d plateContact, Point3d pole, double radius, double reach)
    {
        if (!TryTraceRollingBallSpine(edge, radius, out var spine, reach) ||
            !spine.TryEvaluate(atStart ? spine.DomainStart : spine.DomainEnd, out var sample,
                atStart ? SplineKnotSide.Right : SplineKnotSide.Left) || !SweptCornerNear(sample.Center, center, reach))
            return false;
        if (spine.FirstFace == common && spine.SecondFace == wall)
            return SweptCornerNear(sample.FirstContact, plateContact, reach) && SweptCornerNear(sample.SecondContact, pole, reach);
        return spine.FirstFace == wall && spine.SecondFace == common &&
            SweptCornerNear(sample.FirstContact, pole, reach) && SweptCornerNear(sample.SecondContact, plateContact, reach);
    }

    private static BrepEdgeId? FindSweptCornerBoundary(Brep sheet, Point3d a, Point3d b, double reach)
    {
        for (var i = 0; i < sheet._edges.Length; i++)
        {
            var edge = sheet._edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                continue;
            var first = sheet.GetVertex(start).Point;
            var last = sheet.GetVertex(end).Point;
            if (SweptCornerNear(first, a, reach) && SweptCornerNear(last, b, reach) ||
                SweptCornerNear(first, b, reach) && SweptCornerNear(last, a, reach))
                return new(i);
        }
        return null;
    }

    private static bool SweptCornerNear(Point3d a, Point3d b, double reach) =>
        CurveGapQueries.TryBoundPointDistance(a, b, out var distance) && distance <= reach;

    private static bool SweptCornerSquare(Vector3d a, Vector3d b, double angular) =>
        new RoundedVector3d(a).Dot(new(b)).Magnitude <= angular;

    private readonly record struct SweptCornerGuide(BrepFaceId FirstFace, BrepFaceId SecondFace, bool AtStart,
        Vector3d Away, double Length, bool IsConcave)
    {
        internal bool HasFace(BrepFaceId face) => FirstFace == face || SecondFace == face;
        internal BrepFaceId OtherFace(BrepFaceId face) => FirstFace == face ? SecondFace : FirstFace;
    }
}
