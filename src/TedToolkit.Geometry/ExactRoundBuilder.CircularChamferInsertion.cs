// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's linear section of torus_fillet_geom_parts and the closed-edge insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Inserts a chamfer defined by dimensions around a closed circular edge of a solid.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">A closed circular edge between two coaxial supports.</param>
    /// <param name="firstSupport">The face used as the reference for the first dimension and, on a two-rail chamfer, the V = 0 rail.</param>
    /// <param name="size">The pair of setbacks, distance and angle, or chord length.</param>
    /// <param name="chamfered">The new solid with the adjacent faces trimmed to the rails on success.</param>
    /// <param name="chamferFace">The inserted face ID in the new solid.</param>
    /// <param name="tolerance">The positive finite model-space bound for the form and adjoining trims.</param>
    /// <returns>True when both rails and the revolved section fit in the source boundary.</returns>
    /// <remarks>The rails must stay within planar faces or follow full isocurves on the coaxial supports.
    /// A complete exterior cylindrical rim can consume its disk cap when the equal setbacks reach the axis exactly.
    /// Its conical replacement keeps the cylinder's U clock and proceeds along V from the wall rail to the singular apex.
    /// Equal setbacks short of the axis can retain the exterior disk with an exact cone when the procedural insertion cannot trim both sides.
    /// The procedural two-rail chamfer retains its requested dimensions for evaluation and exchange.</remarks>
    /// <exception cref="ArgumentNullException">The solid or the size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge or face ID or the tolerance is invalid.</exception>
    public static bool TryInsertCircularChamfer(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(size);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if ((uint)firstSupport.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstSupport));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        chamfered = null;
        chamferFace = default;
        var source = body.GetEdge(edge);
        if (!body.IsManifoldSolid || source.StartVertex is not { } vertex || source.EndVertex != vertex)
            return false;
        try
        {
            if (!body.TryPrepareChamfer(edge, firstSupport, size, out var prepared) || prepared.Definition is not { } definition ||
                body.TryFindCircularChamferOffsetFold(prepared, out _))
                return false;
            if (TryChamferCylinderCapToApex(body, prepared, tolerance, out chamfered, out chamferFace))
                return true;
            if (body.TryChamferConsumedThroughBore(prepared, tolerance, out chamferFace) is { } consumed)
            {
                chamfered = consumed;
                return true;
            }
            if (TryInsertCircularChamferOnTwoRails(body, edge, firstSupport, vertex, prepared, definition, tolerance, out chamfered))
            {
                chamferFace = new(body.Faces.Length);
                return true;
            }
            return TryChamferCylinderWithRetainedCap(body, prepared, tolerance, out chamfered, out chamferFace);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    // The cylindrical top rim and conical base of the named angular refusal in
    // solidcore-ops/tests/blend.rs have a constant meridian wedge over the whole rim.
    private static bool TryInsertNamedCircularAngleChamfer(Brep body, BrepEdgeId edge, BrepVertexId vertex,
        BrepFaceId firstSupport, ChamferSize size, double angle, bool reportAngle, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, out BrepChamferAngleTooLargeRefusal? refusal)
    {
        chamfered = null;
        chamferFace = default;
        refusal = null;
        if (body is not { Faces.Length: 3, Edges.Length: 3, Vertices.Length: 2, Loops.Length: 3, Shells.Length: 2 } ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            !body.TryGetChamferSupports(edge, out var supports) || firstSupport != supports.First && firstSupport != supports.Second)
            return false;

        var scale = Math.Max(1, body.Vertices.ToArray().Max(item => item.Point.MaximumMagnitude));
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(256) * scale);
        // The input disk proof encloses homogeneous trim controls and the
        // original affine surface lift. The generated contacts have a separate bound.
        var supportRoundoff = Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale);
        if (!(supportRoundoff <= tolerance / 64) ||
            !TryReadNamedCircularChamferWedge(body, edge, supports, supportRoundoff, out var wedge) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        if (angle + wedge >= Math.PI)
        {
            if (reportAngle)
                refusal = new(edge, firstSupport, angle, Math.PI - wedge);
            return false;
        }

        token.ThrowIfCancellationRequested();
        if (!TryInsertCircularChamfer(body, edge, firstSupport, size, out var candidate, out var added, tolerance) ||
            (candidate.Faces.Length, candidate.Edges.Length, candidate.Vertices.Length, candidate.Loops.Length) != (4, 5, 3, 4))
            return false;

        token.ThrowIfCancellationRequested();
        // Only the two generated rail contacts can acquire a directed arithmetic
        // zone. The sewn edge carriers and trim clocks stay as built by the circular insertion.
        if (!TryCoverTaperedWedgeRoundoff(candidate, [vertex, new(body.Vertices.Length)], roundoff, out var covered))
            return false;
        var result = new Brep(covered, candidate.Edges.ToArray(), candidate.Loops.ToArray(), candidate.Faces.ToArray(),
            candidate.Shells.ToArray(), candidate.Regions.ToArray(), tolerance: candidate.Tolerance);
        if (!result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: token).IsOutward || result.GetMaterialCensus() != (1, 0))
            return false;

        chamfered = result;
        chamferFace = added;
        return true;
    }

    private static bool TryReadNamedCircularChamferWedge(Brep body, BrepEdgeId edge, BrepChamferSupports supports,
        double roundoff, out double wedge)
    {
        wedge = default;
        var wallId = body.GetFace(supports.First).SurfaceLabel is CylinderFaceLabel or ConeFaceLabel ? supports.First : supports.Second;
        var wall = body.GetFace(wallId);
        if (wall is not { Loops: [var loopId], ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, NativeScrewProvenance: null, MassAttribute: null } ||
            body.GetLoop(loopId) is not { Vertex: null, TrimCount: 4 } loop ||
            wall.NurbsForm is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } form)
            return false;

        var domain = form.ActiveSurfaceBounds;
        if (wall.ModeledDomain is { } modeled && modeled != domain ||
            !HasConsumedWallClock(form.KnotsU, domain.U))
            return false;

        Frame3d frame;
        double slope;
        switch (wall.SurfaceLabel)
        {
            case CylinderFaceLabel { Radius: > 0, RoundDefinition: null } cylinder
                when form.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)):
                frame = cylinder.Frame;
                slope = 0;
                break;
            case ConeFaceLabel { RadiusAtOrigin: > 0 } cone
                when form.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)):
                frame = cone.Frame;
                slope = cone.HalfAngleRadians;
                break;
            default:
                return false;
        }

        Point3d[] corners = [new(domain.U.Min, domain.V.Min, 0), new(domain.U.Max, domain.V.Min, 0),
            new(domain.U.Max, domain.V.Max, 0), new(domain.U.Min, domain.V.Max, 0)];
        Span<BrepEdgeId> boundary = stackalloc BrepEdgeId[4];
        var rotation = -1;
        for (var i = 0; i < boundary.Length; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id || trim.SingularVertex is not null)
                return false;
            var clock = body.GetEdge(id).Interval;
            if (!clock.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, clock) is not
                    { Degree: 1, ControlPoints: [var a, var b] } line ||
                !line.Weights.IsEmpty && line.Weights[0] != line.Weights[1])
                return false;
            if (trim.IsReversed)
                (a, b) = (b, a);
            if (i == 0)
                rotation = Array.IndexOf(corners, a);
            var side = (rotation + i) % boundary.Length;
            if (rotation < 0 || a != corners[side] || b != corners[(side + 1) % boundary.Length])
                return false;
            boundary[side] = id;
        }

        var lower = boundary[0];
        var upper = boundary[2];
        if (lower == upper || boundary[1] != boundary[3] || boundary[1] == lower || boundary[1] == upper ||
            edge != lower && edge != upper ||
            !ReadDisk(lower, domain.V.Min, out var lowerCap) || !ReadDisk(upper, domain.V.Max, out var upperCap) ||
            lowerCap.Id == upperCap.Id || lowerCap.Vertex == upperCap.Vertex)
            return false;

        var cap = edge == lower ? lowerCap : upperCap;
        var normal = cap.Id == supports.First ? supports.FirstOutwardNormal : supports.SecondOutwardNormal;
        var sign = edge == lower ? -1 : 1;
        if (normal.Subtract(frame.ZAxis.Scale(sign)).Length > AngularRoundoff)
            return false;
        wedge = Math.PI / 2 - sign * slope;
        return wedge > AngularRoundoff && wedge < Math.PI - AngularRoundoff &&
            Math.Abs(supports.WedgeAngleRadians - wedge) <= AngularRoundoff;

        bool ReadDisk(BrepEdgeId rim, double station, [NotNullWhen(true)] out ConsumedWallCap? disk)
        {
            disk = null;
            var iso = form.CreateIsoCurveAtV(station);
            return iso.TryReadOffsetCircle(roundoff, out var circle, out var sweep) && sweep == Math.Tau &&
                HomogeneousBSplineCurve.MatchesConic(iso, circle.Frame, circle.Radius, circle.Radius) &&
                TryReadConsumedWallCap(body, wallId, rim, iso, roundoff, out disk,
                    allowDiscCapClockRoundoff: true, boundAffineCapRoundoff: true);
        }
    }

    private static bool TryInsertCircularChamferOnTwoRails(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, BrepVertexId vertex,
        BrepChamferPreparation prepared, ExactChamfer definition, double tolerance, [NotNullWhen(true)] out Brep? chamfered)
    {
        chamfered = null;
        try
        {
            var source = body.GetEdge(edge);
            var uses = body.GetRadialEdgeUses(edge);
            var forward = uses[0].Face == firstSupport;
            var (a, b) = (prepared.FirstNormalOffset, prepared.SecondNormalOffset);
            var contactTolerance = Math.Max(double.Epsilon, Math.Min(tolerance / 16, 1e-9));
            if (!body.TryTraceEdgeOffsetSpine(edge, forward ? a : b, forward ? b : a, out var spine, contactTolerance) ||
                !spine.IsClosed || !spine.TryEvaluate(source.Interval.Midpoint, out var contact) ||
                !spine.TryCreateCoaxialChamferSheet(definition, forward, tolerance, out var frame, out var sheet))
                return false;
            var first = ReadInsertionRail(body, uses[forward ? 0 : 1], vertex);
            var second = ReadInsertionRail(body, uses[forward ? 1 : 0], vertex);
            if (!TryTrimInsertionSide(body, first, sheet.Edges[0], forward ? contact.FirstParameters : contact.SecondParameters,
                    tolerance, false, out var firstEdit) ||
                !TryTrimInsertionSide(body, second, sheet.Edges[1], forward ? contact.SecondParameters : contact.FirstParameters,
                    tolerance, false, out var secondEdit) ||
                !HasRingInsertionClearance(body, first.Face, second.Face, sheet.Faces[0].Surface, frame, tolerance) ||
                !TryFinishRingInsertion(body, first, second, firstEdit, secondEdit, sheet, out chamfered))
                return false;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }
}
