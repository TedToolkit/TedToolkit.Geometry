// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared-section join tolerance in SolidCore's blend/blend_corner/join_gap.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Identifies a blended edge and the two signed support offsets used at its corner.</summary>
/// <param name="Edge">The edge shared by the supports.</param>
/// <param name="FirstFace">The first support face.</param>
/// <param name="FirstOffset">The signed model-space offset off the first support.</param>
/// <param name="SecondFace">The second support face.</param>
/// <param name="SecondOffset">The signed model-space offset off the second support.</param>
public readonly record struct BrepBlendEdgeOffsets(BrepEdgeId Edge, BrepFaceId FirstFace, double FirstOffset,
    BrepFaceId SecondFace, double SecondOffset);

/// <summary>The permitted side-face turn for joining two blends on a common section.</summary>
/// <param name="AngleRadians">The maximum angle to use in the side-edge tangency check.</param>
/// <param name="UsesOverlapBound">Whether the corner's overlapping sections justify using the full tangency allowance.</param>
public readonly record struct BrepBlendJoinAllowance(double AngleRadians, bool UsesOverlapBound);

public sealed partial class Brep
{
    private const double MaximumRulingTilt = 1e-9;

    /// <summary>Computes the side-face angular allowance for a shared section at a blend corner.</summary>
    /// <param name="vertex">The vertex connecting the two blended edges.</param>
    /// <param name="first">The first blended edge and its two support offsets.</param>
    /// <param name="second">The second blended edge and its two support offsets.</param>
    /// <param name="intersectionTolerance">The positive finite model-space gap permitted at the joint vertices.</param>
    /// <param name="tangencyAngleRadians">The solver's ordinary angular tolerance, in [0, π].</param>
    /// <param name="offsetsCanVary">Whether either blend's support offsets can change along its edge.</param>
    /// <returns>The angular allowance for the separate side-edge tangency check.</returns>
    /// <remarks>A tighter geometric bound applies to constant-offset blends on a common plane with upright ruled walls.
    /// The corner needs exactly three incident edges, including the two walls' common edge.
    /// The proof uses evaluated edge and face directions as its input.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A topology ID, tolerance, or offset is invalid.</exception>
    /// <exception cref="ArithmeticException">A required boundary direction cannot be evaluated at finite precision.</exception>
    public BrepBlendJoinAllowance GetBlendCornerJoinAllowance(BrepVertexId vertex, BrepBlendEdgeOffsets first,
        BrepBlendEdgeOffsets second, double intersectionTolerance, double tangencyAngleRadians, bool offsetsCanVary = false)
    {
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        ValidateBlendOffsetInputs(first);
        ValidateBlendOffsetInputs(second);
        if (!(double.IsFinite(intersectionTolerance) && intersectionTolerance > 0))
            throw new ArgumentOutOfRangeException(nameof(intersectionTolerance));
        if (!(0 <= tangencyAngleRadians && tangencyAngleRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(tangencyAngleRadians));

        var size = Math.Max(Math.Max(Math.Abs(first.FirstOffset), Math.Abs(first.SecondOffset)),
            Math.Max(Math.Abs(second.FirstOffset), Math.Abs(second.SecondOffset)));
        var fallback = new BrepBlendJoinAllowance(BlendJoinGap.FirstOrderAngle(size, intersectionTolerance, tangencyAngleRadians), false);
        if (offsetsCanVary || first.Edge == second.Edge || SharedBlendFace(first, second) is not { } shared)
            return fallback;

        var plane = ReadJoinPlane(GetFace(shared));
        if (plane is null || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
            !TryReadJoinSide(vertex, first, shared, normal, out var a) || !TryReadJoinSide(vertex, second, shared, normal, out var b) ||
            a.Wall == b.Wall || !HasJoinRing(vertex, first.Edge, second.Edge, a.Wall, b.Wall))
            return fallback;

        if (BlendJoinGap.UnitDot(a.Binormal, b.Outgoing).Low < 0 || BlendJoinGap.UnitDot(b.Binormal, a.Outgoing).Low < 0)
            return fallback;
        var cosine = (Interval)0 - BlendJoinGap.UnitDot(a.Outgoing, b.Outgoing);
        var sine = BlendJoinGap.UnitCrossLength(a.Outgoing, b.Outgoing);
        var gap = BlendJoinGap.OverlapGap(a.Reach, a.Shift, b.Reach, b.Shift, cosine, sine, a.Bend, b.Bend);
        var reach = Math.Max(((Interval)a.Reach + a.Shift).High, ((Interval)b.Reach + b.Shift).High);
        var budget = BlendJoinGap.Budget(intersectionTolerance, reach);
        var wallGap = ((Interval)(((Interval)a.Down - b.Down).Magnitude) + (Interval)2 * ((Interval)a.Shift + b.Shift)).High;
        return gap is { } upper && upper < budget && wallGap < budget ? new(tangencyAngleRadians, true) : fallback;
    }

    private static BrepFaceId? SharedBlendFace(BrepBlendEdgeOffsets first, BrepBlendEdgeOffsets second)
    {
        if (first.FirstFace == first.SecondFace || second.FirstFace == second.SecondFace)
            return null;
        var a = first.FirstFace == second.FirstFace || first.FirstFace == second.SecondFace;
        var b = first.SecondFace == second.FirstFace || first.SecondFace == second.SecondFace;
        return a == b ? null : a ? first.FirstFace : first.SecondFace;
    }

    private void ValidateBlendOffsetInputs(BrepBlendEdgeOffsets offsets)
    {
        if ((uint)offsets.Edge.Index >= (uint)_edges.Length || (uint)offsets.FirstFace.Index >= (uint)_faces.Length ||
            (uint)offsets.SecondFace.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(offsets), "The blend edge and support faces must belong to this body.");
        if (!double.IsFinite(offsets.FirstOffset) || !double.IsFinite(offsets.SecondOffset))
            throw new ArgumentOutOfRangeException(nameof(offsets), "Blend offsets must be finite.");
    }

    private bool TryReadJoinSide(BrepVertexId vertex, BrepBlendEdgeOffsets blend, BrepFaceId shared, Vector3d normal,
        out JoinSide result)
    {
        result = default;
        var edge = GetEdge(blend.Edge);
        var atStart = edge.StartVertex == vertex;
        if (atStart == (edge.EndVertex == vertex))
            return false;
        var commonFirst = shared == blend.FirstFace;
        var wall = commonFirst ? blend.SecondFace : blend.FirstFace;
        var uses = GetRadialEdgeUses(blend.Edge);
        if (uses.Length != 2 || !(uses[0].Face == shared && uses[1].Face == wall || uses[1].Face == shared && uses[0].Face == wall))
            return false;
        var common = uses[0].Face == shared ? uses[0] : uses[1];
        var parameter = atStart ? edge.Interval.Min : edge.Interval.Max;
        var tangent = edge.Curve.EvaluateJet(parameter, atStart ? SplineKnotSide.Right : SplineKnotSide.Left).FirstDerivative;
        if (tangent.Length <= 1e-12 || !tangent.TryNormalizeDirection(out var direction) ||
            !TryGetEdgeUseBinormal(common, parameter, new(shared, false), out var frame, projectWhenTrimMissing: true) ||
            ReadWallTilt(GetFace(wall), normal) is not { } tilt || ReadEdgeBend(edge, parameter, atStart, direction) is not { } bend)
            return false;
        var down = Math.Abs(commonFirst ? blend.FirstOffset : blend.SecondOffset);
        var reach = Math.Abs(commonFirst ? blend.SecondOffset : blend.FirstOffset);
        var shift = ((Interval)2 * ((Interval)down + reach) * tilt / ((Interval)1 - tilt)).High;
        if (!double.IsFinite(shift))
            return false;
        result = new(atStart ? direction : direction.Scale(-1), frame.Binormal, reach, shift, down, wall, bend);
        return true;
    }

    private bool HasJoinRing(BrepVertexId vertex, BrepEdgeId first, BrepEdgeId second, BrepFaceId wallA, BrepFaceId wallB)
    {
        var side = -1;
        for (var i = 0; i < _edges.Length; i++)
        {
            if (i == first.Index || i == second.Index || _edges[i].StartVertex != vertex && _edges[i].EndVertex != vertex)
                continue;
            if (side >= 0)
                return false;
            side = i;
        }
        if (side < 0)
            return false;
        var use = GetRadialEdgeUses(new(side));
        return use.Length == 2 && (use[0].Face == wallA && use[1].Face == wallB || use[1].Face == wallA && use[0].Face == wallB);
    }

    private static PlanarSurface3d? ReadJoinPlane(BrepFace face) => face is { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null }
        ? face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0)
        : null;

    private static double? ReadWallTilt(BrepFace face, Vector3d normal)
    {
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null && face.SurfaceLabel is not LinearExtrusionFaceLabel)
            return null;
        var spline = face.NurbsForm;
        var tilt = RungTilt(spline, normal, alongU: false) ?? RungTilt(spline, normal, alongU: true);
        if (tilt is not { } net)
            return null;
        double? analytic = face.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => AlongNormal(cylinder.Frame.ZAxis),
            ConeFaceLabel { HalfAngleRadians: 0 } cylinder => AlongNormal(cylinder.Frame.ZAxis),
            LinearExtrusionFaceLabel extrusion => AlongNormal(extrusion.Extrusion.TranslationPerUnit),
            null when face.Plane is { } plane && plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var wall) =>
                BlendJoinGap.UnitDot(wall, normal).Magnitude,
            null => 0,
            _ => null,
        };
        return analytic is { } known && Math.Max(known, net) <= MaximumRulingTilt ? Math.Max(known, net) : null;

        double? AlongNormal(Vector3d direction) => direction.TryNormalizeDirection(out var unit)
            ? BlendJoinGap.UnitCrossLength(unit, normal).High : null;
    }

    private static double? RungTilt(BSplineSurface surface, Vector3d normal, bool alongU)
    {
        if (alongU ? surface.DegreeU != 1 || surface.ControlPointCountU != 2 : surface.DegreeV != 1 || surface.ControlPointCountV != 2)
            return null;
        var count = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var weights = surface.Weights;
        var points = surface.ControlPoints;
        var tilt = 0d;
        var sign = 0;
        for (var i = 0; i < count; i++)
        {
            var (a, b) = alongU ? (i, i + count) : (2 * i, 2 * i + 1);
            if (!weights.IsEmpty && weights[a] != weights[b] || !points[b].OffsetFrom(points[a]).TryNormalizeDirection(out var rung))
                return null;
            var projection = BlendJoinGap.UnitDot(rung, normal);
            var current = projection.Low > 0 ? 1 : projection.High < 0 ? -1 : 0;
            if (current == 0 || sign != 0 && current != sign)
                return null;
            sign = current;
            tilt = Math.Max(tilt, BlendJoinGap.UnitCrossLength(rung, normal).High);
        }
        return tilt <= MaximumRulingTilt ? tilt : null;
    }

    private static BlendJoinGap.EdgeBend? ReadEdgeBend(BrepEdge edge, double parameter, bool atStart, Vector3d direction)
    {
        var far = atStart ? edge.Interval.Max : edge.Interval.Min;
        double? curvature = edge.Curve switch
        {
            Line3d or LineSegment3d => 0,
            Circle3d circle => EllipseCurvature(circle.Radius, circle.Radius),
            CircularArc3d arc => EllipseCurvature(arc.Circle.Radius, arc.Circle.Radius),
            Ellipse3d ellipse => EllipseCurvature(ellipse.XRadius, ellipse.YRadius),
            EllipticalArc3d arc => EllipseCurvature(arc.Ellipse.XRadius, arc.Ellipse.YRadius),
            BSplineCurve spline => SplineEndCurvature(spline, parameter, atStart, direction, ref far),
            _ => null,
        };
        if (curvature is not { } k || !double.IsFinite(k) ||
            !edge.Curve.TryGetLengthBounds(new ParameterInterval(parameter, far), double.MaxValue, out var length))
            return null;
        return new(k, length.Lower);
    }

    private static double? EllipseCurvature(double a, double b)
    {
        var small = Math.Min(a, b);
        return small > 1e-12 ? ((Interval)Math.Max(a, b)).TightDivide(((Interval)small).Square()).High : null;
    }

    private static double? SplineEndCurvature(BSplineCurve spline, double parameter, bool atStart, Vector3d tangent, ref double far)
    {
        foreach (var weight in spline.Weights)
            if (weight != 1)
                return null;
        var degree = spline.Degree;
        var knots = spline.Knots;
        var span = SplineBasis.FindSpan(knots, degree, parameter, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        far = atStart ? Math.Min(far, knots[span + 1]) : Math.Max(far, knots[span]);
        var points = spline.ControlPoints;
        var derivatives = new JoinVector[degree];
        var speed = double.PositiveInfinity;
        var acceleration = 0d;
        for (var n = 0; n < degree; n++)
        {
            var i = span - degree + n;
            var width = ((Interval)knots[i + degree + 1]).TightSubtract(knots[i + 1]);
            if (width.Low <= 0)
                return null;
            var derivative = (JoinVector.From(points[i + 1]) - JoinVector.From(points[i])).Scale(((Interval)degree).TightDivide(width));
            derivatives[n] = derivative;
            speed = Math.Min(speed, derivative.Dot(tangent).Low);
            if (n == 0)
                continue;
            var gap = ((Interval)knots[i + degree]).TightSubtract(knots[i + 1]);
            if (gap.Low <= 0)
                return null;
            acceleration = Math.Max(acceleration, (derivative - derivatives[n - 1]).Scale(((Interval)(degree - 1)).TightDivide(gap)).Length.High);
        }
        // The evaluated tangent is unitized in double precision. Allow for its norm and direction rounding.
        return speed > 0 && double.IsFinite(speed)
            ? ((Interval)acceleration).TightDivide(((Interval)speed).Square()).High
            : null;
    }

    private readonly record struct JoinSide(Vector3d Outgoing, Vector3d Binormal, double Reach, double Shift, double Down,
        BrepFaceId Wall, BlendJoinGap.EdgeBend Bend);

    private readonly record struct JoinVector(Interval X, Interval Y, Interval Z)
    {
        internal static JoinVector From(Point3d p) => new(p.X, p.Y, p.Z);
        public static JoinVector operator -(JoinVector a, JoinVector b) => new(a.X.TightSubtract(b.X), a.Y.TightSubtract(b.Y), a.Z.TightSubtract(b.Z));
        internal JoinVector Scale(Interval scale) => new(X.TightMultiply(scale), Y.TightMultiply(scale), Z.TightMultiply(scale));
        internal Interval Length => BlendJoinGap.Root(X.Square().TightAdd(Y.Square()).TightAdd(Z.Square()));
        internal Interval Dot(Vector3d tangent)
        {
            const double directionError = 8e-15;
            var dot = X.TightMultiply(BlendJoinGap.Around(tangent.X, directionError))
                .TightAdd(Y.TightMultiply(BlendJoinGap.Around(tangent.Y, directionError)))
                .TightAdd(Z.TightMultiply(BlendJoinGap.Around(tangent.Z, directionError)));
            return dot.TightDivide(new Interval(1 - directionError, 1 + directionError));
        }
    }
}
