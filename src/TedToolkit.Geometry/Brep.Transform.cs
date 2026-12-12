// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmBrep::Transform and the B-rep transform entry points in SmApiGeneral.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double TransformEffectiveZero = 1e-12;

    /// <summary>Maps the B-rep into model space using a nonsingular affine transformation.</summary>
    /// <param name="transform">A finite invertible spatial map. Evaluation uses the affine coefficients of the matrix.</param>
    /// <returns>A snapshot with transformed geometry and the same topology IDs, or this snapshot for the identity.</returns>
    /// <remarks>Edge parameters and UV trims are retained. An orientation-reversing map reverses the face uses to keep
    /// material on the same side of its boundary. Mass attributes retain their stored values.
    /// Body, edge, and vertex tolerances scale by an upper bound on the stretch of the linear map.
    /// Draft definitions follow rigid motion and positive uniform scaling. General affine edits carry the transformed spline geometry.</remarks>
    /// <exception cref="ArgumentException">The affine coefficients are nonfinite or the linear map is singular.</exception>
    /// <exception cref="ArithmeticException">A mapped geometry value exceeds the finite range.</exception>
    public Brep Transform(Transform3d transform) => Transform(transform, preserveTolerances: false);

    private Brep Transform(Transform3d transform, bool preserveTolerances)
    {
        if (transform == Transform3d.Identity)
            return this;
        if (!transform.Origin.IsFinite || !transform.XAxis.IsFinite || !transform.YAxis.IsFinite || !transform.ZAxis.IsFinite)
            throw new ArgumentException("The affine coefficients must be finite.", nameof(transform));

        var x = ScaledVector3d.From(transform.XAxis);
        var y = ScaledVector3d.From(transform.YAxis);
        var z = ScaledVector3d.From(transform.ZAxis);
        var determinant = x.Dot(y.Cross(z));
        if (determinant.IsZero)
            throw new ArgumentException("The body transform must have an invertible linear part.", nameof(transform));

        var reverse = determinant.Significand < 0;
        var hasTolerances = Tolerance > 0 || _vertices.Any(vertex => vertex.Tolerance > 0) || _edges.Any(edge => edge.Tolerance > 0);
        var stretch = preserveTolerances ? ScaledNumber.From(1) :
            hasTolerances ? Transform3d.MaximumStretchBound(x, y, z) : default;
        var vertices = Array.ConvertAll(_vertices, vertex => vertex with
        {
            Point = MapPoint(transform, vertex.Point),
            Tolerance = Transform3d.ScaleTolerance(vertex.Tolerance, stretch),
        });
        var edges = Array.ConvertAll(_edges, edge =>
        {
            var mapped = edge with
            {
                Curve = MapCurve(edge.Curve, transform),
                CurveLabel = MapEdgeLabel(edge.CurveLabel, transform),
                Tolerance = Transform3d.ScaleTolerance(edge.Tolerance, stretch),
            };
            return mapped.WithNativeCarrier(edge.IsNativeBareLine, MapNativeLineBasis(edge.NativeLineBasis, transform));
        });
        var faces = Array.ConvertAll(_faces, face => MapFace(face, transform, reverse)
            .WithTolerance(Transform3d.ScaleTolerance(face.Tolerance, stretch)));
        var shells = reverse ? Array.ConvertAll(_shells, ReverseFaceUses) : _shells;
        return new(vertices, edges, _loops, faces, shells, _regions, _authoredRadialUses, reverse,
            Transform3d.ScaleTolerance(Tolerance, stretch))
        {
            SweepRecordFaceOrder = SweepRecordFaceOrder,
            SweepRecordScalePlaneCharts = SweepRecordScalePlaneCharts,
            NativeSweepRadialStarts = reverse ? ReflectNativeSweepRadialStarts() : NativeSweepRadialStarts,
        };
    }

    private NativeSweepRadialStart?[]? ReflectNativeSweepRadialStarts()
    {
        if (NativeSweepRadialStarts is not { } starts)
            return null;
        // topology/brep/p1.rs::reverse_reflection_edgeuses swaps each pair in place.
        // Its mate retains the same physical trim and reverses the primary coedge's direction.
        return Array.ConvertAll(starts, static start => start is { } primary
            ? (NativeSweepRadialStart?)(primary with { CoedgeIncreasing = !primary.CoedgeIncreasing }) : null);
    }

    private static LineSegment3d? MapNativeLineBasis(LineSegment3d? basis, Transform3d transform)
    {
        if (basis is not { } line)
            return null;
        try
        {
            return new(MapPoint(transform, line.Start), MapPoint(transform, line.End));
        }
        catch (ArithmeticException)
        {
            // The optional native basis may extend beyond the finite mapped edge interval.
            return null;
        }
    }

    /// <summary>Translates the B-rep by a model-space displacement.</summary>
    /// <param name="offset">The finite displacement.</param>
    /// <returns>The translated snapshot.</returns>
    /// <exception cref="ArgumentException">The displacement is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A translated geometry value exceeds the finite range.</exception>
    public Brep Translate(Vector3d offset)
    {
        if (!offset.IsFinite)
            throw new ArgumentException("The displacement must be finite.", nameof(offset));
        return Transform(Transform3d.Identity.Translate(offset));
    }

    /// <summary>Rotates the B-rep about a line through the supplied point.</summary>
    /// <param name="center">A finite point on the rotation axis.</param>
    /// <param name="axis">A finite direction vector at least 1e-12 long.</param>
    /// <param name="radians">The finite angle in radians, measured by the right-hand rule.</param>
    /// <returns>The rotated snapshot.</returns>
    /// <exception cref="ArgumentException">The axis point or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A transformed geometry value exceeds the finite range.</exception>
    public Brep Rotate(Point3d center, Vector3d axis, double radians)
    {
        if (!center.IsFinite)
            throw new ArgumentException("The rotation center must be finite.", nameof(center));
        if (axis.Length < TransformEffectiveZero || !axis.TryNormalizeDirection(out var direction))
            throw new ArgumentException("The rotation axis must have a finite direction at least 1e-12 long.", nameof(axis));
        var transform = Transform3d.Identity.Rotate(center, direction, radians);
        if (!transform.Origin.IsFinite)
            throw new ArithmeticException("The rotation translation exceeds the finite range.");
        return Transform(transform);
    }

    /// <summary>Scales the B-rep along the world axes about a fixed point.</summary>
    /// <param name="factors">Finite signed factors whose absolute values are each greater than 1e-12.</param>
    /// <param name="center">The finite fixed point, or null to scale about the world origin.</param>
    /// <returns>The scaled snapshot.</returns>
    /// <exception cref="ArgumentException">The center is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A scale factor is nonfinite or has absolute value at most 1e-12.</exception>
    /// <exception cref="ArithmeticException">A transformed geometry value exceeds the finite range.</exception>
    public Brep Scale(Vector3d factors, Point3d? center = null)
    {
        if (!factors.IsFinite ||
            Math.Min(Math.Abs(factors.X), Math.Min(Math.Abs(factors.Y), Math.Abs(factors.Z))) <= TransformEffectiveZero)
            throw new ArgumentOutOfRangeException(nameof(factors));
        var point = center.GetValueOrDefault();
        if (!point.IsFinite)
            throw new ArgumentException("The scale center must be finite.", nameof(center));
        var origin = new Point3d(point.X * (1 - factors.X), point.Y * (1 - factors.Y), point.Z * (1 - factors.Z));
        if (!origin.IsFinite)
            throw new ArithmeticException("The scale translation exceeds the finite range.");
        return Transform(new Transform3d(origin, new(factors.X, 0, 0), new(0, factors.Y, 0), new(0, 0, factors.Z)));
    }

    internal static BrepFace MapFace(BrepFace face, Transform3d transform, bool reverse)
    {
        var loops = face.Loops.ToArray();
        var firstSideIsReversed = face.FirstSideIsReversed ^ reverse;
        var draft = !reverse && face.DraftedSurface is { } retained && transform.TryGetSimilarityScale(out _)
            ? retained.Transform(transform) : null;
        BrepFace result;
        if (face.Plane is { } plane)
            result = new(MapPlane(transform, plane), face.ModeledDomain!.Value, loops, firstSideIsReversed, face.MassAttribute);
        else
        {
            var form = draft?.Form ?? face.NurbsForm.Transform(transform);
            var label = face.OffsetDefinition is { } offset
                ? MapOffsetDefinition(offset, form, transform, reverse)
                : MapFaceLabel(face.SurfaceLabel, transform, reverse);
            result = new(form, loops, firstSideIsReversed, face.MassAttribute, face.ModeledDomain, label);
            if (label is CylinderFaceLabel { RoundDefinition: not null } cylinder)
                result = VerifyMappedCylinderDefinition(result, cylinder);
        }
        result = result.WithTolerance(face.Tolerance);
        if (draft is not null)
            return result.WithDraftedSurface(draft);
        if (face.ProceduralSweep?.Follow(result.Surface, transform, reverse) is { } sweep)
            return result.WithProceduralSweep(sweep);
        if (face.ScrewSweepDefinition?.Follow(result.Surface, transform, reverse) is { } adoptedScrew)
            return result.WithScrewSweepDefinition(adoptedScrew);
        return MapProceduralBlend(face.ProceduralBlend, result, transform, reverse);
    }

    private static BrepFace VerifyMappedCylinderDefinition(BrepFace face, CylinderFaceLabel cylinder)
    {
        try
        {
            if (ExactRoundBuilder.CertifyCylindricalRoundDefinition(cylinder, face.Surface))
                return face;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            // The original analytic label can survive independently of the construction charts.
        }
        return face.WithSurfaceLabel(cylinder with { RoundDefinition = null });
    }

    private static BrepShell ReverseFaceUses(BrepShell shell)
    {
        if (shell.Faces.IsEmpty)
            return shell;
        var uses = shell.Faces.ToArray();
        for (var i = 0; i < uses.Length; i++)
            uses[i] = uses[i] with { IsReversed = !uses[i].IsReversed };
        return new(shell.Region, uses, shell.WireEdges.ToArray(), shell.Vertex, shell.AuthoredFaces.Length);
    }

    internal static ICurve3d MapCurve(ICurve3d curve, Transform3d transform) => curve switch
    {
        BSplineCurve spline => MapSpline(transform, spline),
        HomogeneousBSplineCurve spline => spline.TransformAffine(transform),
        LineSegment3d segment => new LineSegment3d(MapPoint(transform, segment.Start), MapPoint(transform, segment.End)),
        Polyline3d polyline => MapPolyline(transform, polyline),
        CompositeCurve3d composite => composite.Transform(transform),
        Line3d line => new Line3d(MapPoint(transform, line.Origin), MapVector(transform, line.Direction)),
        Circle3d circle when TryMapCircle(transform, circle, out var mapped) => mapped,
        Circle3d circle when MapEdgeEllipse(transform, circle.Frame, circle.Radius, circle.Radius, rephase: false) is { } mapped => mapped,
        Ellipse3d ellipse when MapEdgeEllipse(transform, ellipse.Frame, ellipse.XRadius, ellipse.YRadius, rephase: false) is { } mapped => mapped,
        CircularArc3d arc when TryMapCircle(transform, arc.Circle, out var mapped) =>
            new CircularArc3d(mapped, arc.StartAngleRadians, arc.EndAngleRadians),
        SurfaceIsoCurve3d iso => iso.Transform(transform),
        CurveOnSurface trace => trace.Transform(transform),
        _ => new MappedBrepCurve(curve, transform),
    };

    private static Polyline3d MapPolyline(Transform3d transform, Polyline3d polyline)
    {
        var points = polyline.Points.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = MapPoint(transform, points[i]);
        return new(points);
    }

    private static BSplineCurve MapSpline(Transform3d transform, BSplineCurve spline)
    {
        var points = new Point3d[spline.ControlPoints.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = MapPoint(transform, spline.ControlPoints[i]);
        return BSplineCurve.FromControlNet(spline.Degree, points, spline.Knots, spline.Weights);
    }

    private static bool TryMapCircle(Transform3d transform, Circle3d source, out Circle3d mapped)
    {
        mapped = default;
        var x = MapVector(transform, source.Frame.XAxis);
        var y = MapVector(transform, source.Frame.YAxis);
        var length = x.Length;
        var radius = length * source.Radius;
        const double roundoff = 16 * 2.220446049250313e-16;
        if (!(double.IsFinite(radius) && Math.Abs(length - y.Length) <= roundoff * length) ||
            !x.TryNormalizeDirection(out var xUnit) || !y.TryNormalizeDirection(out var yUnit) ||
            Math.Abs(xUnit.Dot(yUnit)) > roundoff ||
            !Frame3d.TryCreate(MapPoint(transform, source.Center), xUnit, yUnit, out var frame))
            return false;
        mapped = new(frame, radius);
        return true;
    }

    internal static PlanarSurface3d MapPlane(Transform3d transform, PlanarSurface3d plane)
    {
        var origin = MapPoint(transform, plane.Origin);
        var u = MapVector(transform, plane.AxisU);
        var v = MapVector(transform, plane.AxisV);
        if (plane.DefiningPoints.HasValue)
        {
            var pointU = origin.Along(u, 1);
            var pointV = origin.Along(v, 1);
            if (pointU.OffsetFrom(origin) == u && pointV.OffsetFrom(origin) == v)
                return PlanarSurface3d.FromPoints(origin, pointU, pointV);
        }
        return new(origin, u, v);
    }

    internal static Point3d MapPoint(Transform3d transform, Point3d point)
    {
        var mapped = transform.Transform(point);
        return mapped.IsFinite ? mapped : throw new ArithmeticException("A transformed point exceeds the finite range.");
    }

    internal static Vector3d MapVector(Transform3d transform, Vector3d vector)
    {
        var mapped = transform.Transform(vector);
        return mapped.IsFinite ? mapped : throw new ArithmeticException("A transformed vector exceeds the finite range.");
    }

    private sealed class MappedBrepCurve(ICurve3d source, Transform3d transform) : ICurve3d
    {
        public double DomainStart => source.DomainStart;
        public double DomainEnd => source.DomainEnd;

        public Point3d Evaluate(double parameter, SplineKnotSide side) => MapPoint(transform, source.Evaluate(parameter, side));

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            var jet = source.EvaluateJet(parameter, side);
            return new(MapPoint(transform, jet.Position), MapVector(transform, jet.FirstDerivative),
                MapVector(transform, jet.SecondDerivative), jet.ThirdDerivative is { } third ? MapVector(transform, third) : null);
        }
    }
}
