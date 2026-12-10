// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the translated cylindrical support in topology/brep/local_operation.rs and solidcore-ops/src/offset.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Translates the axis of one certified cylindrical through-bore within a planar prism.</summary>
    /// <param name="face">The cylindrical wall of the through-bore in this snapshot.</param>
    /// <param name="displacement">The finite spatial translation in model units. Its component perpendicular to the axis moves the bore.</param>
    /// <param name="cancellationToken">Cancels clearance checks and boundary validation.</param>
    /// <returns>A snapshot with the original topology IDs, or this snapshot for an axial-only translation.</returns>
    /// <remarks>Retains the bore radius, cap planes, radial incidences and authored edge and trim intervals.
    /// The moved opening must remain separated from the prism's exterior walls.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="ArgumentException">The displacement is nonfinite or the source is invalid.</exception>
    /// <exception cref="NotSupportedException">The source does not have a certified single through-bore of the supported kind.</exception>
    /// <exception cref="ArithmeticException">The lateral displacement cannot be resolved at the available precision.</exception>
    /// <exception cref="InvalidOperationException">The moved bore does not fit or its boundary cannot be validated.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep TranslateCylindricalBore(BrepFaceId face, Vector3d displacement, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        if (!displacement.IsFinite)
            throw new ArgumentException("The bore displacement must be finite.", nameof(displacement));

        var wall = GetFace(face);
        if (wall.SurfaceLabel is not CylinderFaceLabel cylinder || wall.Loops.Length != 1 ||
            wall.ProceduralBlend is not null || wall.ProceduralSweep is not null ||
            wall.DraftedSurface is not null || wall.ScrewSweepDefinition is not null ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || !CanReadPrismTopology() ||
            GetPrismOrigin() is not { } origin || GetEdgeVertexBoxSize() is not { } size ||
            !Frame3d.TryCreateFromStep(origin, cylinder.Frame.ZAxis, cylinder.Frame.XAxis, out var frame))
            throw new NotSupportedException("The selected face requires a cylindrical bore in an outward planar prism.");

        if (!wall.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new ArgumentException("The source cylinder and outward solid must be valid.");

        var tolerance = Math.Min(size * 1e-10, Tolerance / 128);
        if (!(tolerance > 0) || ReadPrismGeometry(frame, size, tolerance, cancellationToken) is not { } prism ||
            prism.Region.Outer.Segments.Any(segment => segment is not ProfileLine) || prism.Region.Holes.Length != 1 ||
            ReadRetainedBore(prism.LowerFace, prism.UpperFace) != face ||
            PrismCircle(prism.Region.Holes[0].Segments.AsSpan(), 8 * tolerance) is not { } rim)
            throw new NotSupportedException("The wall does not identify a single circular opening through both caps.");
        var center = cylinder.Frame.Origin.OffsetFrom(frame.Origin);
        if (!(rim.Center.DistanceTo(new(center.Dot(frame.XAxis), center.Dot(frame.YAxis))) <= 8 * tolerance &&
            Math.Abs(rim.Radius - cylinder.Radius) <= 8 * tolerance))
            throw new NotSupportedException("The bore opening disagrees with its recorded cylindrical support.");
        var clearance = 16 * prism.Corridor;
        var work = prism.PairWork;
        if (!HasSeparatedPrismMaterial(prism.Region, clearance, ref work))
            throw new NotSupportedException("The source bore does not have a certified interior clearance.");

        var axis = cylinder.Frame.ZAxis;
        if (ExactVectorAlignment.IsParallel(axis, displacement))
            return this;
        var lateral = ResolveCylindricalBoreLateralOffset(axis, displacement);
        var movedCenter = cylinder.Frame.Origin.Along(lateral, 1);
        if (!lateral.IsFinite || !movedCenter.IsFinite || movedCenter == cylinder.Frame.Origin)
            throw new ArithmeticException("The lateral bore displacement cannot be resolved.");

        var shift = new Vector2d(lateral.Dot(frame.XAxis), lateral.Dot(frame.YAxis));
        var movedHole = new PlanarProfileLoop([.. prism.Region.Holes[0].Segments.Select(segment =>
            segment is ProfileArc arc ? arc with { Center = arc.Center.Along(shift, 1) }
                : throw new NotSupportedException("The bore rim needs a circular profile."))]);
        if (!HasSeparatedPrismMaterial(new(prism.Region.Outer, [movedHole]), clearance, ref work))
            throw new InvalidOperationException("The displaced bore no longer fits within the prism's material.");

        var edgesToMove = GetLoop(wall.Loops[0]).Edges.ToArray().Select(use => use.Edge).Distinct().ToArray();
        if (edgesToMove.Length != 3)
            throw new NotSupportedException("The bore must have two circular rims and one repeated seam.");
        var verticesToMove = new HashSet<BrepVertexId>();
        foreach (var id in edgesToMove)
        {
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !ProveCylindricalBoreEdge(id, cancellationToken))
                throw new NotSupportedException("The original bore edges lack a certified pair of trim lifts.");
            verticesToMove.Add(start);
            verticesToMove.Add(end);
        }
        if (verticesToMove.Count != 2 || Enumerable.Range(0, _edges.Length).Any(i =>
            !edgesToMove.Contains(new(i)) && (_edges[i].StartVertex is { } start && verticesToMove.Contains(start) ||
                _edges[i].EndVertex is { } end && verticesToMove.Contains(end))))
            throw new NotSupportedException("The bore endpoints must belong only to the two rims and seam.");

        var move = Transform3d.Identity.Translate(lateral);
        var vertices = _vertices.ToArray();
        foreach (var id in verticesToMove)
            vertices[id.Index] = vertices[id.Index] with { Point = MapPoint(move, vertices[id.Index].Point) };
        var edges = _edges.ToArray();
        foreach (var id in edgesToMove)
        {
            var edge = edges[id.Index];
            var curve = TranslateCarrier(edge.Curve);
            var label = edge.CurveLabel is { } sourceLabel ? TranslateCarrier(sourceLabel) : null;
            if (label is Circle3d ring && curve is not Circle3d &&
                !HomogeneousBSplineCurve.MatchesConic(curve, ring.Frame, ring.Radius, ring.Radius))
                throw new NotSupportedException("The translated rim cannot retain its authored circle label.");
            edges[id.Index] = (edge with { Curve = curve, CurveLabel = label })
                .WithNativeCarrier(edge.IsNativeBareLine, MapNativeLineBasis(edge.NativeLineBasis, move));
        }
        var faces = _faces.ToArray();
        var movedLabel = cylinder with { Frame = cylinder.Frame.Translate(lateral) };
        var movedForm = wall.NurbsForm.Transform(move);
        if (!movedForm.LiesOnAnalyticSupport(new CylinderSurface3d(movedLabel.Frame, movedLabel.Radius)))
            throw new ArithmeticException("The translated spline cannot certify the moved cylindrical support.");
        faces[face.Index] = new BrepFace(movedForm, wall.Loops.ToArray(), wall.FirstSideIsReversed, wall.MassAttribute,
            wall.ModeledDomain, movedLabel).WithTolerance(wall.Tolerance);

        var loops = _loops.ToArray();
        MoveCapHole(prism.LowerFace);
        MoveCapHole(prism.UpperFace);
        var result = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        foreach (var id in edgesToMove)
            if (!result.ProveCylindricalBoreEdge(id, cancellationToken))
                throw new InvalidOperationException("The displaced bore edges lack a certified pair of trim lifts.");
        if (!result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new InvalidOperationException("The translated bore does not enclose a valid outward solid.");
        return result;

        ICurve3d TranslateCarrier(ICurve3d carrier) => carrier switch
        {
            Circle3d circle => new Circle3d(circle.Frame.Translate(lateral), circle.Radius),
            CircularArc3d arc => new CircularArc3d(new Circle3d(arc.Circle.Frame.Translate(lateral), arc.Circle.Radius),
                arc.StartAngleRadians, arc.EndAngleRadians),
            BSplineCurve or HomogeneousBSplineCurve or LineSegment3d or Line3d => MapCurve(carrier, move),
            _ => throw new NotSupportedException("The bore carrier cannot retain its authored representation."),
        };

        void MoveCapHole(BrepFaceId cap)
        {
            var support = GetFace(cap);
            var plane = support.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(support.NurbsForm, relativeTolerance: 0)
                ?? throw new NotSupportedException("The bore opening requires an exact affine cap chart.");
            var hole = support.Loops[1];
            var trim = GetLoop(hole).GetTrim(0);
            var uv = new PlanarSurface3d(default, plane.AxisU, plane.AxisV).GetParameters(lateral.AsPoint());
            loops[hole.Index] = new BrepLoop([trim with
            {
                ParameterCurve = TranslateBoreParameterCurve(trim.ParameterCurve, new(uv.X, uv.Y)),
            }]);
        }
    }

    internal static Vector3d ResolveCylindricalBoreLateralOffset(Vector3d axis, Vector3d displacement)
    {
        // Compensated products in the cross preserve a small lateral difference between large axial terms.
        var direction = ScaledVector3d.From(axis);
        var normal = direction.Cross(ScaledVector3d.From(displacement));
        return normal.Cross(direction).Scale(ScaledNumber.From(1).Divide(direction.Dot(direction))).ToVector();
    }

    private bool ProveCylindricalBoreEdge(BrepEdgeId edge, CancellationToken cancellationToken)
    {
        var reach = Tolerance;
        if (GetEdge(edge).Tolerance is > 0 and var zone)
            reach = Math.Min(reach, zone);
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2)
            return false;
        foreach (var use in uses)
            if (GetFace(use.Face).Tolerance is > 0 and var faceZone)
                reach = Math.Min(reach, faceZone);
        return TryBoundEdgeTrimGap(edge, reach, out _, cancellationToken) ||
            TryBoundCylindricalBoreTrimGap(edge, reach, out _, cancellationToken);
    }

    private static ICurve3d TranslateBoreParameterCurve(ICurve3d curve, Vector2d uv) => curve switch
    {
        BoundedUvCurve bounded => new BoundedUvCurve(TranslateBoreParameterCurve(bounded.Source, uv), bounded.Interval),
        HomogeneousBSplineCurve2d rational => new HomogeneousBSplineCurve2d(rational.Degree,
            Array.ConvertAll(rational.ControlPoints.ToArray(), point => point with
            {
                Numerator = new(Math.FusedMultiplyAdd(uv.X, point.Weight, point.Numerator.X),
                    Math.FusedMultiplyAdd(uv.Y, point.Weight, point.Numerator.Y)),
            }), rational.Knots),
        BSplineCurve2d spline => new BSplineCurve2d(spline.Degree,
            Array.ConvertAll(spline.ControlPoints.ToArray(), point => point.Along(uv, 1)), spline.Knots),
        BSplineCurve or HomogeneousBSplineCurve or LineSegment3d => MapCurve(curve,
            Transform3d.Identity.Translate(new(uv.X, uv.Y, 0))),
        _ => throw new NotSupportedException("The cap trim cannot retain its authored UV representation."),
    };
}
