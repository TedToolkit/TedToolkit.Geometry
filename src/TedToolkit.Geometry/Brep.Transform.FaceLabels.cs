namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static OffsetFaceDefinition? MapOffsetDefinition(OffsetFaceDefinition offset, BSplineSurface form,
        Transform3d transform, bool reverse)
    {
        if (reverse || !transform.TryGetSimilarityScale(out var scale))
            return null;
        try
        {
            var basis = offset.Basis.Transform(transform);
            var distance = scale * offset.Distance;
            var magnitude = Math.Abs(distance);
            foreach (var point in basis.ControlPoints)
                magnitude = Math.Max(magnitude, point.MaximumMagnitude);
            foreach (var point in form.ControlPoints)
                magnitude = Math.Max(magnitude, point.MaximumMagnitude);
            // Account for transforming the two nets, then verify the transformed pair.
            var bound = Math.BitIncrement(scale * offset.FormDeviationBound + 64 * 2.2204460492503131e-16 * magnitude);
            if (!(double.IsFinite(distance) && distance != 0 && double.IsFinite(bound)))
                return null;
            var moved = new OffsetFaceDefinition(basis, distance, bound, offset.ParameterMap);
            return moved.CertifyForm(form) ? moved : null;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static IBrepFaceLabel? MapFaceLabel(IBrepFaceLabel? label, Transform3d transform, bool reverse)
    {
        if (label is null)
            return null;
        try
        {
            if (label is SectionBlendDefinition section)
                return section.Follow(transform);
            if (label is WeldBeadSectionDefinition weld)
                return !reverse && transform.TryGetSimilarityScale(out var rigidScale) && Math.Abs(rigidScale - 1) < 1e-12 &&
                    Frame3d.TryReadOrthonormalAxes(transform.Origin, transform.XAxis, transform.YAxis, out var placement) &&
                    placement.CheckAxes() == FrameAxisIssues.None ? weld.WithPlacement(placement) : null;
            if (label is RevolutionFaceLabel revolution)
            {
                var source = revolution.Revolution;
                var placement = AffinePart(source.Placement).Then(AffinePart(transform));
                if (!placement.Origin.IsFinite || !placement.XAxis.IsFinite || !placement.YAxis.IsFinite || !placement.ZAxis.IsFinite)
                    return null;
                return new RevolutionFaceLabel(new(source.Profile, source.AxisOrigin,
                    source.AxisDirection, placement, source.ProfileParameterFirst));
            }
            if (label is LinearExtrusionFaceLabel extrusion)
            {
                var source = extrusion.Extrusion;
                var profile = MapCurve(source.Profile, transform);
                return profile is LineSegment3d or Polyline3d or Circle3d or Ellipse3d or BSplineCurve or HomogeneousBSplineCurve or CurveOnSurface
                    ? extrusion with { Extrusion = new(profile, MapVector(transform, source.TranslationPerUnit)) }
                    : null;
            }

            if (!transform.TryGetSimilarityScale(out var scale))
                return null;
            var sign = reverse ? -1 : 1;
            return label switch
            {
                CylinderFaceLabel cylinder => MapCylinderLabel(cylinder, transform, scale, sign),
                ConeFaceLabel cone => new ConeFaceLabel(MapLabelFrame(cone.Frame, transform), ScaleRadius(cone.RadiusAtOrigin, scale),
                    sign * cone.HalfAngleRadians),
                SphereFaceLabel sphere => new SphereFaceLabel(MapLabelFrame(sphere.Frame, transform), ScaleRadius(sphere.Radius, scale)),
                BallPatchLabel ball => new BallPatchLabel(MapPoint(transform, ball.Center), ScaleRadius(ball.Radius, scale)),
                TorusFaceLabel torus => new TorusFaceLabel(MapLabelFrame(torus.Frame, transform),
                    ScaleRadius(torus.MajorRadius, scale), ScaleRadius(torus.MinorRadius, scale), sign * torus.TubeStartRadians),
                ExactRoundFaceLabel round => MapExactRound(round, transform, scale, sign),
                MixedCornerFaceLabel corner => new MixedCornerFaceLabel(MapMixedCorner(corner.Definition, transform, scale)),
                SetbackCornerFaceLabel setback => new SetbackCornerFaceLabel(MapSetbackFill(setback.Fill, transform, scale, sign), setback.PatchIndex),
                _ => null,
            };
        }
        catch (ArithmeticException)
        {
            // The bounded spline can remain representable even if the unbounded label cannot.
            return null;
        }
    }

    private static SetbackFillDefinition3d MapSetbackFill(SetbackFillDefinition3d fill, Transform3d transform, double scale, int sign)
    {
        var affine = AffinePart(transform);
        return new([.. fill.Faces.Select(MapSupport)],
            [.. fill.Rounds.Select(round => round with { Surface = round.Surface.Transform(affine) })],
            fill.Order, ScaleRadius(fill.Tolerance, scale), fill.Convex, ScaleRadius(fill.Containment, scale));

        SetbackFace MapSupport(SetbackFace face)
        {
            ISurface3d support = face.Surface switch
            {
                PlanarSurface3d plane => new PlanarSurface3d(MapPoint(affine, plane.Origin),
                    MapVector(affine, plane.AxisU), MapVector(affine, plane.AxisV)),
                CylinderSurface3d cylinder => new CylinderSurface3d(MapLabelFrame(cylinder.Frame, affine), ScaleRadius(cylinder.Radius, scale)),
                ConeSurface3d cone => new ConeSurface3d(MapLabelFrame(cone.Frame, affine), ScaleRadius(cone.RadiusAtOrigin, scale),
                    sign * cone.HalfAngleRadians),
                SphereSurface3d sphere => new SphereSurface3d(MapLabelFrame(sphere.Frame, affine), ScaleRadius(sphere.Radius, scale)),
                _ => throw new InvalidOperationException("The setback support is not a supported quadric."),
            };
            return new(support, MapVector(affine, face.DefinitionNormal).Divide(scale), materialInside: face.OrientOffset(1) > 0);
        }
    }

    private static MixedCornerDefinition3d MapMixedCorner(MixedCornerDefinition3d definition, Transform3d transform, double scale)
    {
        var plane = definition.CommonPlane;
        var affine = AffinePart(transform);
        return definition with
        {
            ConvexRound = definition.ConvexRound.Transform(affine),
            ConcaveRound = definition.ConcaveRound.Transform(affine),
            CommonPlane = new(MapPoint(affine, plane.Origin), MapVector(affine, plane.AxisU), MapVector(affine, plane.AxisV)),
            Ribbons = [.. definition.Ribbons.Select(ribbon => ribbon with
            {
                Boundary = ribbon.Boundary.TransformAffine(affine),
                Direction = ribbon.Direction?.TransformAffine(affine),
                AlternateTangent = ribbon.AlternateTangent?.TransformAffine(affine),
            })],
            Tolerance = ScaleRadius(definition.Tolerance, scale),
        };
    }

    private static Transform3d AffinePart(Transform3d transform) =>
        new(transform.Origin, transform.XAxis, transform.YAxis, transform.ZAxis);

    private static BrepFace MapProceduralBlend(ProceduralBlendSurface3d? blend, BrepFace face, Transform3d transform, bool reverse)
    {
        if (blend is null || !transform.TryGetSimilarityScale(out var scale))
            return face;
        try
        {
            var original = blend.Definition;
            var sign = reverse ? -1 : 1;
            if (!TryMapSupport(original.First, original.FirstSeed, sign, scale, out var a, out var seedA) ||
                !TryMapSupport(original.Second, original.SecondSeed, sign, scale, out var b, out var seedB))
                return face;
            var leader = MapCurve(original.Leader, transform);
            var tolerance = ScaleRadius(original.Tolerance, scale);
            ProceduralBlendDefinition3d? definition = original switch
            {
                ChamferSurface3d chamfer => new ChamferSurface3d(a, b, leader, seedA, seedB,
                    ScaleChamfer(chamfer.Sizes, scale)!, original.Domain.U, tolerance),
                CircularRoundSurface3d circle => new CircularRoundSurface3d(a, b, leader, seedA,
                    seedB, original.Domain.U, MapRadiusLaw(circle.RadiusLaw, scale), tolerance),
                HighOrderRoundSurface3d high => new HighOrderRoundSurface3d(a, b, leader, seedA,
                    seedB, original.Domain.U, high.Order, high.Thumbweight, tolerance),
                _ => null,
            };
            if (definition is null)
                return face;
            var bound = Math.BitIncrement(ScaleRadius(blend.FormDeviationBound, scale));
            return face.WithProceduralBlend(definition, bound, blend.ParameterMap, blend.HasSectionContinuation);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            // The spline and its trims are still available if the mapped definition cannot be certified.
            return face;
        }

        bool TryMapSupport(RollingBallSupport source, ICurve2d seed, double sign, double scale,
            out RollingBallSupport support, out ICurve2d mappedSeed)
        {
            support = default;
            mappedSeed = seed;
            var offset = ScaleRadius(source.SignedOffset, scale);
            switch (source.Surface)
            {
                case PlanarSurface3d plane:
                    var mapped = new PlanarSurface3d(MapPoint(transform, plane.Origin), MapVector(transform, plane.AxisU),
                        MapVector(transform, plane.AxisV));
                    support = new(mapped, sign * offset);
                    return true;
                case CylinderSurface3d cylinder when seed is BSplineCurve2d uv:
                    // The cylinder's normals remain outward. Its right-handed frame
                    // reverses the axial coordinate under a reflection.
                    support = new(new CylinderSurface3d(MapLabelFrame(cylinder.Frame, transform), ScaleRadius(cylinder.Radius, scale)), offset);
                    var points = uv.ControlPoints.ToArray();
                    for (var i = 0; i < points.Length; i++)
                        points[i] = new(points[i].X, sign * ScaleRadius(points[i].Y, scale));
                    mappedSeed = new BSplineCurve2d(uv.Degree, points, uv.Knots);
                    return true;
                default:
                    return false;
            }
        }

        // A radius scales with the similarity but carries no model-space placement.
        static BSplineCurve? MapRadiusLaw(BSplineCurve? law, double scale) => law is null ? null :
            MapSpline(new(default, new(scale, 0, 0), new(0, scale, 0), new(0, 0, scale)), law);
    }

    private static ExactRoundFaceLabel MapExactRound(ExactRoundFaceLabel round, Transform3d transform, double scale, double normalSign)
    {
        return round with
        {
            First = MapContact(round.First),
            Second = MapContact(round.Second),
            Radius = ScaleRadius(round.Radius, scale),
            Sagitta = Math.CopySign(ScaleRadius(Math.Abs(round.Sagitta), scale), round.Sagitta),
            ClassificationCenter = MapPoint(transform, round.ClassificationCenter),
            ClassificationTolerance = ScaleRadius(round.ClassificationTolerance, scale),
            Leader = round.Leader is { } leader ? MapCurve(leader, transform) : null,
            Chamfer = ScaleChamfer(round.Chamfer, scale),
        };

        ExactRoundContact MapContact(ExactRoundContact contact) => contact with
        {
            Form = contact.Form switch
            {
                BSplineSurface spline => spline.Transform(transform),
                HomogeneousBSplineSurface spline => spline.TransformAffine(transform),
                _ => throw new ArithmeticException("The exact round's support cannot be transformed as a spline."),
            },
            CenterOffset = normalSign * ScaleRadius(contact.CenterOffset, scale),
        };
    }

    private static ExactChamfer? ScaleChamfer(ExactChamfer? chamfer, double scale) => chamfer switch
    {
        SetbackChamfer sizes => sizes with { FirstDistance = ScaleRadius(sizes.FirstDistance, scale),
            SecondDistance = ScaleRadius(sizes.SecondDistance, scale) },
        AngledChamfer sizes => sizes with { Distance = ScaleRadius(sizes.Distance, scale) },
        ChordChamfer size => size with { Length = ScaleRadius(size.Length, scale) },
        _ => null,
    };

    private static CylinderFaceLabel MapCylinderLabel(CylinderFaceLabel cylinder, Transform3d transform, double scale, int sign)
    {
        var mapped = new CylinderFaceLabel(MapLabelFrame(cylinder.Frame, transform), ScaleRadius(cylinder.Radius, scale));
        if (cylinder.RoundDefinition is not { } round)
            return mapped;
        try
        {
            return mapped with { RoundDefinition = MapExactRound(round, transform, scale, sign) };
        }
        catch (ArithmeticException)
        {
            // The cylinder can remain representable when its former contact charts do not.
            return mapped;
        }
    }

    private static Frame3d MapLabelFrame(Frame3d frame, Transform3d transform)
    {
        if (!Frame3d.TryCreate(MapPoint(transform, frame.Origin), MapVector(transform, frame.XAxis),
            MapVector(transform, frame.YAxis), out var result))
            throw new ArithmeticException("The transformed face frame cannot be represented.");
        return result;
    }

    private static double ScaleRadius(double radius, double scale)
    {
        var result = radius * scale;
        if (!double.IsFinite(result) || radius > 0 && result == 0)
            throw new ArithmeticException("The transformed face label radius cannot be represented.");
        return result;
    }
}
