// Adapts transformations and geometry replicas in SolidCore's solidcore-step/src/read.rs. See NOTICE.

using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    /// <summary>Reads a uniform 3D Cartesian transformation operator from a STEP exchange.</summary>
    /// <param name="id">The transformation operator instance ID.</param>
    /// <returns>The affine operator in millimeters, with a positive uniform scale and optional reflection.</returns>
    /// <exception cref="StepGeometryException">An axis, origin, or scale is invalid.</exception>
    /// <exception cref="NotSupportedException">The entity is not a uniform 3D Cartesian operator.</exception>
    public Transform3d ReadTransformation(ulong id) => ReadSimilarity(id).Transform;

    private (Transform3d Transform, double Scale, bool IsMirrored) ReadSimilarity(ulong id) => ReadSimilarity(id, out _);

    private (Transform3d Transform, double Scale, bool IsMirrored) ReadSimilarity(ulong id, out Transform3d orientation)
    {
        var entity = RequireEntity(id);
        if (entity.Name != "CARTESIAN_TRANSFORMATION_OPERATOR_3D" || entity.Records.Length != 1)
            throw new NotSupportedException($"STEP instance #{id} has unsupported transformation kind '{entity.Name}'.");

        var firstAttribute = ReadOperatorLabelCount(entity, hasSeparateScales: false);
        var globalX = new Vector3d(1, 0, 0);
        var globalY = new Vector3d(0, 1, 0);
        var z = DirectionAt(entity, firstAttribute + 4) ?? UnitZ;
        var reference = DirectionAt(entity, firstAttribute) ?? (z == globalX || z == globalX.Scale(-1) ? globalY : globalX);
        var projected = reference.Subtract(z.Scale(reference.Dot(z)));
        if (!(projected.Length > 1e-12) || !projected.TryNormalizeDirection(out var x))
            throw new StepGeometryException(id, "The transformation axes are parallel.");

        var suppliedY = DirectionAt(entity, firstAttribute + 1) ?? globalY;
        var projectedY = suppliedY.Subtract(z.Scale(suppliedY.Dot(z))).Subtract(x.Scale(suppliedY.Dot(x)));
        var crossY = z.Cross(x);
        var y = projectedY.Length > 1e-12 && projectedY.TryNormalizeDirection(out var unitY) ? unitY : crossY;
        var isMirrored = y.Dot(crossY) < 0;

        var origin = ReadPoint(ReferenceAt(entity, firstAttribute + 2, "transformation origin"), 3);
        var value = entity.Parameters.ElementAtOrDefault(firstAttribute + 3);
        var scale = value is null or StepParameter.Omitted or StepParameter.Derived ? 1 : ReadFiniteNumber(id, value);
        if (!(scale > 0))
            throw new StepGeometryException(id, "The transformation scale must be positive.");

        orientation = new(default, x, y, z);
        return (new(origin, x.Scale(scale), y.Scale(scale), z.Scale(scale)), scale, isMirrored);
    }

    private StepCurveReplica ReadCurveReplica(StepEntity entity, ParameterInterval? openConicInterval, int depth)
    {
        var parent = ReadCurve(ReferenceAt(entity, 1, "replica parent curve"), openConicInterval, depth + 1);
        var (transform, scale, _) = ReadSimilarity(ReferenceAt(entity, 2, "replica transformation"));
        return new(parent, transform, scale);
    }

    private ISurface3d ReadSurfaceReplica(StepEntity entity, int depth)
    {
        const double sweepOffsetTolerance = 1e-9;
        var parentId = ReferenceAt(entity, 1, "replica parent surface");
        var parent = ReadSurface(parentId, depth + 1);
        var (transform, scale, isMirrored) = ReadSimilarity(ReferenceAt(entity, 2, "replica transformation"), out var orientation);
        if (isMirrored)
            throw new NotSupportedException($"STEP instance #{entity.Id} mirrors its parent surface.");

        if (parent is BSplineSurface spline)
            return MoveSplineSurface(entity.Id, spline, transform);
        if (parent is HomogeneousBSplineSurface brokenSpline)
            return MoveBrokenSplineSurface(entity.Id, brokenSpline, transform);
        if (parent is PlacedRevolutionSurface3d
                { Profile: Circle3d or Ellipse3d or Hyperbola3d or Parabola3d or Line3d or BSplineCurve or Polyline3d or
                    StepTrimmedCurve or StepCurveReplica } revolution &&
            revolution.Placement == Transform3d.Identity)
        {
            var axisOrigin = transform.Transform(revolution.AxisOrigin);
            var axisDirection = orientation.Transform(revolution.AxisDirection);
            if (!axisOrigin.IsFinite || !axisDirection.TryNormalizeDirection(out _))
                throw new StepGeometryException(entity.Id, "The replica revolution axis must be finite and nondegenerate.");
            var basis = ReadWrappedSweepProfile(revolution.Profile, parentId);
            var profile = MoveSweepProfile(basis, (revolution.AxisOrigin, axisOrigin));
            return new PlacedRevolutionSurface3d(profile, axisOrigin, axisDirection, Transform3d.Identity, revolution.ProfileParameterFirst);
        }
        if (parent is LinearExtrusionSurface3d
            { Profile: Circle3d or Ellipse3d or Hyperbola3d or Parabola3d or Line3d or BSplineCurve or Polyline3d or
                StepTrimmedCurve or StepCurveReplica } extrusion)
        {
            var displacement = MoveSweepDisplacement(extrusion.TranslationPerUnit, "extrusion displacement");
            return new LinearExtrusionSurface3d(MoveSweepProfile(ReadWrappedSweepProfile(extrusion.Profile, parentId)), displacement);
        }

        (Point3d origin, Vector3d u, Vector3d v, string? lengthChart) = parent switch
        {
            PlanarSurface3d plane => (plane.Origin, plane.AxisU, plane.AxisV, "plane"),
            CylinderSurface3d cylinder => (cylinder.Frame.Origin, cylinder.Frame.XAxis, cylinder.Frame.YAxis, "cylinder"),
            ConeSurface3d cone => (cone.Frame.Origin, cone.Frame.XAxis, cone.Frame.YAxis, "cone"),
            SphereSurface3d sphere => (sphere.Frame.Origin, sphere.Frame.XAxis, sphere.Frame.YAxis, null),
            TorusSurface3d torus => (torus.Frame.Origin, torus.Frame.XAxis, torus.Frame.YAxis, null),
            ToroidalSurface3d torus => (torus.Frame.Origin, torus.Frame.XAxis, torus.Frame.YAxis, null),
            _ => throw new NotSupportedException($"STEP instance #{entity.Id} has an unsupported replica parent surface."),
        };
        if (lengthChart is { } kind && scale != 1)
            throw new NotSupportedException($"STEP instance #{entity.Id} scales its parent {kind} and changes its length parameters.");

        // The similarity scales the center position, while the angular chart uses the unscaled axes.
        var moved = MoveFrame(origin, u, v);

        return parent switch
        {
            CylinderSurface3d cylinder => new CylinderSurface3d(moved, cylinder.Radius),
            ConeSurface3d cone => ConeSurface3d.FromStep(moved, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurface3d sphere => new SphereSurface3d(moved, ScaleRadius(sphere.Radius)),
            TorusSurface3d torus => MoveTorus(torus),
            ToroidalSurface3d torus => MoveToroidal(torus),
            _ => new PlanarSurface3d(moved.Origin, moved.XAxis, moved.YAxis),
        };

        Frame3d MoveFrame(Point3d center, Vector3d x, Vector3d y) =>
            Frame3d.TryReadOrthonormalAxes(transform.Transform(center), orientation.Transform(x), orientation.Transform(y),
                out var frame) ? frame :
                throw new StepGeometryException(entity.Id, "The replica surface does not define a finite orthonormal frame.");

        ICurve3d MoveSweepProfile(ICurve3d profile, (Point3d Source, Point3d Target)? axis = null)
        {
            switch (profile)
            {
                case Circle3d circle:
                {
                    var frame = MoveFrame(circle.Center, circle.Frame.XAxis, circle.Frame.YAxis);
                    var radius = ScaleRadius(circle.Radius);
                    CheckAxisOffset(circle.Center, frame.Origin);
                    if (axis is { } origins)
                        CheckCircleResolution(frame, origins.Target, radius);
                    // A later revolution rotates the profile relative to its axis. The original
                    // radius must survive materializing the profile in world coordinates.
                    CheckSweepOffset(circle.Frame.XAxis.Scale(circle.Radius), frame.EvaluatePlane(new(radius, 0)).OffsetFrom(frame.Origin));
                    CheckSweepOffset(circle.Frame.XAxis.Scale(-circle.Radius), frame.EvaluatePlane(new(-radius, 0)).OffsetFrom(frame.Origin));
                    CheckSweepOffset(circle.Frame.YAxis.Scale(circle.Radius), frame.EvaluatePlane(new(0, radius)).OffsetFrom(frame.Origin));
                    CheckSweepOffset(circle.Frame.YAxis.Scale(-circle.Radius), frame.EvaluatePlane(new(0, -radius)).OffsetFrom(frame.Origin));
                    return new Circle3d(frame, radius);
                }
                case Ellipse3d ellipse:
                {
                    var frame = MoveFrame(ellipse.Center, ellipse.Frame.XAxis, ellipse.Frame.YAxis);
                    var xRadius = ScaleSweepLength(ellipse.XRadius, "an ellipse semiaxis");
                    var yRadius = ScaleSweepLength(ellipse.YRadius, "an ellipse semiaxis");
                    if (xRadius.CompareTo(yRadius) != ellipse.XRadius.CompareTo(ellipse.YRadius))
                        throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve the distinct ellipse semiaxes.");
                    var first = frame.XAxis.Scale(xRadius);
                    var second = frame.YAxis.Scale(yRadius);
                    CheckSweepComponents(frame.XAxis, xRadius, first, "ellipse semiaxis");
                    CheckSweepComponents(frame.YAxis, yRadius, second, "ellipse semiaxis");
                    CheckAxisOffset(ellipse.Center, frame.Origin);
                    var x = ellipse.Frame.XAxis.Scale(ellipse.XRadius);
                    var y = ellipse.Frame.YAxis.Scale(ellipse.YRadius);
                    CheckSweepOffset(x, frame.EvaluatePlane(new(xRadius, 0)).OffsetFrom(frame.Origin));
                    CheckSweepOffset(x.Scale(-1), frame.EvaluatePlane(new(-xRadius, 0)).OffsetFrom(frame.Origin));
                    CheckSweepOffset(y, frame.EvaluatePlane(new(0, yRadius)).OffsetFrom(frame.Origin));
                    CheckSweepOffset(y.Scale(-1), frame.EvaluatePlane(new(0, -yRadius)).OffsetFrom(frame.Origin));

                    // A Cartesian coordinate of the ellipse varies with both semiaxes. Its
                    // amplitude, not the larger radius, determines the available resolution.
                    var variation = new Vector3d(double.Hypot(first.X, second.X), double.Hypot(first.Y, second.Y),
                        double.Hypot(first.Z, second.Z));
                    CheckSweepResolution(new(frame.Origin, frame.Origin), axis?.Target ?? default, variation, arithmeticSteps: 16);
                    return new Ellipse3d(frame, xRadius, yRadius);
                }
                case Hyperbola3d hyperbola:
                {
                    var frame = MoveFrame(hyperbola.Frame.Origin, hyperbola.Frame.XAxis, hyperbola.Frame.YAxis);
                    var first = ScaleSweepLength(hyperbola.SemiAxis, "a hyperbola semiaxis");
                    var second = ScaleSweepLength(hyperbola.SemiImaginaryAxis, "a hyperbola semiaxis");
                    CheckAxisOffset(hyperbola.Frame.Origin, frame.Origin);
                    CheckOpenConicProfile(frame, hyperbola.Domain, first, second, axis?.Target, hyperbolic: true);
                    return new Hyperbola3d(frame, first, second, hyperbola.Domain);
                }
                case Parabola3d parabola:
                {
                    var frame = MoveFrame(parabola.Frame.Origin, parabola.Frame.XAxis, parabola.Frame.YAxis);
                    var focalDistance = ScaleSweepLength(parabola.FocalDistance, "the parabola focal distance");
                    CheckAxisOffset(parabola.Frame.Origin, frame.Origin);
                    CheckOpenConicProfile(frame, parabola.Domain, focalDistance, 2 * focalDistance, axis?.Target, hyperbolic: false);
                    return new Parabola3d(frame, focalDistance, parabola.Domain);
                }
                case Line3d line:
                {
                    var point = transform.Transform(line.Origin);
                    if (!point.IsFinite)
                        throw new StepGeometryException(entity.Id, "The replica line profile origin exceeds the finite range.");
                    CheckAxisOffset(line.Origin, point);
                    var direction = MoveSweepDisplacement(line.Direction, "line profile direction");
                    if (axis is { } origins)
                        CheckSweepResolution(new(point, point), origins.Target, direction, arithmeticSteps: 8);
                    return new Line3d(point, direction);
                }
                case BSplineCurve spline:
                {
                    var source = spline.ControlPoints;
                    var points = new Point3d[source.Length];
                    var originalByMoved = new Dictionary<Point3d, Point3d>(source.Length);
                    var one = ExactProduct(1, 1, 1);
                    var relative = ExactProduct(sweepOffsetTolerance, 1, 1);
                    var previous = default(SweepSplineControl);
                    for (var i = 0; i < points.Length; i++)
                    {
                        points[i] = transform.Transform(source[i]);
                        CheckMovedControl(entity.Id, originalByMoved, source[i], points[i]);
                        CheckAxisOffset(source[i], points[i]);
                        if (i > 0)
                            CheckSweepOffset(source[i].OffsetFrom(source[i - 1]), points[i].OffsetFrom(points[i - 1]));
                        var current = ReadSweepSplineControl(source[i], points[i], transform.Origin, orientation, scale);
                        if (IsSweepSplineTangentActive(spline, i))
                            CheckSweepSplineTangent(entity.Id, previous, current, one, relative, orientation, scale);
                        previous = current;
                    }
                    if (axis is { } origins)
                        CheckSplineRevolutionResolution(spline, points, origins.Target);
                    return BSplineCurve.FromControlNet(spline.Degree, points, spline.Knots, spline.Weights);
                }
                case Polyline3d polyline:
                {
                    var source = polyline.Points;
                    var points = new Point3d[source.Length];
                    var originalByMoved = new Dictionary<Point3d, Point3d>(source.Length);
                    for (var i = 0; i < points.Length; i++)
                    {
                        points[i] = transform.Transform(source[i]);
                        if (!points[i].IsFinite)
                            throw new StepGeometryException(entity.Id, "The replica polyline vertex exceeds the finite range.");
                        if (!originalByMoved.TryAdd(points[i], source[i]) && originalByMoved[points[i]] != source[i])
                            throw new StepGeometryException(entity.Id, "Distinct polyline vertices collapse in the replica at the available precision.");
                        CheckAxisOffset(source[i], points[i]);
                        if (i == 0 || source[i] == source[i - 1])
                            continue;
                        var offset = source[i].OffsetFrom(source[i - 1]);
                        var variation = MoveSweepDisplacement(offset, "polyline segment");
                        CheckSweepOffset(offset, points[i].OffsetFrom(points[i - 1]));
                        CheckSweepResolution(new(points[i - 1], points[i]), axis?.Target ?? default, variation,
                            arithmeticSteps: 8);
                    }
                    return new Polyline3d(points);
                }
                default:
                    throw new NotSupportedException($"STEP instance #{entity.Id} has an unsupported replica sweep profile.");
            }

            void CheckAxisOffset(Point3d source, Point3d target)
            {
                if (axis is { } origins)
                    CheckSweepOffset(source.OffsetFrom(origins.Source), target.OffsetFrom(origins.Target));
            }
        }

        void CheckOpenConicProfile(Frame3d frame, ParameterInterval domain, double firstLength, double secondLength,
            Point3d? axisOrigin, bool hyperbolic)
        {
            var maximumParameter = Math.Max(Math.Abs(domain.Min), Math.Abs(domain.Max));
            var minimumParameter = domain.Min > 0 ? domain.Min : Math.Max(-domain.Max, 0);
            var firstFactor = hyperbolic ? Math.Cosh(maximumParameter) : maximumParameter * maximumParameter;
            var secondFactor = hyperbolic ? Math.Sinh(maximumParameter) : maximumParameter;
            var minimumFirstFactor = hyperbolic ? Math.Cosh(minimumParameter) : minimumParameter * minimumParameter;
            var firstDerivative = hyperbolic ? secondFactor : 2 * maximumParameter;
            var secondDerivative = hyperbolic ? firstFactor : 1;
            var firstJetFactor = hyperbolic ? firstFactor : Math.Max(firstFactor, Math.Max(firstDerivative, 2));
            var arithmeticError = CertifiedGeometry.Gamma(32);
            if (!FitsFiniteRange(firstLength * firstJetFactor) ||
                !FitsFiniteRange(secondLength * Math.Max(secondFactor, secondDerivative)))
                throw OpenConicRangeError();

            // Every evaluation materializes local ordinates and their Cartesian sums in doubles.
            var quantum = 8 * double.Epsilon / sweepOffsetTolerance;
            if (firstLength < quantum || secondLength < quantum)
                throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve its open conic profile at subnormal precision.");
            var first = frame.XAxis.Scale(firstLength);
            var second = frame.YAxis.Scale(secondLength);
            CheckSweepComponents(frame.XAxis, firstLength, first, "open conic first coefficient");
            CheckSweepComponents(frame.YAxis, secondLength, second, "open conic second coefficient");

            var x = ReadCoordinate(frame.Origin.X, first.X, second.X);
            var y = ReadCoordinate(frame.Origin.Y, first.Y, second.Y);
            var z = ReadCoordinate(frame.Origin.Z, first.Z, second.Z);
            CheckIndependentOffsets();
            if (axisOrigin is { } axis)
            {
                var radius = new Vector3d(Farthest(axis.X, x), Farthest(axis.Y, y), Farthest(axis.Z, z)).Length;
                var derivative = new Vector3d(x.Derivative, y.Derivative, z.Derivative).Length;
                // The Rodrigues sum has three terms with total magnitude at most four times the input length.
                if (!FitsFiniteRange(axis.MaximumMagnitude + 4 * radius) || !FitsFiniteRange(4 * derivative))
                    throw OpenConicRangeError();
            }

            (double Min, double Max, double Derivative) ReadCoordinate(double origin, double a, double b)
            {
                var extent = Math.Abs(a) * firstFactor + Math.Abs(b) * secondFactor;
                var tangent = Math.Abs(a) * firstDerivative + Math.Abs(b) * secondDerivative;
                var derivative = Math.Max(tangent, hyperbolic ? extent : 2 * Math.Abs(a));
                var pointError = (arithmeticError * Math.Abs(origin)) + (arithmeticError * extent);
                if (!FitsFiniteRange(extent) || !FitsFiniteRange(derivative) ||
                    !FitsFiniteRange(Math.FusedMultiplyAdd(a, minimumFirstFactor, origin), pointError) ||
                    !FitsFiniteRange(Math.FusedMultiplyAdd(a, firstFactor, origin), pointError))
                    throw OpenConicRangeError();

                var start = OffsetAt(domain.Min);
                var end = OffsetAt(domain.Max);
                var min = Math.Min(start, end);
                var max = Math.Max(start, end);
                // cosh and t² can turn inside the span even if both endpoint values agree.
                var stationary = a == 0 ? double.NaN : hyperbolic ? Math.Atanh(-b / a) : -.5 * (b / a);
                if (domain.Min < stationary && stationary < domain.Max)
                {
                    var interior = OffsetAt(stationary);
                    min = Math.Min(min, interior);
                    max = Math.Max(max, interior);
                }

                if (!FitsFiniteRange(origin + min, pointError) || !FitsFiniteRange(origin + max, pointError))
                    throw OpenConicRangeError();
                return (origin + min, origin + max, derivative);

                double OffsetAt(double t) => hyperbolic
                    ? Math.FusedMultiplyAdd(a, Math.Cosh(t), b * Math.Sinh(t))
                    : Math.FusedMultiplyAdd(a, t * t, b * t);
            }

            void CheckIndependentOffsets()
            {
                var axis = axisOrigin ?? default;
                var worldX = Magnitude(frame.Origin.X).Add(Magnitude(axis.X));
                var worldY = Magnitude(frame.Origin.Y).Add(Magnitude(axis.Y));
                var worldZ = Magnitude(frame.Origin.Z).Add(Magnitude(axis.Z));
                var firstAxis = frame.XAxis;
                var secondAxis = frame.YAxis;
                var overlap = AbsoluteDot(firstAxis, Magnitude(secondAxis.X), Magnitude(secondAxis.Y), Magnitude(secondAxis.Z));

                // A term's own rounding scales with its local gain. Only coordinate additions and
                // the other feature's roundoff can obscure that gain. Project their bounds onto
                // each profile axis, keeping the directions disjoint for an axis-aligned profile.
                // The feature scales are cosh(t) for a hyperbola and max(1, t²) and max(1, |t|)
                // for the two parabola axes respectively. These floors cover the vertex region.
                var secondIntoFirst = hyperbolic ? Math.Tanh(maximumParameter) : Math.Min(1, maximumParameter);
                var firstIntoSecond = hyperbolic ? 1 : firstFactor / Math.Max(1, secondFactor);
                if (!Resolved(firstAxis, firstLength, secondLength, secondIntoFirst) ||
                    !Resolved(secondAxis, secondLength, firstLength, firstIntoSecond))
                    throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve its local profile offsets at the available precision.");

                bool Resolved(Vector3d direction, double feature, double other, double otherGain)
                {
                    var originTerms = AbsoluteDot(direction, worldX, worldY, worldZ);
                    var mixedTerm = overlap.Multiply(Magnitude(other)).Multiply(Magnitude(otherGain));
                    var error = originTerms.Add(mixedTerm).Multiply(Magnitude(arithmeticError));
                    return error.MagnitudeWithin(Magnitude(feature).Multiply(Magnitude(sweepOffsetTolerance)));
                }

                static ScaledNumber AbsoluteDot(Vector3d direction, ScaledNumber x, ScaledNumber y, ScaledNumber z) =>
                    x.Multiply(Magnitude(direction.X)).Add(y.Multiply(Magnitude(direction.Y))).Add(z.Multiply(Magnitude(direction.Z)));

                static ScaledNumber Magnitude(double value) => ScaledNumber.From(Math.Abs(value));
            }

            static double Farthest(double axis, (double Min, double Max, double Derivative) bounds) =>
                Math.Max(Math.Abs(bounds.Min - axis), Math.Abs(bounds.Max - axis));

            bool FitsFiniteRange(double value, double additionalError = 0) =>
                double.IsFinite(Math.Abs(value) + arithmeticError * Math.Abs(value) + additionalError);

            StepGeometryException OpenConicRangeError() => new(entity.Id, "The replica open conic profile exceeds the finite range on its parameter domain.");
        }

        void CheckCircleResolution(Frame3d frame, Point3d axisOrigin, double radius)
        {
            // Plane evaluation and subtraction from the axis can lose an interior angular
            // coordinate even when the four cardinal samples are exactly representable.
            if (!Resolved(frame.Origin.X, axisOrigin.X, frame.XAxis.X, frame.YAxis.X) ||
                !Resolved(frame.Origin.Y, axisOrigin.Y, frame.XAxis.Y, frame.YAxis.Y) ||
                !Resolved(frame.Origin.Z, axisOrigin.Z, frame.XAxis.Z, frame.YAxis.Z))
                throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve its local profile offsets at the available precision.");

            bool Resolved(double center, double axis, double x, double y) => Math.Abs(x) + Math.Abs(y) <= 1e-12 ||
                Math.Max(Math.Abs(center), Math.Abs(axis)) / radius <= sweepOffsetTolerance / CertifiedGeometry.Gamma(8);
        }

        void CheckSplineRevolutionResolution(BSplineCurve spline, Point3d[] movedPoints, Point3d axisOrigin)
        {
            var controls = spline.ControlPoints;
            var degree = spline.Degree;
            var knots = spline.Knots;
            for (var span = degree; span < controls.Length; span++)
            {
                if (knots[span] == knots[span + 1])
                    continue;

                var first = span - degree;
                var origin = controls[first];
                var world = new Bounds3d(movedPoints[first], movedPoints[first]);
                var relative = new Bounds3d(default, default);
                for (var i = first + 1; i <= span; i++)
                {
                    world = world.Include(movedPoints[i]);
                    // Measure the variation before adding the large replica origin. The
                    // endpoints showing distinct world coordinates do not resolve the interior.
                    var offset = orientation.Transform(controls[i].OffsetFrom(origin)).Scale(scale);
                    if (!offset.IsFinite)
                        throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve its local profile offsets at the available precision.");
                    relative = relative.Include(offset.AsPoint());
                }

                // Only the controls that contribute on this knot span set its coordinate scale.
                CheckSweepResolution(world, axisOrigin, relative.Size, arithmeticSteps: 8 + 4 * (degree + 1));
            }
        }

        void CheckSweepResolution(Bounds3d world, Point3d axisOrigin, Vector3d variation, int arithmeticSteps)
        {
            // Cartesian profile evaluation rounds before a sweep can recover local variation.
            // Coordinates that are constant on the active profile span need no resolution check.
            var ratio = sweepOffsetTolerance / CertifiedGeometry.Gamma(arithmeticSteps);
            if (!Resolved(world.Min.X, world.Max.X, axisOrigin.X, variation.X) ||
                !Resolved(world.Min.Y, world.Max.Y, axisOrigin.Y, variation.Y) ||
                !Resolved(world.Min.Z, world.Max.Z, axisOrigin.Z, variation.Z))
                throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve its local profile offsets at the available precision.");

            bool Resolved(double minimum, double maximum, double axis, double delta) => delta == 0 ||
                double.IsFinite(delta) && Math.Max(Math.Max(Math.Abs(minimum), Math.Abs(maximum)), Math.Abs(axis)) / Math.Abs(delta) <= ratio;
        }

        void CheckSweepOffset(Vector3d source, Vector3d observed)
        {
            // Bound loss relative to the local shape, whose offset is later rotated independently
            // of the large world coordinates where the profile and axis happen to be stored.
            var expected = orientation.Transform(source).Scale(scale);
            var magnitude = expected.MaximumMagnitude;
            if (!expected.IsFinite || !observed.IsFinite || (source != default && magnitude == 0) ||
                (observed != expected && !(observed.Subtract(expected).MaximumMagnitude / magnitude <= sweepOffsetTolerance)))
                throw new StepGeometryException(entity.Id, "The replica sweep cannot preserve its local profile offsets at the available precision.");
        }

        Vector3d MoveSweepDisplacement(Vector3d vector, string role)
        {
            var turned = orientation.Transform(vector);
            var moved = turned.Scale(scale);
            if (!moved.IsFinite || moved == default)
                throw new StepGeometryException(entity.Id, $"The replica {role} must be finite and nonzero.");
            CheckSweepComponents(turned, scale, moved, role);
            return moved;
        }

        void CheckSweepComponents(Vector3d vector, double multiplier, Vector3d represented, string role)
        {
            var factor = ScaledNumber.From(multiplier);
            var error = ScaledNumber.From(vector.MaximumMagnitude).Multiply(factor)
                .Multiply(ScaledNumber.From(CertifiedGeometry.Gamma(16)));
            // A subnormal result can remain nonzero while rounding changes its direction or speed.
            if (!Preserved(vector.X, represented.X) || !Preserved(vector.Y, represented.Y) || !Preserved(vector.Z, represented.Z))
                throw new StepGeometryException(entity.Id, $"The replica {role} loses precision in its scaled components.");

            bool Preserved(double component, double value) => ScaledNumber.From(component).Multiply(factor)
                .Subtract(ScaledNumber.From(value)).MagnitudeWithin(error);
        }

        double ScaleRadius(double radius)
        {
            var scaled = radius * scale;
            if (!(scaled > 0 && double.IsFinite(scaled)))
                throw new StepGeometryException(entity.Id, "A scaled replica radius must be finite and positive.");
            return scaled;
        }

        double ScaleSweepLength(double radius, string role)
        {
            var scaled = ScaleRadius(radius);
            var exact = ScaledNumber.From(radius).Multiply(ScaledNumber.From(scale));
            var error = exact.Multiply(ScaledNumber.From(CertifiedGeometry.Gamma(16)));
            if (!exact.Subtract(ScaledNumber.From(scaled)).MagnitudeWithin(error))
                throw new StepGeometryException(entity.Id, $"The replica sweep loses precision in {role}.");
            return scaled;
        }

        TorusSurface3d MoveTorus(TorusSurface3d torus)
        {
            var major = ScaleRadius(torus.MajorRadius);
            var minor = ScaleRadius(torus.MinorRadius);
            if (!(minor < major))
                throw new StepGeometryException(entity.Id, "The scaled replica cannot represent distinct ring torus radii.");
            return new(moved, major, minor, torus.TubeStartRadians);
        }

        ToroidalSurface3d MoveToroidal(ToroidalSurface3d torus)
        {
            var major = torus.MajorRadius * scale;
            var minor = ScaleRadius(torus.MinorRadius);
            if (!double.IsFinite(major) || major == 0 && torus.MajorRadius != 0)
                throw new StepGeometryException(entity.Id, "The scaled toroidal replica cannot preserve the signed major radius.");

            // A positive similarity preserves whether the radial coefficient can vanish or change sign.
            if (Math.Abs(major).CompareTo(minor) != Math.Abs(torus.MajorRadius).CompareTo(torus.MinorRadius))
                throw new StepGeometryException(entity.Id, "The scaled toroidal replica cannot preserve the relation between its radii.");
            return new(moved, major, minor, torus.SelectOuter);
        }
    }

    private static BSplineSurface MoveSplineSurface(ulong id, BSplineSurface spline, Transform3d transform)
    {
        var source = spline.ControlPoints;
        var points = new Point3d[source.Length];
        var originalByMoved = new Dictionary<Point3d, Point3d>(source.Length);
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = transform.Transform(source[i]);
            CheckMovedControl(id, originalByMoved, source[i], points[i]);
        }
        return BSplineSurface.CreateUnclamped(spline.DegreeU, spline.DegreeV, points, spline.KnotsU, spline.KnotsV, spline.Weights);
    }

    private static HomogeneousBSplineSurface MoveBrokenSplineSurface(ulong id, HomogeneousBSplineSurface spline, Transform3d transform)
    {
        HomogeneousBSplineSurface moved;
        try
        {
            // Preserve both sides of each authored full-multiplicity knot and each stored weight.
            moved = spline.TransformAffine(transform);
        }
        catch (ArithmeticException error)
        {
            throw new StepGeometryException(id, "The replica spline control exceeds the finite range.", error);
        }

        var source = spline.ControlPoints;
        var points = moved.ControlPoints;
        var originalByMoved = new Dictionary<Point3d, Point3d>(source.Length);
        for (var i = 0; i < source.Length; i++)
        {
            if (!source[i].TryGetCartesianPoint(out var point) || !points[i].TryGetCartesianPoint(out var mapped))
                throw new StepGeometryException(id, "The replica spline control has no finite Cartesian point.");
            CheckMovedControl(id, originalByMoved, point, mapped);
            if (!RepresentsMovedControl(point, mapped, transform))
                throw new StepGeometryException(id, "The replica spline control loses precision in its Cartesian projection.");
        }
        return moved;
    }

    private static bool RepresentsMovedControl(Point3d source, Point3d mapped, Transform3d transform)
    {
        var origin = ScaledVector3d.From(transform.Origin.OffsetFrom(default));
        var x = ScaledVector3d.From(transform.XAxis).Scale(ScaledNumber.From(source.X));
        var y = ScaledVector3d.From(transform.YAxis).Scale(ScaledNumber.From(source.Y));
        var z = ScaledVector3d.From(transform.ZAxis).Scale(ScaledNumber.From(source.Z));
        return Matches(mapped.X, origin.X, x.X, y.X, z.X) &&
            Matches(mapped.Y, origin.Y, x.Y, y.Y, z.Y) &&
            Matches(mapped.Z, origin.Z, x.Z, y.Z, z.Z);

        static bool Matches(double coordinate, ScaledNumber translation, ScaledNumber xTerm, ScaledNumber yTerm, ScaledNumber zTerm)
        {
            // Bound ordinary roundoff through both evaluations by this coordinate's affine terms,
            // including terms that cancel. A weight-dependent allowance could hide lost numerator bits.
            var expected = translation.Add(xTerm).Add(yTerm).Add(zTerm);
            var rounded = expected.ToDouble();
            var scale = Magnitude(translation).Add(Magnitude(xTerm)).Add(Magnitude(yTerm)).Add(Magnitude(zTerm));
            var difference = expected.Subtract(ScaledNumber.From(coordinate));
            return double.IsFinite(rounded) && (rounded == coordinate ||
                difference.MagnitudeWithin(scale.Multiply(ScaledNumber.From(CertifiedGeometry.Gamma(16)))));
        }

        static ScaledNumber Magnitude(ScaledNumber value) => new(Math.Abs(value.Significand), value.Exponent);
    }

    private static void CheckMovedControl(ulong id, Dictionary<Point3d, Point3d> originalByMoved, Point3d point, Point3d moved)
    {
        if (!moved.IsFinite)
            throw new StepGeometryException(id, "The replica spline control exceeds the finite range.");
        if (!originalByMoved.TryAdd(moved, point) && originalByMoved[moved] != point)
            throw new StepGeometryException(id, "Distinct spline controls collapse in the replica at the available precision.");
    }
}
