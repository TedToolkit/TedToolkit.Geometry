// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spatial equations in SolidCraft's crates/sketch/src/wire_solve.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double WireDirectionTolerance = 1e-9;

    private readonly record struct WireOperand(int Point, Point3d Position)
    {
        public bool IsFitPoint => Point >= 0;
        public static WireOperand Fit(int index) => new(index, default);
        public static WireOperand Fixed(Point3d position) => new(-1, position);
        public Point3d At(ReadOnlySpan<Point3d> pose) => IsFitPoint ? pose[Point] : Position;
    }

    private readonly record struct WireRelation(int Index, WireConstraint3d Constraint, WireOperand[] Operands, bool Available)
    {
        public IEnumerable<int> FitPoints => Operands.Where(operand => operand.IsFitPoint).Select(operand => operand.Point);

        public int RowCount => Constraint.Kind switch
        {
            WireConstraintKind.AlongAxis or WireConstraintKind.PointOnArc or WireConstraintKind.TangentSegmentToPlane or
                WireConstraintKind.TangentArcToPlane or WireConstraintKind.TangentSplineToPlane or
                WireConstraintKind.TangentSegmentEndToPlane => 2,
            WireConstraintKind.PointOnLine or WireConstraintKind.Parallel or WireConstraintKind.PerpendicularToPlane or
                WireConstraintKind.TangentSegmentToArc => 3,
            WireConstraintKind.TangentSegmentEndToArc or WireConstraintKind.TangentSplineToArc => 4,
            WireConstraintKind.TangentArcToArc => 5,
            WireConstraintKind.Collinear or WireConstraintKind.Tangent or WireConstraintKind.TangentArcToSegment or
                WireConstraintKind.TangentSplineToSegment => 6,
            WireConstraintKind.Angle when Constraint.Value is <= WireDirectionTolerance or >= Math.PI - WireDirectionTolerance => 3,
            WireConstraintKind.PlaneAngle when Constraint.Value >= Math.PI / 2 - WireDirectionTolerance => 3,
            _ => 1,
        };

        public bool LimitsStepBySize => Constraint.Kind is WireConstraintKind.Angle or WireConstraintKind.PlaneAngle or
            WireConstraintKind.Parallel or WireConstraintKind.Perpendicular or WireConstraintKind.Collinear or
            WireConstraintKind.ParallelToPlane or WireConstraintKind.PerpendicularToPlane or WireConstraintKind.Tangent or
            WireConstraintKind.TangentSegmentToPlane or WireConstraintKind.TangentArcToPlane or WireConstraintKind.TangentSplineToPlane or
            WireConstraintKind.TangentSegmentEndToPlane || IsWireCurveContact(Constraint.Kind);
    }

    private static WireRelation BindWireRelation(WireSolveRequest3d request, int index)
    {
        var relation = request.Constraints[index];
        var pointCount = request.Points.Length;
        var available = true;
        WireSpace3d? space = null;
        if ((relation.FirstIsReference || relation.SecondIsReference) &&
            !(relation.Kind == WireConstraintKind.Tangent && !relation.SecondIsReference) &&
            !(IsWireCurveContact(relation.Kind) && !relation.FirstIsReference) &&
            relation.Kind is not (WireConstraintKind.Coincident or WireConstraintKind.Distance or
            WireConstraintKind.AxisDistance or WireConstraintKind.PointOnLine or WireConstraintKind.PointOnArc or
            WireConstraintKind.Parallel or WireConstraintKind.Perpendicular or WireConstraintKind.Collinear or
            WireConstraintKind.EqualLength or WireConstraintKind.Angle))
            throw Invalid("This kind requires fit operands for the point and curve addresses.");

        var first = relation.First;
        var second = relation.Second;
        var fixedFirst = relation.FirstIsReference;
        var fixedSecond = relation.SecondIsReference;
        WireOperand[] operands = relation.Kind switch
        {
            WireConstraintKind.Fix or WireConstraintKind.OnPlane or WireConstraintKind.PlaneDistance =>
                [Point(request, first, fixedFirst)],
            WireConstraintKind.Coincident or WireConstraintKind.Distance or WireConstraintKind.AxisDistance =>
                [Point(request, first, fixedFirst), Point(request, Other(), fixedSecond)],
            WireConstraintKind.PointOnLine => [Point(request, first, fixedFirst), .. Segment(request, second, fixedSecond)],
            WireConstraintKind.AlongAxis or WireConstraintKind.ParallelToPlane or WireConstraintKind.PlaneAngle or
                WireConstraintKind.PerpendicularToPlane or WireConstraintKind.TangentSegmentToPlane =>
                Segment(request, first, fixedFirst),
            WireConstraintKind.Parallel or WireConstraintKind.Perpendicular or WireConstraintKind.Collinear or
                WireConstraintKind.EqualLength or WireConstraintKind.Angle =>
                    [.. Segment(request, first, fixedFirst), .. Segment(request, Other(), fixedSecond)],
            WireConstraintKind.TangentArcToPlane when (uint)relation.ArcEnd <= (uint)WireEnd3d.End => Arc(request, first, false),
            WireConstraintKind.TangentSplineToPlane => ControlLeg(request),
            WireConstraintKind.TangentSegmentEndToPlane => SegmentTip(request),
            WireConstraintKind.TangentSegmentToArc => [.. Segment(request, first, false), .. Arc(request, second, fixedSecond)],
            WireConstraintKind.TangentSegmentEndToArc => [.. SegmentTip(request), .. Arc(request, second, fixedSecond)],
            WireConstraintKind.TangentSplineToSegment => [.. ControlLeg(request), .. Segment(request, second, fixedSecond)],
            WireConstraintKind.TangentSplineToArc => [.. ControlLeg(request), .. Arc(request, second, fixedSecond)],
            WireConstraintKind.TangentArcToSegment => [.. ArcTip(request), .. Segment(request, second, fixedSecond)],
            WireConstraintKind.TangentArcToArc => [.. ArcTip(request), .. Arc(request, Other(), fixedSecond)],
            WireConstraintKind.ArcRadius => Arc(request, first, fixedFirst),
            WireConstraintKind.EqualRadius => [.. Arc(request, first, fixedFirst), .. Arc(request, Other(), fixedSecond)],
            WireConstraintKind.PointOnArc => [Point(request, first, fixedFirst), .. Arc(request, second, fixedSecond)],
            WireConstraintKind.Tangent => [.. Segment(request, first, fixedFirst), .. Arc(request, second, fixedSecond)],
            _ => throw Invalid("Unknown spatial relation."),
        };

        if (Array.TrueForAll(operands, static operand => !operand.IsFitPoint))
            throw Invalid("A spatial constraint must address at least one fit point.");

        if (relation.Kind is WireConstraintKind.AlongAxis or WireConstraintKind.AxisDistance && (uint)relation.Axis > (uint)WireAxis3d.Z)
            throw Invalid("The spatial axis is invalid.");

        if (relation.Kind == WireConstraintKind.Fix && !IsWirePosition(relation.Position))
            throw Invalid("The fixed position is outside the spatial coordinate range.");

        if (relation.Kind == WireConstraintKind.Tangent &&
            ((uint)relation.SegmentEnd > (uint)WireEnd3d.End || (uint)relation.ArcEnd > (uint)WireEnd3d.End))
            throw Invalid("Tangency must address a start or end of each wire.");

        if (relation.Kind == WireConstraintKind.PointOnArc && operands[0].IsFitPoint && operands.AsSpan(1).Contains(operands[0]))
            throw Invalid("A fit point is already on its own arc.");

        if (relation.Kind is WireConstraintKind.OnPlane or WireConstraintKind.PlaneDistance or WireConstraintKind.ParallelToPlane or
            WireConstraintKind.PlaneAngle or WireConstraintKind.PerpendicularToPlane or WireConstraintKind.TangentSegmentToPlane or
            WireConstraintKind.TangentArcToPlane or WireConstraintKind.TangentSplineToPlane or WireConstraintKind.TangentSegmentEndToPlane)
        {
            if (relation.PlaneReference is { } plane)
                relation = relation with { Plane = Reference(request.References, plane, WireReferenceKind.ModelPlane).Plane };
            else if (!IsWirePlane(relation.Plane))
                throw Invalid("A plane needs a finite origin and a unit normal.");
        }
        else if (relation.PlaneReference.HasValue)
            throw Invalid("This constraint does not use a plane.");

        var dimension = IsWireDimension(relation.Kind);
        if (relation.IsDriven && (!dimension || !double.IsFinite(relation.Value)))
            throw Invalid("A reference dimension needs a measurable relation and a finite value.");

        if (dimension && !relation.IsDriven)
        {
            var allowed = relation.Kind switch
            {
                WireConstraintKind.Distance => relation.Value is >= 1e-6 and <= 1e6,
                WireConstraintKind.ArcRadius => relation.Value is > 1e-9 and <= 1e6,
                WireConstraintKind.AxisDistance or WireConstraintKind.PlaneDistance => Math.Abs(relation.Value) <= 1e6,
                WireConstraintKind.Angle => relation.Value is >= 0 and <= Math.PI,
                WireConstraintKind.PlaneAngle => relation.Value is >= 0 and <= Math.PI / 2,
                _ => false,
            };
            if (!allowed)
                throw Invalid("The driving dimension is outside its supported range.");
        }

        return new(index, relation, operands, available);

        WireOperand Point(WireSolveRequest3d inputs, int point, bool isReference)
        {
            if (isReference)
            {
                var anchor = Reference(inputs.References, point, WireReferenceKind.Point);
                if (anchor.EdgePoint is not { } pick)
                    return WireOperand.Fixed(anchor.First);
                var edge = Reference(inputs.References, pick.Edge, WireReferenceKind.Circle, WireReferenceKind.Line);
                if (edge.Kind == WireReferenceKind.Line)
                    return WireOperand.Fixed(pick.Tip == WireEnd3d.Start ? edge.First : edge.Second);
                if (edge.EdgeTips is not { } tips)
                {
                    available = false;
                    return WireOperand.Fixed(default);
                }
                var at = pick.Tip == WireEnd3d.Start ? tips.Start : tips.End;
                available &= IsWirePosition(at);
                return WireOperand.Fixed(at);
            }
            if ((uint)point >= (uint)pointCount)
                throw Invalid("A spatial point index is invalid.");

            ReadSpace(WirePointSpace(inputs.PointSpaces, point));
            return WireOperand.Fit(point);
        }

        WireOperand[] Segment(WireSolveRequest3d inputs, int segment, bool isReference)
        {
            if (isReference)
            {
                var fixedLine = Reference(inputs.References, segment, WireReferenceKind.Line);
                return [WireOperand.Fixed(fixedLine.First), WireOperand.Fixed(fixedLine.Second)];
            }

            if ((uint)segment >= (uint)inputs.Segments.Length)
                throw Invalid("A spatial segment index is invalid.");
            var line = inputs.Segments[segment];
            return [Point(inputs, line.Start, false), Point(inputs, line.End, false)];
        }

        WireOperand[] SegmentTip(WireSolveRequest3d inputs)
        {
            if ((uint)relation.SegmentEnd > (uint)WireEnd3d.End)
                throw Invalid("The segment endpoint is invalid.");
            var pair = Segment(inputs, first, false);
            if (relation.SegmentEnd == WireEnd3d.End)
                Array.Reverse(pair);
            return pair;
        }

        WireOperand[] ArcTip(WireSolveRequest3d inputs)
        {
            if ((uint)relation.ArcEnd > (uint)WireEnd3d.End)
                throw Invalid("The arc endpoint is invalid.");
            return Arc(inputs, first, false);
        }

        WireOperand[] ControlLeg(WireSolveRequest3d inputs)
        {
            if ((uint)first >= (uint)inputs.Splines.Length || (uint)relation.SegmentEnd > (uint)WireEnd3d.End)
                throw Invalid("A control spline index or endpoint is invalid.");
            var spline = inputs.Splines[first];
            if (!spline.ControlDegree.HasValue)
                throw Invalid("Tangency needs a control spline.");

            var ids = spline.Points;
            return relation.SegmentEnd == WireEnd3d.Start
                ? [Point(inputs, ids[0], false), Point(inputs, ids[1], false)]
                : [Point(inputs, ids[^1], false), Point(inputs, ids[^2], false)];
        }

        WireOperand[] Arc(WireSolveRequest3d inputs, int arc, bool isReference)
        {
            if (isReference)
            {
                var circle = Reference(inputs.References, arc, WireReferenceKind.Circle);
                return [WireOperand.Fixed(circle.First), WireOperand.Fixed(circle.Second), WireOperand.Fixed(circle.Third)];
            }

            if ((uint)arc >= (uint)inputs.Arcs.Length)
                throw Invalid("A spatial arc index is invalid.");
            var binding = inputs.Arcs[arc];
            return [Point(inputs, binding.Start, false), Point(inputs, binding.Through, false), Point(inputs, binding.End, false)];
        }

        WireReference3d Reference(ReadOnlySpan<WireReference3d> references, int address, WireReferenceKind expected,
            WireReferenceKind? alternate = null)
        {
            if ((uint)address >= (uint)references.Length || references[address].Kind != expected && references[address].Kind != alternate)
                throw Invalid("The fixed reference index or kind is invalid.");
            var reference = references[address];
            ReadSpace(reference.Space);
            available &= reference.IsResolved && IsUsableWireReference(reference);
            return reference;
        }

        void ReadSpace(WireSpace3d operandSpace)
        {
            if ((uint)operandSpace > (uint)WireSpace3d.World)
                throw Invalid("A wire reference space is invalid.");
            if (space.HasValue && space.Value != operandSpace)
                available = false;
            space ??= operandSpace;
        }

        int Other() => first != second || fixedFirst != fixedSecond ? second : throw Invalid("The operands must be distinct.");

        ArgumentOutOfRangeException Invalid(string message) =>
            new(nameof(WireSolveRequest3d.Constraints), index, message);
    }

    private static bool IsWirePlane(Plane3d plane) =>
        IsWirePosition(plane.Origin) && Math.Abs(plane.Normal.Length - 1) <= WireDirectionTolerance;

    private static bool IsUsableWireReference(WireReference3d reference) => reference.Kind switch
    {
        WireReferenceKind.Point => IsWirePosition(reference.First),
        WireReferenceKind.Line => IsWirePosition(reference.First) && IsWirePosition(reference.Second) &&
            WireOffset(reference.First, reference.Second).Length >= WireMinimumSegmentLength,
        WireReferenceKind.Circle => IsWirePosition(reference.First) && IsWirePosition(reference.Second) && IsWirePosition(reference.Third) &&
            TryBuildWireArc(reference.First, reference.Second, reference.Third, out _),
        WireReferenceKind.ModelPlane => reference.Space == WireSpace3d.Component && IsWirePlane(reference.Plane),
        _ => false,
    };

    private static bool IsWireDimension(WireConstraintKind kind) => kind is WireConstraintKind.Distance or
        WireConstraintKind.AxisDistance or WireConstraintKind.Angle or WireConstraintKind.PlaneDistance or
        WireConstraintKind.PlaneAngle or WireConstraintKind.ArcRadius;

    private static Vector3d AxisDirection(WireAxis3d axis) => axis switch
    {
        WireAxis3d.X => new(1, 0, 0),
        WireAxis3d.Y => new(0, 1, 0),
        _ => new(0, 0, 1),
    };

    private static void WriteWireRows<T>(WireConstraint3d relation, ReadOnlySpan<ConstraintVector3d<T>> points, Span<T> rows)
        where T : struct, IConstraintScalar<T>
    {
        var first = points[0];
        var second = points.Length > 1 ? points[1] : default;
        var offset = second - first;
        var target = T.Constant(relation.Value);
        switch (relation.Kind)
        {
            case WireConstraintKind.PointOnLine:
                ConstraintGeometry3d.PointOnLine(first, second, points[2]).CopyTo(rows);
                break;
            case WireConstraintKind.AlongAxis:
                (rows[0], rows[1]) = relation.Axis switch
                {
                    WireAxis3d.X => (offset.Y, offset.Z),
                    WireAxis3d.Y => (offset.Z, offset.X),
                    _ => (offset.X, offset.Y),
                };
                break;
            case WireConstraintKind.Distance:
                rows[0] = offset.Length() - target;
                break;
            case WireConstraintKind.AxisDistance:
                var axis = ConstraintVector3d<T>.Constant(AxisDirection(relation.Axis));
                rows[0] = ConstraintGeometry3d.PlaneDistance(second, first, relation.Reversed ? -axis : axis) - target;
                break;
            case WireConstraintKind.OnPlane:
            case WireConstraintKind.PlaneDistance:
                rows[0] = ConstraintGeometry3d.PlaneDistance(first, ConstraintVector3d<T>.Constant(relation.Plane.Origin),
                    DirectedNormal<T>(relation)) - (relation.Kind == WireConstraintKind.OnPlane ? T.Constant(0) : target);
                break;
            // cad-geom/src/constraint.rs::perpendicular_to_plane and the three
            // tangent_to_plane residuals in sketch/src/wire_solve.rs.
            case WireConstraintKind.PerpendicularToPlane:
                ConstraintGeometry3d.Unit(offset).Cross(ConstraintVector3d<T>.Constant(relation.Plane.Normal))
                    .Scale(ConstraintGeometry3d.Weight(offset.Length())).CopyTo(rows);
                break;
            case WireConstraintKind.TangentSegmentToPlane:
            case WireConstraintKind.TangentSegmentEndToPlane:
            case WireConstraintKind.TangentSplineToPlane:
            case WireConstraintKind.TangentArcToPlane:
                WritePlaneContact(relation, points, rows);
                break;
            case WireConstraintKind.ParallelToPlane:
                rows[0] = ConstraintGeometry3d.Unit(offset).Dot(DirectedNormal<T>(relation)) * ConstraintGeometry3d.Weight(offset.Length());
                break;
            case WireConstraintKind.PlaneAngle:
                ConstraintGeometry3d.WritePlaneAngleResiduals(first, second, ConstraintVector3d<T>.Constant(relation.Plane.Normal),
                    relation.Reversed, relation.Value, rows);
                break;
            case WireConstraintKind.ArcRadius:
                rows[0] = ConstraintGeometry3d.Circumradius(first, second, points[2]) - target;
                break;
            case WireConstraintKind.EqualRadius:
                rows[0] = ConstraintGeometry3d.Circumradius(first, second, points[2]) -
                    ConstraintGeometry3d.Circumradius(points[3], points[4], points[5]);
                break;
            case WireConstraintKind.PointOnArc:
                (rows[0], rows[1]) = ConstraintGeometry3d.PointOnCircle(first, second, points[2], points[3]);
                break;
            case WireConstraintKind.Tangent:
                WriteWireTangent(relation, points, rows);
                break;
            case var kind when IsWireCurveContact(kind):
                WriteWireCurveContact(relation, points, rows);
                break;
            default:
                WriteWireLinePair(relation, offset, points[3] - points[2], points[2] - first, rows);
                break;
        }
    }

    private static void WritePlaneContact<T>(WireConstraint3d relation, ReadOnlySpan<ConstraintVector3d<T>> points, Span<T> rows)
        where T : struct, IConstraintScalar<T>
    {
        var origin = ConstraintVector3d<T>.Constant(relation.Plane.Origin);
        var normal = ConstraintVector3d<T>.Constant(relation.Plane.Normal);
        var start = points[0];
        var run = points[1] - start;
        rows[0] = ConstraintGeometry3d.PlaneDistance(start, origin, normal);
        if (relation.Kind == WireConstraintKind.TangentSegmentToPlane)
        {
            rows[1] = ConstraintGeometry3d.PlaneDistance(points[1], origin, normal);
            return;
        }

        if (relation.Kind is WireConstraintKind.TangentSplineToPlane or WireConstraintKind.TangentSegmentEndToPlane)
        {
            rows[1] = ConstraintGeometry3d.Unit(run).Dot(normal) * ConstraintGeometry3d.Weight(run.Length());
            return;
        }

        var chord = points[2] - start;
        var contact = relation.ArcEnd == WireEnd3d.Start ? start : points[2];
        var center = ConstraintGeometry3d.Circumcenter(start, points[1], points[2]);
        var tangent = ConstraintGeometry3d.Unit(run.Cross(chord).Cross(contact - center));
        rows[0] = ConstraintGeometry3d.PlaneDistance(contact, origin, normal);
        rows[1] = tangent.Dot(normal) * ConstraintGeometry3d.Weight(chord.Length());
    }

    private static void WriteWireTangent<T>(WireConstraint3d relation, ReadOnlySpan<ConstraintVector3d<T>> points, Span<T> rows)
        where T : struct, IConstraintScalar<T>
    {
        var start = points[2];
        var through = points[3];
        var end = points[4];
        var center = ConstraintGeometry3d.Circumcenter(start, through, end);
        var normal = (through - start).Cross(end - start);
        var contact = relation.ArcEnd == WireEnd3d.Start ? start : end;
        var direction = ConstraintGeometry3d.Unit(normal.Cross(contact - center));
        if (relation.ArcEnd == WireEnd3d.Start)
            direction = -direction;

        var lineEnd = relation.SegmentEnd == WireEnd3d.Start ? points[0] : points[1];
        var far = relation.SegmentEnd == WireEnd3d.Start ? points[1] : points[0];
        var run = far - lineEnd;
        (ConstraintGeometry3d.Unit(run) - direction).Scale(ConstraintGeometry3d.Weight(run.Length())).CopyTo(rows);
        (lineEnd - contact).CopyTo(rows[3..]);
    }

    private static void WriteWireLinePair<T>(WireConstraint3d relation, ConstraintVector3d<T> first, ConstraintVector3d<T> second,
        ConstraintVector3d<T> firstToSecond, Span<T> rows) where T : struct, IConstraintScalar<T>
    {
        if (relation.Kind == WireConstraintKind.EqualLength)
        {
            rows[0] = first.Length() - second.Length();
            return;
        }

        var u = ConstraintGeometry3d.Unit(first);
        var v = ConstraintGeometry3d.Unit(second);
        var size = ConstraintGeometry3d.Size(first, second);
        switch (relation.Kind)
        {
            case WireConstraintKind.Angle:
                if (relation.Reversed)
                    u = -u;
                if (relation.SecondReversed)
                    v = -v;
                if (relation.Value <= WireDirectionTolerance)
                    (u - v).Scale(size).CopyTo(rows);
                else if (relation.Value >= Math.PI - WireDirectionTolerance)
                    (u + v).Scale(size).CopyTo(rows);
                else
                    rows[0] = (T.Atan2(u.Cross(v).Length(), u.Dot(v)) - T.Constant(relation.Value)) * size;
                break;
            case WireConstraintKind.Perpendicular:
                rows[0] = u.Dot(v) * size;
                break;
            default:
                u.Cross(v).Scale(size).CopyTo(rows);
                if (relation.Kind == WireConstraintKind.Collinear)
                    firstToSecond.Cross(u).CopyTo(rows[3..]);
                break;
        }
    }

    private static ConstraintVector3d<T> DirectedNormal<T>(WireConstraint3d relation) where T : struct, IConstraintScalar<T>
    {
        var normal = ConstraintVector3d<T>.Constant(relation.Plane.Normal);
        return relation.Reversed ? -normal : normal;
    }

    private static double? MeasureWireDimension(WireRelation binding, ReadOnlySpan<Point3d> points)
    {
        var relation = binding.Constraint;
        if (!binding.Available || !IsWireDimension(relation.Kind))
            return null;

        var first = binding.Operands[0].At(points);
        var second = binding.Operands.Length > 1 ? binding.Operands[1].At(points) : default;
        var run = WireOffset(second, first);
        var side = relation.Reversed ? -1 : 1;
        return relation.Kind switch
        {
            WireConstraintKind.Distance => run.Length,
            WireConstraintKind.AxisDistance => side * run.Dot(AxisDirection(relation.Axis)),
            WireConstraintKind.PlaneDistance => side * first.GetSignedProjection(relation.Plane.Origin, relation.Plane.Normal),
            WireConstraintKind.PlaneAngle => Math.Abs(ConstraintGeometry3d.PlaneAngle(ConstraintVector3d<ConstraintReal>.Constant(first),
                ConstraintVector3d<ConstraintReal>.Constant(second), ConstraintVector3d<ConstraintReal>.Constant(relation.Plane.Normal)).Angle.Value),
            WireConstraintKind.ArcRadius => ArcRadius(binding.Operands[2].At(points)),
            WireConstraintKind.Angle => LineAngle(points),
            _ => null,
        };

        double? ArcRadius(Point3d end)
        {
            var radius = ConstraintGeometry3d.Circumradius(ConstraintVector3d<ConstraintReal>.Constant(first),
                ConstraintVector3d<ConstraintReal>.Constant(second), ConstraintVector3d<ConstraintReal>.Constant(end)).Value;
            return double.IsFinite(radius) ? radius : null;
        }

        double LineAngle(ReadOnlySpan<Point3d> pose)
        {
            var other = WireOffset(binding.Operands[3].At(pose), binding.Operands[2].At(pose));
            var cosineSign = relation.Reversed == relation.SecondReversed ? 1 : -1;
            return Math.Atan2(run.Cross(other).Length, cosineSign * run.Dot(other));
        }
    }
}
