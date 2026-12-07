// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the boundary construction in SolidCore's blend/blend_setback/curved.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;

namespace TedToolkit.Geometry;

internal sealed record SetbackCurvedSide(HomogeneousBSplineCurve Curve, HomogeneousBSplineCurve TangentU,
    HomogeneousBSplineCurve TangentV, double Speed, Vector2d InteriorDirection);

internal sealed record SetbackCurvedBoundary(Point3d Origin, Vector3d Axis, Vector3d AxisX, Vector3d AxisY, bool Convex,
    double RoundingFactor, SetbackCornerSide[] Cycle, SetbackFace[] LocalFaces, SetbackGraphRound[] Rounds,
    SetbackCurvedSide[] StartSides, SetbackCurvedSide[] EndSides, double[] FaceCurvatures, double[] RoundCurvatures,
    Point2d[] BasePoints, Point2d Center, double Radius, Point2d[] Domain)
{
    internal static SetbackCurvedBoundary Create(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackRound> rounds,
        double tolerance)
    {
        var cycle = SetbackCorner.ReadCycle(faces, rounds, 2, tolerance);
        var raw = new SetbackEndSection[rounds.Length];
        foreach (var side in cycle)
            raw[side.RoundIndex] = side.Section;
        var origin = default(Vector3d);
        foreach (var section in raw)
            origin = origin.Add(section.Position.Evaluate(0).OffsetFrom(default))
                .Add(section.Position.Evaluate(1).OffsetFrom(default));
        origin = origin.Scale(.5 / raw.Length);
        var size = 0d;
        foreach (var section in raw)
            size = Math.Max(size, Math.Max(section.Position.Evaluate(0).OffsetFrom(origin.AsPoint()).Length,
                section.Position.Evaluate(1).OffsetFrom(origin.AsPoint()).Length));
        if (!(size > 0 && double.IsFinite(size) && origin.IsFinite))
            throw new ArgumentException("The round ends do not span a finite corner.", nameof(rounds));

        for (var i = 0; i < raw.Length; i++)
            raw[i] = new(Translate(raw[i].Position), Translate(raw[i].First), Translate(raw[i].Second!));
        var local = new SetbackFace[faces.Length];
        for (var i = 0; i < faces.Length; i++)
            local[i] = TranslateFace(faces[i], origin.Scale(-1));

        var count = cycle.Length;
        var sections = new SetbackGraphRound[count];
        var sum = default(Vector3d);
        var convexity = 0;
        for (var i = 0; i < count; i++)
        {
            var side = cycle[i];
            var face = local[side.FaceIndex];
            var end = local[cycle[(i + 1) % count].FaceIndex];
            var round = SetbackCorner.ReadGeometricSection(raw[side.RoundIndex], 1);
            var position = round.Position.ControlPoints.ToArray();
            var derivative = round.First.ControlPoints.ToArray();
            if (side.Reversed)
            {
                Array.Reverse(position);
                Array.Reverse(derivative);
            }
            if (!rounds[side.RoundIndex].CornerAbove)
                for (var j = 0; j < derivative.Length; j++)
                    derivative[j] = ScaleControl(derivative[j], -1);
            var midpoint = round.Position.Evaluate(.5);
            sections[i] = new(position, derivative, ReadRail(position[0], derivative[0], face, tolerance),
                ReadRail(position[^1], derivative[^1], end, tolerance), midpoint);

            sum = sum.Add(face.OutwardNormal);
            var sign = face.GetSignedDistance(midpoint).Distance < 0 ? 1 : -1;
            if (convexity != 0 && convexity != sign)
                throw new ArgumentException("The corner rounds must be all convex or all concave.", nameof(rounds));
            convexity = sign;
        }
        if (!sum.Scale(-convexity).TryNormalizeDirection(out var axis))
            throw new ArgumentException("The corner supports do not give a graph axis.", nameof(faces));
        var (axisX, axisY) = SetbackGraphBoundary.ReadAxes(axis);

        var convex = convexity > 0;
        var startSides = new SetbackCurvedSide[count];
        var endSides = new SetbackCurvedSide[count];
        var bases = new Point2d[count];
        var faceCurvatures = new double[count];
        var roundCurvatures = new double[count];
        for (var i = 0; i < count; i++)
        {
            var side = cycle[i];
            var face = local[side.FaceIndex];
            var nextFace = local[cycle[(i + 1) % count].FaceIndex];
            var (rawStart, rawEnd) = side.Reversed ? (nextFace, face) : (face, nextFace);
            var section = raw[side.RoundIndex];
            roundCurvatures[side.RoundIndex] = SetbackCurvedCurvature.ReadRoundBound(section, axis,
                rawStart.Surface is PlanarSurface3d, rawEnd.Surface is PlanarSurface3d,
                HasLineSpine(rawStart, rawEnd, section, tolerance));

            var previous = (i + count - 1) % count;
            var first = sections[i];
            var last = sections[previous];
            var spring = SetbackCorner.CreateSpring(face, first.Start.Position, first.Start.TowardCorner,
                last.End.Position, last.End.TowardCorner.Scale(-1));
            faceCurvatures[side.FaceIndex] = GetFaceCurvature(face, spring, convex);
            startSides[i] = Match(spring.FromFirst, first.Position[0], first.Derivative[0]);
            endSides[previous] = Match(spring.FromSecond, last.Position[^1], last.Derivative[^1]);
            var basePoint = startSides[i].Curve.ControlPoints[^1].Numerator;
            bases[i] = new(basePoint.Dot(axisX), basePoint.Dot(axisY));
        }

        var center = default(Point2d);
        foreach (var point in bases)
            center = new(center.X + point.X / count, center.Y + point.Y / count);
        var radius = 0d;
        var domain = new Point2d[count];
        for (var i = 0; i < count; i++)
        {
            var delta = new Vector2d(bases[i].X - center.X, bases[i].Y - center.Y);
            radius = Math.Max(radius, Math.Sqrt(delta.LengthSquared));
            domain[i] = new(delta.X, delta.Y);
        }
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentException("The setback graph has a collapsed projection.", nameof(rounds));
        for (var i = 0; i < count; i++)
            domain[i] = new(domain[i].X / radius, domain[i].Y / radius);
        return new(origin.AsPoint(), axis, axisX, axisY, convex, 1 + origin.Length / size, cycle, local, sections,
            startSides, endSides, faceCurvatures, roundCurvatures, bases, center, radius, domain);

        HomogeneousBSplineCurve Translate(HomogeneousBSplineCurve curve)
        {
            var controls = curve.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
                controls[i] = new(controls[i].Numerator.Subtract(origin.Scale(controls[i].Weight)), controls[i].Weight);
            return SetbackFacePlane.Bezier(controls);
        }

        SetbackCurvedSide Match(SetbackSpringHalf half, HomogeneousPoint3d position, HomogeneousPoint3d derivative)
        {
            var controls = half.Curve.ControlPoints;
            var point = ReadPoint(position).OffsetFrom(default);
            var tangent = controls[1].Numerator.Subtract(point.Scale(controls[1].Weight));
            var roundTangent = derivative.Numerator.Subtract(point.Scale(derivative.Weight));
            var ratio = tangent.Dot(roundTangent) / roundTangent.LengthSquared;
            var reparam = controls[0].Weight / (controls[1].Weight - ratio * derivative.Weight);
            var scale = position.Weight / controls[0].Weight;
            var speed = half.Curve.Degree * scale * reparam * ratio;
            if (!(ratio > 0 && reparam > 0 && speed > 0 && double.IsFinite(speed)))
                throw new ArgumentException("A spring curve cannot be matched to its round's end.");

            var matched = Reparameterize(half.Curve, reparam, scale);
            var weight = matched[^1].Weight;
            var weightRate = (matched[^1].Weight - matched[^2].Weight) * half.Curve.Degree;
            var end = 1 / weight;
            var beforeEnd = end * (1 + weightRate / (3 * weight));
            if (!(beforeEnd > 0 && end > 0 && double.IsFinite(beforeEnd) && double.IsFinite(end)))
                throw new ArgumentException("A spring curve's matched weight must stay positive.");
            double[] factor = [1, 1, beforeEnd, end];
            var column = Product(matched, factor);
            column[^1] = column[^1] with { Weight = 1 };
            column[^2] = column[^2] with { Weight = 1 };
            var into = column[^2].Numerator.Subtract(column[^1].Numerator).Scale(column.Length - 1);
            return new(SetbackFacePlane.Bezier(column),
                SetbackFacePlane.Bezier(Reparameterize(half.TangentU, reparam, 1)),
                SetbackFacePlane.Bezier(Reparameterize(half.TangentV, reparam, 1)),
                speed, new(into.Dot(axisX), into.Dot(axisY)));
        }
    }

    internal (HomogeneousBSplineCurve Position, HomogeneousBSplineCurve InwardDerivative) GetRoundRibbon(int patch)
    {
        var round = Rounds[patch];
        double[] speed = [StartSides[patch].Speed, EndSides[patch].Speed];
        return (SetbackFacePlane.Bezier(round.Position), SetbackFacePlane.Bezier(Product(round.Derivative, speed)));
    }

    private static SetbackFace TranslateFace(SetbackFace face, Vector3d offset)
    {
        ISurface3d surface = face.Surface switch
        {
            PlanarSurface3d plane => new PlanarSurface3d(plane.Origin.Along(offset, 1), plane.AxisU, plane.AxisV),
            CylinderSurface3d cylinder => new CylinderSurface3d(cylinder.Frame.Translate(offset), cylinder.Radius),
            SphereSurface3d sphere => new SphereSurface3d(sphere.Frame.Translate(offset), sphere.Radius),
            ConeSurface3d cone => new ConeSurface3d(cone.Frame.Translate(offset), cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => throw new InvalidOperationException("The setback support is not a supported quadric."),
        };
        return new(surface, face.OutwardNormal, face.OrientOffset(1) > 0);
    }

    private static SetbackGraphRail ReadRail(HomogeneousPoint3d position, HomogeneousPoint3d derivative, SetbackFace face,
        double tolerance)
    {
        var point = ReadPoint(position);
        if (Math.Abs(face.GetSignedDistance(point).Distance) > tolerance)
            throw new ArgumentException("A round's end does not meet its two supports.");
        var velocity = derivative.Numerator.Subtract(point.OffsetFrom(default).Scale(derivative.Weight)).Divide(position.Weight);
        if (!velocity.TryNormalizeDirection(out var tangent))
            throw new ArgumentException("A round's rails must have a nonzero tangent.");
        return new(point, tangent, velocity.Length);
    }

    private static bool HasLineSpine(SetbackFace first, SetbackFace second, SetbackEndSection section, double tolerance)
    {
        var start = section.Position.Evaluate(0);
        var end = section.Position.Evaluate(1);
        if (!Circle3d.TryGetCircumcenter(start, section.Position.Evaluate(.5), end, out var center, out _))
            return false;
        var reach = Math.Max(tolerance, center.OffsetFrom(start).Length);
        if (first.Surface is CylinderSurface3d a)
            reach = Math.Max(reach, center.OffsetFrom(a.Frame.Origin).Length);
        if (second.Surface is CylinderSurface3d b)
            reach = Math.Max(reach, center.OffsetFrom(b.Frame.Origin).Length);
        var angle = tolerance / reach;
        return (first.Surface, second.Surface) switch
        {
            (PlanarSurface3d, PlanarSurface3d) => first.OutwardNormal.Cross(second.OutwardNormal).Length > angle,
            (PlanarSurface3d, CylinderSurface3d cylinder) => Math.Abs(first.OutwardNormal.Dot(cylinder.Frame.ZAxis)) <= angle &&
                HasCylinderRadius(cylinder, second, end),
            (CylinderSurface3d cylinder, PlanarSurface3d) => Math.Abs(second.OutwardNormal.Dot(cylinder.Frame.ZAxis)) <= angle &&
                HasCylinderRadius(cylinder, first, start),
            (CylinderSurface3d x, CylinderSurface3d y) => x.Frame.ZAxis.Cross(y.Frame.ZAxis).Length <= angle &&
                y.Frame.Origin.OffsetFrom(x.Frame.Origin).Cross(x.Frame.ZAxis).Length > tolerance &&
                HasCylinderRadius(x, first, start) && HasCylinderRadius(y, second, end),
            _ => false,
        };

        // An offset cylinder whose radius collapses is a line quadric, which takes the point/traced classification.
        bool HasCylinderRadius(CylinderSurface3d cylinder, SetbackFace support, Point3d contact) =>
            Math.Abs(cylinder.Radius + support.OrientOffset(center.OffsetFrom(contact).Dot(support.GetSignedDistance(contact).Normal))) > tolerance;
    }

    private static double GetFaceCurvature(SetbackFace face, SetbackSpring spring, bool convex)
    {
        if ((face.OrientOffset(1) < 0) != convex)
            return 0;
        if (face.Surface is CylinderSurface3d cylinder)
            return -1 / cylinder.Radius;
        if (face.Surface is SphereSurface3d sphere)
            return -1 / sphere.Radius;
        if (face.Surface is not ConeSurface3d cone)
            return 0;

        var height = Math.Min(MinimumHeight(spring.FromFirst.Curve, cone.Frame), MinimumHeight(spring.FromSecond.Curve, cone.Frame));
        var radius = cone.RadiusAtOrigin + cone.Slope * height;
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentException("A spring curve reaches its support cone's apex.");
        return -1 / (radius * Math.Sqrt(1 + cone.Slope * cone.Slope));

        static double MinimumHeight(HomogeneousBSplineCurve curve, Frame3d frame)
        {
            var height = double.PositiveInfinity;
            foreach (var control in curve.ControlPoints)
                height = Math.Min(height, ReadPoint(control).OffsetFrom(frame.Origin).Dot(frame.ZAxis));
            return height;
        }
    }

    private static HomogeneousPoint3d[] Reparameterize(HomogeneousBSplineCurve curve, double ratio, double scale)
    {
        var result = new HomogeneousPoint3d[curve.ControlPoints.Length];
        var power = 1d;
        for (var i = 0; i < result.Length; i++)
        {
            result[i] = ScaleControl(curve.ControlPoints[i], scale * power);
            power *= ratio;
        }
        return result;
    }

    private static HomogeneousPoint3d[] Product(ReadOnlySpan<HomogeneousPoint3d> controls, ReadOnlySpan<double> factor)
    {
        var values = controls.ToArray();
        var x = Multiply(Array.ConvertAll(values, h => h.Numerator.X), factor);
        var y = Multiply(Array.ConvertAll(values, h => h.Numerator.Y), factor);
        var z = Multiply(Array.ConvertAll(values, h => h.Numerator.Z), factor);
        var w = Multiply(Array.ConvertAll(values, h => h.Weight), factor);
        var result = new HomogeneousPoint3d[w.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = new(new(x[i], y[i], z[i]), w[i]);
        return result;
    }

    private static HomogeneousPoint3d ScaleControl(HomogeneousPoint3d value, double scale) =>
        new(value.Numerator.Scale(scale), value.Weight * scale);

    private static Point3d ReadPoint(HomogeneousPoint3d value) =>
        value.TryGetCartesianPoint(out var point) ? point : throw new ArithmeticException("The boundary point is not finite.");
}
